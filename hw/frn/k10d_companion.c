/*
 * Pentax K10D companion MCU (body control) as a second QEMU FR CPU.
 *
 * The camera has a second Fujitsu FR60-family microcontroller next to the main processor. Its
 * 256 KiB program is shipped in the firmware image at offset 0x800000 (FWDC162B.BIN) and runs from
 * the MCU's internal flash at 0x000C0000. Its own reset code (0x000D55BA) sets SP = 0x0003FFFC and
 * clears 16 KiB of internal RAM from 0x0003C000, so that is its RAM.
 *
 * This CPU is an ordinary TYPE_FRN_CPU with its own address space. It is not scheduled by QEMU's
 * round-robin loop (which switches CPUs on wall-clock kicks and would make runs depend on host
 * speed): it is created powered off and the main CPU's interpreter steps it, one companion
 * instruction per four main instructions (target/frn/op_helper.c, HELPER(frn_interp)). Everything
 * stays on the instruction time base, so a run is deterministic.
 *
 * Memory map (this file):
 *   0x00000000-0x00000FFF  on-chip I/O         (placeholder device: stores, logs)
 *   0x00007000-0x00007FFF  flash control        (placeholder device: stores, logs)
 *   0x0003C000-0x0003FFFF  internal RAM, 16 KiB
 *   0x000C0000-0x000FFFFF  internal flash, 256 KiB; vector table at TBR 0x000FFC00
 *
 * Reset (MB91F610A datasheet, interrupt vector table: Reset uses offset 3FCH of the table at
 * 000FFC00H): PC = word at 0x000FFFFC, TBR = 0x000FFC00, ILM = 15, I = 0, S = 0.
 *
 * Opt-in: FRN_COMPANION=1. FRN_COMPANION_IOLOG=1 logs on-chip I/O accesses (first 400);
 * FRN_COMPANION_CPI=n sets machine-clock cycles per companion instruction (default 2).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/qdev.h"
#include "hw/core/cpu.h"
#include "system/memory.h"
#include "cpu.h"
#include "k10d_companion.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

#define SUB_IO_BASE     0x00000000u
#define SUB_IO_SIZE     0x00001000u
#define SUB_FLCTL_BASE  0x00007000u
#define SUB_FLCTL_SIZE  0x00001000u
#define SUB_RAM_BASE    0x0003C000u
#define SUB_RAM_SIZE    0x00004000u
#define SUB_FLASH_BASE  0x000C0000u
#define SUB_FLASH_SIZE  0x00040000u
#define SUB_TBR_RESET   0x000FFC00u
#define SUB_IMG_OFFSET  0x00800000u   /* companion program inside FWDC162B.BIN */

CPUFRNState *k10d_companion_env;

static MemoryRegion sub_root, sub_ram, sub_flash, sub_io_mr, sub_flctl;
static uint8_t sub_flctl_store[SUB_FLCTL_SIZE];

/*
 * ---- on-chip peripherals ----
 *
 * Register semantics: FR60 Hardware Manual (datasheets/Fujitsu-FR60.pdf). Register ADDRESSES and
 * interrupt VECTORS of this FR60 variant come from the companion program: its vector table at
 * TBR 0x000FFC00 has real handlers for vectors 25, 37, 42, 45, 48, 49, 54, 59, 60, 62, and each
 * handler acknowledges its source (e.g. vector 25's handler clears UF in TMCSR 0x56 of the reload
 * timer at 0x50).
 *
 * Time: each companion instruction is FRN_COMPANION_CPI (default 2) cycles of the machine clock
 * phi. With 1 companion instruction per 4 main ones and the main time base at 33 MHz per
 * instruction, phi is about 16.5 MHz -- an assumption, checked against the program's own periodic
 * rates (its tick timer, the main-link heartbeat).
 */

static uint8_t sub_io[SUB_IO_SIZE];          /* every register's latched byte */
static uint8_t sub_pin_in[16];               /* external pin levels, ports 0-F (the board drives them) */
static uint32_t sub_cpi = 2;
static uint64_t sub_tb;                      /* time-base counter, in phi cycles */
static uint8_t sub_ctbr_armed;               /* CTBR: A5H written, waiting for 5AH */
static uint8_t sub_extint_lvl[2][8];         /* last pin level per external-interrupt channel */

/* reload timers (FR60 manual 7.2): TMRLR at +0 (W), TMR at +2 (R), TMCSR at +6/+7 */
typedef struct {
    uint32_t base, vec;
    uint16_t tmrlr, tmr;
    uint32_t pre;                            /* phi cycles toward the next count */
    bool running;
} SubTimer;
static SubTimer sub_tmr[] = {
    { 0x048, 24 },                           /* ch0: standard vector 24 (no handler in this program) */
    { 0x050, 25 },                           /* ch1: the vector 25 handler clears TMCSR 0x56 */
    { 0x058, 42 },                           /* ch2: the vector 42 handler clears TMCSR 0x5E */
    { 0x0C8, 48 },                           /* the vector 48 handler clears TMCSR 0xCE */
    { 0x140, 54 },                           /* the vector 54 handler clears TMCSR 0x146/0x147 */
};
#define SUB_NTMR ((int)(sizeof(sub_tmr) / sizeof(sub_tmr[0])))

/*
 * Serial channels (FR60 manual chapter "UART"): SSR at +0 (PE ORE FRE RDRF TDRE BDS RIE TIE; reset
 * 00001000B, i.e. transmitter empty), SIDR (read) / SODR (write) at +1, SCR at +2, SMR at +3; SMR
 * MD1-0 (bits 7-6) = 2 is the clock-synchronous mode. A byte written to SODR takes SUB_UART_INSNS
 * companion instructions, then TDRE sets again and the byte goes to the board's peer for that
 * channel; in clock-synchronous mode the same transfer clocks a byte in (RDRF). Interrupts:
 * RX = RDRF && RIE, TX = TDRE && TIE, standard vectors.
 */
#define SUB_UART_INSNS 40
typedef struct {
    uint32_t base, vec_rx, vec_tx;
    int busy;                                /* instructions left in the current transfer */
    uint8_t tx, rx;
    bool rdrf, tdre;
    K10dCompanionUartPeer peer;
} SubUart;
static SubUart sub_uart[] = {
    { 0x060, 27, 30 }, { 0x068, 28, 31 }, { 0x070, 29, 32 }, { 0x0C0, 44, 45 },
};
#define SUB_NUART ((int)(sizeof(sub_uart) / sizeof(sub_uart[0])))

void k10d_companion_uart_peer(int ch, K10dCompanionUartPeer peer)
{
    if (ch >= 0 && ch < SUB_NUART) sub_uart[ch].peer = peer;
}

/* the peer pushes a received byte (asynchronous mode) */
void k10d_companion_uart_rx(int ch, uint8_t byte)
{
    if (ch < 0 || ch >= SUB_NUART) return;
    sub_uart[ch].rx = byte;
    sub_uart[ch].rdrf = true;
}

static int sub_iolog_left(void)
{
    static int left = -1;
    if (left < 0) { const char *e = getenv("FRN_COMPANION_IOLOG"); left = e ? (atoi(e) > 1 ? atoi(e) : 400) : 0; }
    return left > 0 ? left-- : 0;
}

static uint16_t sub_tmcsr(const SubTimer *t) { return sub_io[t->base + 6] << 8 | sub_io[t->base + 7]; }

/*
 * Interrupt controller (FR60 manual, ICR00..47 at 0x440): vector v's level is ICR(v-16), bits 4-0
 * with ICR4 fixed 1, so 16..31; 31 disables. Highest priority = lowest level; equal levels -> lower
 * vector. Level-triggered: the request stays while the source is pending.
 */
static void sub_irq_update(void)
{
    uint32_t best_vec = 0, best_lvl = 31;
#define SUB_REQ(v) do { uint32_t l_ = 0x10 | (sub_io[0x440 + (v) - 16] & 0x0f); \
        if (l_ < best_lvl) { best_lvl = l_; best_vec = (v); } } while (0)
    for (int i = 0; i < SUB_NTMR; i++) {               /* reload timer: UF && INTE */
        uint8_t lo = sub_io[sub_tmr[i].base + 7];
        if ((lo & 0x04) && (lo & 0x08)) SUB_REQ(sub_tmr[i].vec);
    }
    /* external interrupts: EIRR & ENIR; bank 0 (0x40) -> vectors 16..23; bank 1 (0xD0) -> one
     * vector, 37 (its handler reads EIRR1 0xD0) */
    uint8_t p0 = sub_io[0x40] & sub_io[0x41];
    for (int ch = 0; ch < 8; ch++) if (p0 & (1u << ch)) SUB_REQ(16 + ch);
    if (sub_io[0xD0] & sub_io[0xD1]) SUB_REQ(37);
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        uint8_t ssr = sub_io[u->base];
        if (u->rdrf && (ssr & 0x02)) SUB_REQ(u->vec_rx);
        if (u->tdre && (ssr & 0x01)) SUB_REQ(u->vec_tx);
    }
    /* time base (TBCR 0x482): TBIF && TBIE -> vector 47 */
    if ((sub_io[0x482] & 0xC0) == 0xC0) SUB_REQ(47);
#undef SUB_REQ
    if (k10d_companion_env) {
        k10d_companion_env->ext_irq_vec = best_vec;
        k10d_companion_env->ext_irq_level = best_lvl;
    }
}

/* External interrupt pin (FR60 manual: ELVR, two bits per channel: 00 L level, 01 H level,
 * 10 rising edge, 11 falling edge). Bank 0 = EIRR0/ENIR0/ELVR0 at 0x40/0x41/0x42-43, bank 1 at
 * 0xD0/0xD1/0xD2-D3. */
void k10d_companion_extint(int bank, int ch, int level)
{
    uint32_t b = bank ? 0xD0 : 0x40;
    uint16_t elvr = sub_io[b + 2] << 8 | sub_io[b + 3];
    int mode = (elvr >> (2 * ch)) & 3, old = sub_extint_lvl[bank][ch];
    int hit = (mode == 0 && !level) || (mode == 1 && level) ||
              (mode == 2 && !old && level) || (mode == 3 && old && !level);
    sub_extint_lvl[bank][ch] = level;
    if (hit) { sub_io[b] |= 1u << ch; sub_irq_update(); }
}

void k10d_companion_set_pin(int port, int bit, int level)
{
    if (level) sub_pin_in[port & 15] |= 1u << bit; else sub_pin_in[port & 15] &= ~(1u << bit);
}

/* one companion instruction has elapsed */
void k10d_companion_tick(void)
{
    bool dirty = false;
    uint64_t was = sub_tb;
    sub_tb += sub_cpi;
    /* time base (TBCR): TBIF sets each time the selected interval (TBC2-0) elapses */
    static const uint8_t tb_sh[8] = { 11, 12, 13, 22, 23, 24, 25, 26 };
    int sh = tb_sh[(sub_io[0x482] >> 3) & 7];
    if ((was >> sh) != (sub_tb >> sh) && !(sub_io[0x482] & 0x80)) { sub_io[0x482] |= 0x80; dirty = true; }
    /* reload timers: count source phi/2, /8, /32 (CSL1-0); the counter decrements; an underflow
     * 0000H -> FFFFH sets UF and reloads (RELD = 1) or stops (one-shot, CNTE cleared) */
    static const uint8_t csl_sh[4] = { 1, 3, 5, 5 };
    for (int i = 0; i < SUB_NTMR; i++) {
        SubTimer *t = &sub_tmr[i];
        if (!t->running) continue;
        uint16_t csr = sub_tmcsr(t);
        uint32_t div = 1u << csl_sh[(csr >> 10) & 3];
        for (t->pre += sub_cpi; t->pre >= div; t->pre -= div) {
            if (t->tmr-- != 0) continue;
            sub_io[t->base + 7] |= 0x04;                      /* UF */
            dirty = true;
            if (csr & 0x10) t->tmr = t->tmrlr;                /* RELD */
            else { t->running = false; sub_io[t->base + 7] &= ~0x02; break; }
        }
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (!u->busy || --u->busy) continue;
        u->tdre = true;
        uint8_t in = u->peer.xfer ? u->peer.xfer(u->peer.opaque, u->tx) : 0xff;
        if (getenv("FRN_COMPANION_UARTLOG"))
            fprintf(stderr, "[companion] uart%d tx 0x%02x rx 0x%02x\n", i, u->tx, in);
        if ((sub_io[u->base + 3] >> 6) == 2) { u->rx = in; u->rdrf = true; }   /* clock-synchronous */
        dirty = true;
    }
    if (dirty) sub_irq_update();
}

static uint8_t sub_rd8(uint32_t a)
{
    if (a < 0x10) {                                        /* PDR0-F; DDR at 0x400+ (1 = output) */
        uint8_t ddr = sub_io[0x400 + a];
        return (sub_io[a] & ddr) | (sub_pin_in[a] & ~ddr);
    }
    for (int i = 0; i < SUB_NTMR; i++) {                   /* TMR: the running count; TRG reads 0 */
        SubTimer *t = &sub_tmr[i];
        if (a == t->base + 2) return t->tmr >> 8;
        if (a == t->base + 3) return t->tmr & 0xff;
        if (a == t->base + 7) return sub_io[a] & ~0x01;
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) return (sub_io[a] & 0x07) | (u->rdrf ? 0x10 : 0) | (u->tdre ? 0x08 : 0);
        if (a == u->base + 1) { u->rdrf = false; sub_irq_update(); return u->rx; }
    }
    return sub_io[a];
}

static void sub_wr8(uint32_t a, uint8_t v)
{
    for (int i = 0; i < SUB_NTMR; i++) {
        SubTimer *t = &sub_tmr[i];
        if (a == t->base + 0) { t->tmrlr = (t->tmrlr & 0x00ff) | v << 8; sub_io[a] = v; return; }
        if (a == t->base + 1) { t->tmrlr = (t->tmrlr & 0xff00) | v; sub_io[a] = v; return; }
        if (a == t->base + 7) {
            /* UF: write 0 clears, 1 keeps; CNTE: count enable; TRG: load TMRLR and start (with CNTE) */
            uint8_t uf = (v & 0x04) ? (sub_io[a] & 0x04) : 0;
            sub_io[a] = (v & ~0x05) | uf;
            if (!(v & 0x02)) t->running = false;
            else if (v & 0x01) { t->tmr = t->tmrlr; t->pre = 0; t->running = true; }
            sub_irq_update();
            return;
        }
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) { sub_io[a] = v & 0x07; sub_irq_update(); return; }   /* BDS RIE TIE */
        if (a == u->base + 1) { u->tx = v; u->tdre = false; u->busy = SUB_UART_INSNS; sub_irq_update(); return; }
    }
    if (a == 0x482) {                                      /* TBCR: TBIF write 0 clears, 1 keeps */
        sub_io[a] = (v & ~0x80) | ((v & 0x80) ? (sub_io[a] & 0x80) : 0);
        sub_irq_update();
        return;
    }
    if (a == 0x483) {                                      /* CTBR: A5H then 5AH clears the counter */
        if (sub_ctbr_armed && v == 0x5A) sub_tb = 0;
        sub_ctbr_armed = (v == 0xA5);
        return;
    }
    if (a == 0x40 || a == 0xD0) { sub_io[a] &= v; sub_irq_update(); return; }   /* EIRR: write 0 clears */
    sub_io[a] = v;
    if ((a >= 0x440 && a < 0x470) || a == 0x41 || a == 0xD1) sub_irq_update();  /* ICR, ENIR */
}

static uint64_t sub_io_read(void *o, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | sub_rd8(off + i);
    if (sub_iolog_left())
        fprintf(stderr, "[companion] rd io 0x%03x sz%u = 0x%0*llx pc 0x%05x\n", (unsigned)off, size,
                size * 2, (unsigned long long)v, k10d_companion_env ? k10d_companion_env->pc : 0);
    return v;
}

static void sub_io_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    if (sub_iolog_left())
        fprintf(stderr, "[companion] wr io 0x%03x sz%u = 0x%0*llx pc 0x%05x\n", (unsigned)off, size,
                size * 2, (unsigned long long)v, k10d_companion_env ? k10d_companion_env->pc : 0);
    for (unsigned i = 0; i < size; i++) sub_wr8(off + i, v >> (8 * (size - 1 - i)));
}

/* flash control (0x7000 FLCR, 0x7004 FLWC): wait states only, so far */
static uint64_t sub_flctl_read(void *o, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | sub_flctl_store[off + i];
    return v;
}
static void sub_flctl_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    for (unsigned i = 0; i < size; i++) sub_flctl_store[off + i] = v >> (8 * (size - 1 - i));
}

static const MemoryRegionOps sub_io_ops = {
    .read = sub_io_read, .write = sub_io_write, .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};
static const MemoryRegionOps sub_flctl_ops = {
    .read = sub_flctl_read, .write = sub_flctl_write, .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

/* ---- creation ---- */

int k10d_companion_enabled(void)
{
    static int on = -1;
    if (on < 0) on = getenv("FRN_COMPANION") && getenv("FRN_COMPANION")[0] != '0';
    return on;
}

void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len)
{
    if (!k10d_companion_enabled()) return;
    if (image_len < SUB_IMG_OFFSET + SUB_FLASH_SIZE) {
        error_report("k10d: FRN_COMPANION needs the full image (companion program at 0x%x)",
                     SUB_IMG_OFFSET);
        exit(1);
    }

    memory_region_init(&sub_root, NULL, "k10d.companion", 0x100000000ULL);
    memory_region_init_io(&sub_io_mr, NULL, &sub_io_ops, NULL, "k10d.companion.io", SUB_IO_SIZE);
    memory_region_add_subregion(&sub_root, SUB_IO_BASE, &sub_io_mr);
    const char *cpi = getenv("FRN_COMPANION_CPI");
    if (cpi && atoi(cpi) > 0) sub_cpi = atoi(cpi);
    memset(sub_io + 0x440, 0x1f, 0x30);              /* ICRs reset to level 31 (disabled) */
    for (int i = 0; i < SUB_NUART; i++) sub_uart[i].tdre = true;   /* SSR reset 00001000B */
    memory_region_init_io(&sub_flctl, NULL, &sub_flctl_ops, NULL, "k10d.companion.flctl",
                          SUB_FLCTL_SIZE);
    memory_region_add_subregion(&sub_root, SUB_FLCTL_BASE, &sub_flctl);
    memory_region_init_ram(&sub_ram, NULL, "k10d.companion.ram", SUB_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_RAM_BASE, &sub_ram);
    memory_region_init_ram(&sub_flash, NULL, "k10d.companion.flash", SUB_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_FLASH_BASE, &sub_flash);
    memcpy(memory_region_get_ram_ptr(&sub_flash), image + SUB_IMG_OFFSET, SUB_FLASH_SIZE);

    /* the reset state lives in the CPU (survives reset); FR reset loads PC from the vector */
    Object *obj = object_new(cpu_type);
    CPUFRNState *env = &FRN_CPU(obj)->env;
    const uint8_t *vec = image + SUB_IMG_OFFSET + (SUB_TBR_RESET + 0x3FC - SUB_FLASH_BASE);
    env->reset_pc = (uint32_t)vec[0] << 24 | vec[1] << 16 | vec[2] << 8 | vec[3];
    env->reset_tbr = SUB_TBR_RESET;
    env->reset_state_set = true;
    env->board_main = false;
    env->code_lo = SUB_FLASH_BASE;
    env->code_hi = SUB_FLASH_BASE + SUB_FLASH_SIZE;
    object_property_set_link(obj, "memory", OBJECT(&sub_root), &error_fatal);
    object_property_set_bool(obj, "start-powered-off", true, &error_fatal);
    qdev_realize(DEVICE(obj), NULL, &error_fatal);
    object_unref(obj);
    cpu_reset(CPU(obj));                 /* ILM 15, I = 0, S = 0, PC/TBR from the reset state */
    k10d_companion_env = env;
    fprintf(stderr, "[companion] FR CPU up: reset PC 0x%05x, TBR 0x%05x\n", env->pc, env->tbr);
}

const uint8_t *k10d_companion_flash(void)
{
    return k10d_companion_env ? memory_region_get_ram_ptr(&sub_flash) : NULL;
}
