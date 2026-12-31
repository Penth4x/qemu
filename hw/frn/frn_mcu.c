/*
 * Fujitsu MB91F610A-class companion microcontroller as a second QEMU FR CPU (hw/frn/frn_mcu.c).
 *
 * The chip only: its CPU, memory map, on-chip I/O register file and peripherals. What is wired to its pins
 * (the camera body) is a FrnMcuBody (hw/frn/frn_mcu.h) the machine passes to frn_mcu_init().
 *
 * The camera has a second Fujitsu FR60-family microcontroller next to the main processor. Its 256 KiB program
 * is shipped in the firmware update image (K10D offset 0x800000, K100D 0x400000) and runs from the MCU's
 * internal flash at 0x000C0000. Its own reset code sets SP = 0x0003FFFC and clears 16 KiB of internal RAM
 * from 0x0003C000, so that is its RAM.
 *
 * This CPU is an ordinary TYPE_FRN_CPU with its own address space. It is not scheduled by QEMU's
 * round-robin loop (which switches CPUs on wall-clock kicks and would make runs depend on host
 * speed): it is created powered off and the main CPU's interpreter steps it, one companion
 * instruction per four main instructions (frn_mcu_run, target/frn/op_helper.c HELPER(frn_interp)).
 * Everything stays on the instruction time base, so a run is deterministic.
 *
 * Memory map (this file):
 *   0x00000000-0x00000FFF  on-chip I/O
 *   0x00007000-0x00007FFF  flash control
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
#include "hw/frn/frn_mcu.h"
#include "target/frn/board.h"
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
/* FRN_COMPANION_XROM=<file>: an extra code ROM at 0x100000 (up to 1 MiB), right after the flash, for a
 * recompiled companion whose code does not fit the 256 KiB flash. Emulator-only: the real part has no
 * memory there. Unset (the default) maps nothing and changes nothing. */
#define SUB_XROM_BASE   0x00100000u
#define SUB_XROM_MAX    0x00100000u
/* with FRN_COMPANION_XROM loaded, the companion's code is ALL in the extra ROM: an instruction fetched from
 * the stock flash below it means stock code ran (a hybrid). target/frn/op_helper.c halts on it. 0 = no XROM. */
uint32_t frn_mcu_xrom_base;
static const uint8_t *sub_xrom_ptr; static uint32_t sub_xrom_size;
static MemoryRegion sub_ram;
uint8_t *frn_mcu_ram_host, *frn_mcu_flash_host;
MemoryRegion *frn_mcu_flash_mr;
const uint8_t *frn_mcu_xrom_host;
uint32_t frn_mcu_xrom_size;

/* FRN_COMPANION_RAMCODE=run,size,load: the recompiled companion copies code (its RAM flasher) from its extra
 * ROM at load to RAM at run and executes it there. An instruction fetched in [run, run+size) is ours only if
 * the bytes at pc still equal the XROM image at load+(pc-run): anything else in that RAM (stale data, stock
 * code) is still reported by the stock-code guard. Returns 1 when pc is such a verified RAM copy. */
int frn_mcu_ours_in_ram(uint32_t pc)
{
    static int init; static uint32_t run, size, load;
    if (!init) {
        const char *v = getenv("FRN_COMPANION_RAMCODE"); init = 1;
        if (v && sscanf(v, "%i,%i,%i", (int *)&run, (int *)&size, (int *)&load) != 3) {
            error_report("frn_mcu: FRN_COMPANION_RAMCODE=%s: want run,size,load", v); exit(1);
        }
    }
    if (!size || !sub_xrom_ptr || pc < run || pc >= run + size || pc < SUB_RAM_BASE || run + size > SUB_RAM_BASE + SUB_RAM_SIZE)
        return 0;
    if (load < SUB_XROM_BASE || load - SUB_XROM_BASE + size > sub_xrom_size) return 0;
    const uint8_t *ram = memory_region_get_ram_ptr(&sub_ram);
    uint32_t n = run + size - pc; if (n > 6) n = 6;      /* the longest FR instruction (LDI:32) */
    return memcmp(ram + (pc - SUB_RAM_BASE), sub_xrom_ptr + (load - SUB_XROM_BASE) + (pc - run), n) == 0;
}

CPUFRNState *frn_mcu_env;

static MemoryRegion sub_root, sub_flash, sub_io_mr, sub_flctl;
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

uint8_t frn_mcu_io[SUB_IO_SIZE];                 /* every register's latched byte */
static const FrnMcuBody *sub_body;            /* the camera body wired to the pins, or NULL */
uint32_t frn_mcu_cpi = 2;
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
};
#define SUB_NTMR ((int)(sizeof(sub_tmr) / sizeof(sub_tmr[0])))

/*
 * 16-bit free-running timers 0/1 and their output compare units:
 *   FRT0: TCDT0 0xD8, TCCS0 0xDA/0xDB, OCCP1 0xE8, OCCP0 0xEA, OCS1/OCS0 0xEC/0xED (compare 1 -> vec 62).
 *   FRT1: TCDT1 0xD4, TCCS1 0xD6/0xD7, OCCP3 0xE4, OCCP2 0xE6, OCS3/OCS2 0xEE/0xEF (compare 2 -> vec 59,
 *         compare 3 -> vec 60; reset STOP=1).
 * TCCS low byte: STOP bit 4, MODE bit 3 = clear count on compare-0/2 match, CLR bit 2 = write 1 to clear,
 * CLK bits 1-0 = phi/8, /16, /32, /64 (CLK 3 = phi/64 ~= 250 kHz = 4 us/tick on the 16.5 MHz timebase;
 * verified on K10D silicon with 0x484=0x7e, TCCS0=0x4b, TCCS1=0x43/0x13, where K10D divides TCDT1 by 250
 * for ms (0x3c1f0 = 82-89 ms), shifts TCDT0/1 << 2 for us (0x3c262/0x3c268), and uses OCCP0=0x7a12 =
 * 31250 = 125.0 ms exact). Note: on real MB91F362 silicon, 8-bit reads of TCDT0/1 return bus artifacts
 * (0x80d5/0x80d9) rather than live count; no firmware path does 8-bit TCDT reads, so this model leaves
 * byte reads returning the live counter bytes.
 * OCS low byte: IOP1/3 bit 7 / IOP0/2 bit 6 (write 0 clears, 1 keeps), IOE1/3 bit 5 / IOE0/2 bit 4,
 * CST1/3 bit 1 / CST0/2 bit 0.
 */
static uint16_t sub_frt, sub_frt1;
static uint32_t sub_frt_pre, sub_frt1_pre;   /* phi cycles toward the next count (FRT0 0xD8, FRT1 0xD4) */

/*
 * PPG channels 0-5 at 0x120 + 8n (FR60 manual chapter "PPG"): PTMR +0 (R), PCSR +2 (cycle), PDUT +4
 * (duty), PCNH +6 (CNTE STGR MDSE RTRG CKS1-0 PGMS), PCNL +7 (EGS1-0 IREN IRQF IRS1-0 - OSEL). A
 * software trigger (STGR) with CNTE loads PCSR into the 16-bit down counter; it counts at phi,
 * phi/4, /16, /64; a borrow (cycle end) reloads (MDSE = 0) or stops (MDSE = 1). IRQF is set by the
 * IRS-selected event: 00 trigger, 01 borrow, 10 duty match, 11 borrow or duty; IRQF && IREN
 * requests. Channel 4's IRQF is cleared by the vector 54 handler (0x147); channel 5 (0x148) is the
 * program's link timeout timer, polled on IRQF.
 */
typedef struct {
    uint32_t base, vec;                      /* vec 0: no interrupt seen in this program */
    uint16_t pcsr, pdut, ptmr;
    uint32_t pre;
    bool running;
} SubPpg;
static SubPpg sub_ppg[6] = {      /* FR60 vector table: PPG 0/1 52, PPG 2/3 53, PPG 4/5 54 */
    { 0x120, 52 }, { 0x128, 52 }, { 0x130, 53 }, { 0x138, 53 }, { 0x140, 54 }, { 0x148, 54 },
};

/*
 * Watch timer (FR60 manual 3.12, WPCR at 0x48C: WIF WIE - - - WS1 WS0 WCL): a 15-bit counter on the
 * 32.768 kHz subclock, always running; WIF sets at each interval -- 2^10, 2^13, 2^14, 2^15 counts
 * (31.25 ms, 0.25 s, 0.5 s, 1 s) by WS1-0; WIF && WIE -> vector 49 ("watch counter"); writing WCL = 0
 * clears the counter. The program's idle loop scans its switches on WIF (WS = 00, 31.25 ms).
 * Subclock ticks derive from phi: one per SUB_PHI_HZ / 32768 phi cycles.
 */
#define SUB_PHI_HZ 16500000u

/*
 * A/D converters (FR60 manual chapter 12): ADCS2 at +0 (ACS3-0 channel, CREG, SCAN), ADCS1 at +1
 * (BUSY INT INTE - STS1 STS0 STAR -), ADCT at +2, results ADTH/ADTL at +4 + 2*(channel & 3). STAR
 * starts a conversion (BUSY) that ends after SUB_ADC_INSNS instructions with INT; in scan mode every
 * channel from ACS to the end of its group of four is converted. This variant has a unit at 0x78
 * (standard) and one at 0x84. Inputs: the body's adc_in(channel), 10-bit; with no body every channel
 * reads full scale (0x3ff, pulled up).
 */
#define SUB_ADC_INSNS 200
typedef struct { uint32_t base; int busy; } SubAdc;
static SubAdc sub_adc[2] = { { 0x078 }, { 0x084 } };

static inline __attribute__((always_inline)) void sub_adc_done(SubAdc *d)
{
    uint8_t cs2 = frn_mcu_io[d->base];
    int ch = cs2 >> 4, last = (cs2 & 0x01) ? (ch | 3) : ch;
    for (; ch <= last; ch++) {
        uint32_t r = d->base + 4 + 2 * (ch & 3);
        uint16_t in = sub_body && sub_body->adc_in ? sub_body->adc_in(ch) : 0x3ff;
        frn_mcu_io[r] = in >> 8;
        frn_mcu_io[r + 1] = in & 0xff;
    }
    frn_mcu_io[d->base + 1] = (frn_mcu_io[d->base + 1] & ~0x80) | 0x40;       /* not BUSY, INT */
}
static uint32_t sub_wt_count;               /* 15-bit */
static uint64_t sub_wt_acc;                 /* phi cycles * 32768, toward the next subclock tick */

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
    FrnMcuUartPeer peer;
} SubUart;
static SubUart sub_uart[] = {
    { 0x060, 27, 30 }, { 0x068, 28, 31 }, { 0x070, 29, 32 }, { 0x0C0, 44, 45 },
};
#define SUB_NUART ((int)(sizeof(sub_uart) / sizeof(sub_uart[0])))

static void sub_irq_update(void);

void frn_mcu_uart_peer(int ch, FrnMcuUartPeer peer)
{
    if (ch >= 0 && ch < SUB_NUART) sub_uart[ch].peer = peer;
}

static void sub_lean_settle(void);

/* the peer pushes a received byte (asynchronous mode) */
void frn_mcu_uart_rx(int ch, uint8_t byte)
{
    if (ch < 0 || ch >= SUB_NUART) return;
    sub_lean_settle();
    sub_uart[ch].rx = byte;
    sub_uart[ch].rdrf = true;
}

static int sub_iolog_left(void)
{
    static int left = -1;
    if (left < 0) { const char *e = getenv("FRN_COMPANION_IOLOG"); left = e ? (atoi(e) > 1 ? atoi(e) : 400) : 0; }
    static long long from = -1;    /* FRN_COMPANION_IOLOG_FROM=n: start at companion instruction n */
    if (from < 0) { const char *f = getenv("FRN_COMPANION_IOLOG_FROM"); from = f ? atoll(f) : 0; }
    if (from && frn_mcu_env && (long long)frn_mcu_env->icount < from) return 0;
    return left > 0 ? left-- : 0;
}

static uint16_t sub_tmcsr(const SubTimer *t) { return frn_mcu_io[t->base + 6] << 8 | frn_mcu_io[t->base + 7]; }

/*
 * Interrupt controller (FR60 manual, ICR00..47 at 0x440): vector v's level is ICR(v-16), bits 4-0
 * with ICR4 fixed 1, so 16..31; 31 disables. Highest priority = lowest level; equal levels -> lower
 * vector. Level-triggered: the request stays while the source is pending.
 */
static void sub_irq_update(void)
{
    uint32_t best_vec = 0, best_lvl = 31;
#define SUB_REQ(v) do { uint32_t l_ = 0x10 | (frn_mcu_io[0x440 + (v) - 16] & 0x0f); \
        if (l_ < best_lvl) { best_lvl = l_; best_vec = (v); } } while (0)
    for (int i = 0; i < SUB_NTMR; i++) {               /* reload timer: UF && INTE */
        uint8_t lo = frn_mcu_io[sub_tmr[i].base + 7];
        if ((lo & 0x04) && (lo & 0x08)) SUB_REQ(sub_tmr[i].vec);
    }
    for (int i = 0; i < 6; i++) {                       /* PPG: IRQF && IREN */
        uint8_t lo = frn_mcu_io[sub_ppg[i].base + 7];
        if (sub_ppg[i].vec && (lo & 0x10) && (lo & 0x20)) SUB_REQ(sub_ppg[i].vec);
    }
    /* external interrupts: EIRR & ENIR; bank 0 (0x40) -> vectors 16..23; bank 1 (0xD0) -> vector 37
     * (bit 0 = main-CPU link REQ) and vector 42 (bit 5 = AF encoder photo-interrupter, shared with TMR2) */
    uint8_t p0 = frn_mcu_io[0x40] & frn_mcu_io[0x41];
    for (int ch = 0; ch < 8; ch++) if (p0 & (1u << ch)) SUB_REQ(16 + ch);
    if ((frn_mcu_io[0xD0] & frn_mcu_io[0xD1]) & ~0x20u) SUB_REQ(37);
    if ((frn_mcu_io[0xD0] & frn_mcu_io[0xD1]) & 0x20u) SUB_REQ(42);
    if ((frn_mcu_io[0xED] & 0xA0) == 0xA0) SUB_REQ(62);       /* OCU compare 1: IOP1 && IOE1 */
    if ((frn_mcu_io[0xEF] & 0x50) == 0x50) SUB_REQ(59);       /* OCU compare 2: IOP2 && IOE2 */
    if ((frn_mcu_io[0xEF] & 0xA0) == 0xA0) SUB_REQ(60);       /* OCU compare 3: IOP3 && IOE3 */
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        uint8_t ssr = frn_mcu_io[u->base];
        if (u->rdrf && (ssr & 0x02)) SUB_REQ(u->vec_rx);
        if (u->tdre && (ssr & 0x01)) SUB_REQ(u->vec_tx);
    }
    if ((frn_mcu_io[0x48C] & 0xC0) == 0xC0) SUB_REQ(49);        /* watch timer: WIF && WIE */
    if ((frn_mcu_io[0x79] & 0x60) == 0x60) SUB_REQ(38);         /* A/D: INT && INTE */
    /* time base (TBCR 0x482): TBIF && TBIE -> vector 47 */
    if ((frn_mcu_io[0x482] & 0xC0) == 0xC0) SUB_REQ(47);
#undef SUB_REQ
    if (frn_mcu_env) {
        frn_mcu_env->ext_irq_vec = best_vec;
        frn_mcu_env->ext_irq_level = best_lvl;
    }
}

/* External interrupt pin (FR60 manual: ELVR, two bits per channel: 00 L level, 01 H level,
 * 10 rising edge, 11 falling edge). Bank 0 = EIRR0/ENIR0/ELVR0 at 0x40/0x41/0x42-43, bank 1 at
 * 0xD0/0xD1/0xD2-D3. */
void frn_mcu_extint(int bank, int ch, int level)
{
    sub_lean_settle();
    uint32_t b = bank ? 0xD0 : 0x40;
    uint16_t elvr = frn_mcu_io[b + 2] << 8 | frn_mcu_io[b + 3];
    int mode = (elvr >> (2 * ch)) & 3, old = sub_extint_lvl[bank][ch];
    int hit = (mode == 0 && !level) || (mode == 1 && level) ||
              (mode == 2 && !old && level) || (mode == 3 && old && !level);
    sub_extint_lvl[bank][ch] = level;
    if (hit) { frn_mcu_io[b] |= 1u << ch; sub_irq_update(); }
}

/* Active-channel bitmasks so frn_mcu_tick / frn_mcu_tick_lean skip idle timers/UARTs/PPGs/ADCs. */
static uint8_t sub_tmr_mask, sub_uart_mask, sub_ppg_mask, sub_adc_mask;

/* one companion instruction has elapsed */
void frn_mcu_tick(void)
{
    bool dirty = false;
    uint64_t was = sub_tb;
    sub_tb += frn_mcu_cpi;
    /* time base (TBCR): TBIF sets each time the selected interval (TBC2-0) elapses */
    static const uint8_t tb_sh[8] = { 11, 12, 13, 22, 23, 24, 25, 26 };
    int sh = tb_sh[(frn_mcu_io[0x482] >> 3) & 7];
    if (unlikely((was >> sh) != (sub_tb >> sh) && !(frn_mcu_io[0x482] & 0x80))) { frn_mcu_io[0x482] |= 0x80; dirty = true; }
    /* reload timers: count source phi/2, /8, /32 (CSL1-0); the counter decrements; an underflow
     * 0000H -> FFFFH sets UF and reloads (RELD = 1) or stops (one-shot, CNTE cleared) */
    static const uint8_t csl_sh[4] = { 1, 3, 5, 5 };
    for (uint32_t tm = sub_tmr_mask; tm; tm &= tm - 1) {
        int i = __builtin_ctz(tm);
        SubTimer *t = &sub_tmr[i];
        uint16_t csr = sub_tmcsr(t);
        /* TMR2 CSL=11 counts external TIN2 (AF encoder photo-interrupter, clocked by frn_mcu_af_pulse). */
        if (i == 2 && ((csr >> 10) & 3) == 3) continue;
        /* MB91F362 reload timer 0 CSL=11 counts external TIN0 (SAFOX VIII pixel clock); ADCS1 STS=01
         * triggers one ADC0 conversion per pixel-clock edge (K100D 0xd0316..0xd0362).  Keep the TIN0
         * rate independent of ADCS1 so an ISR using ADC0 in software mode (STS=00) does not speed up TIN0. */
        bool tin0 = i == 0 && ((csr >> 10) & 3) == 3;
        bool af_adc = tin0 && (frn_mcu_io[0x79] & 0x0cu) == 0x04u;
        uint32_t div = tin0 ? 512u : (1u << csl_sh[(csr >> 10) & 3]);
        for (t->pre += frn_mcu_cpi; t->pre >= div; t->pre -= div) {
            if (af_adc) { sub_adc_done(&sub_adc[0]); dirty = true; }
            if (t->tmr-- != 0) continue;
            frn_mcu_io[t->base + 7] |= 0x04;                      /* UF */
            dirty = true;
            if (csr & 0x10) t->tmr = t->tmrlr;                /* RELD */
            else { t->running = false; sub_tmr_mask &= (uint8_t)~(1u << i); frn_mcu_io[t->base + 7] &= ~0x02; break; }
        }
    }
    if (unlikely(sub_uart_mask)) {
        for (uint32_t um = sub_uart_mask; um; um &= um - 1) {
            int i = __builtin_ctz(um);
            SubUart *u = &sub_uart[i];
            if (--u->busy) continue;
            sub_uart_mask &= (uint8_t)~(1u << i);
            u->tdre = true;
            uint8_t in = u->peer.xfer ? u->peer.xfer(u->peer.opaque, u->tx) : 0xff;
            if (getenv("FRN_COMPANION_UARTLOG"))
                fprintf(stderr, "[companion] uart%d tx 0x%02x rx 0x%02x at %llu\n", i, u->tx, in, (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
            if ((frn_mcu_io[u->base + 3] >> 6) == 2) { u->rx = in; u->rdrf = true; }   /* clock-synchronous */
            dirty = true;
        }
    }
    if (unlikely(sub_ppg_mask)) {
        static const uint8_t cks_sh[4] = { 0, 2, 4, 6 };
        for (uint32_t pm = sub_ppg_mask; pm; pm &= pm - 1) {
            int i = __builtin_ctz(pm);
            SubPpg *g = &sub_ppg[i];
            uint8_t hi = frn_mcu_io[g->base + 6];
            uint32_t div = 1u << cks_sh[(hi >> 2) & 3];
            for (g->pre += frn_mcu_cpi; g->pre >= div; g->pre -= div) {
                uint8_t irs = (frn_mcu_io[g->base + 7] >> 2) & 3;
                if (g->ptmr == g->pdut && (irs & 2)) { frn_mcu_io[g->base + 7] |= 0x10; dirty = true; }
                if (g->ptmr-- != 0) continue;
                if (irs & 1) { frn_mcu_io[g->base + 7] |= 0x10; dirty = true; }     /* borrow */
                if (irs & 1 && getenv("FRN_COMPANION_PPGLOG"))
                    fprintf(stderr, "[companion] ppg%d borrow at %llu (pcsr 0x%04x cks %d)\n", i,
                            (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0), g->pcsr, (hi >> 2) & 3);
                if (hi & 0x20) { g->running = false; sub_ppg_mask &= (uint8_t)~(1u << i); break; }                   /* one-shot */
                g->ptmr = g->pcsr;
            }
        }
    }
    if (!(frn_mcu_io[0xDB] & 0x10)) {                          /* free-running timer 0 + compares 0/1 */
        uint32_t div = 8u << (frn_mcu_io[0xDB] & 3);
        sub_frt_pre += frn_mcu_cpi;
        if (unlikely(sub_frt_pre >= div)) {
            do {
                sub_frt_pre -= div;
                sub_frt++;
                uint8_t ocs = frn_mcu_io[0xED];
                if ((ocs & 0x02) && sub_frt == (frn_mcu_io[0xE8] << 8 | frn_mcu_io[0xE9])) { frn_mcu_io[0xED] |= 0x80; dirty = true; }
                if ((ocs & 0x01) && sub_frt == (frn_mcu_io[0xEA] << 8 | frn_mcu_io[0xEB])) {
                    frn_mcu_io[0xED] |= 0x40;
                    if (frn_mcu_io[0xDB] & 0x08) sub_frt = 0;
                }
            } while (sub_frt_pre >= div);
        }
    }
    if (!(frn_mcu_io[0xD7] & 0x10)) {                          /* free-running timer 1 + compares 2/3 */
        uint32_t div = 8u << (frn_mcu_io[0xD7] & 3);
        sub_frt1_pre += frn_mcu_cpi;
        if (unlikely(sub_frt1_pre >= div)) {
            do {
                sub_frt1_pre -= div;
                sub_frt1++;
                uint8_t ocs = frn_mcu_io[0xEF];
                if ((ocs & 0x02) && sub_frt1 == (frn_mcu_io[0xE4] << 8 | frn_mcu_io[0xE5])) { frn_mcu_io[0xEF] |= 0x80; dirty = true; }
                if ((ocs & 0x01) && sub_frt1 == (frn_mcu_io[0xE6] << 8 | frn_mcu_io[0xE7])) {
                    frn_mcu_io[0xEF] |= 0x40;
                    dirty = true;
                    if (frn_mcu_io[0xD7] & 0x08) sub_frt1 = 0;
                }
            } while (sub_frt1_pre >= div);
        }
    }
    sub_wt_acc += (uint64_t)frn_mcu_cpi * 32768;
    if (unlikely(sub_wt_acc >= SUB_PHI_HZ)) {
        static const uint8_t ws_sh[4] = { 10, 13, 14, 15 };
        do {
            sub_wt_acc -= SUB_PHI_HZ;
            sub_wt_count = (sub_wt_count + 1) & 0x7fff;
            uint32_t m = (1u << ws_sh[(frn_mcu_io[0x48C] >> 1) & 3]) - 1;
            if ((sub_wt_count & m) == 0 && !(frn_mcu_io[0x48C] & 0x80)) { frn_mcu_io[0x48C] |= 0x80; dirty = true; }
        } while (sub_wt_acc >= SUB_PHI_HZ);
    }
    if (unlikely(sub_adc_mask)) {
        for (uint32_t am = sub_adc_mask; am; am &= am - 1) {
            int i = __builtin_ctz(am);
            if (!--sub_adc[i].busy) { sub_adc_mask &= (uint8_t)~(1u << i); sub_adc_done(&sub_adc[i]); dirty = true; }
        }
    }
    if (sub_body && sub_body->tick) sub_body->tick();
    if (unlikely(dirty)) sub_irq_update();
}

/* FRN_JIT=1 horizon / skip-counter for frn_mcu_tick_lean:
 * Between peripheral events (timebase TBIF, reload-timer underflow or TIN0 AF-ADC, UART/ADC completion,
 * PPG borrow or duty match, FRT0/1 compare match, watch-timer WIF) while the body tick is idle
 * (sub_body->tick_idle()), companion ticks only advance counters linearly without firing interrupts or
 * changing register flags.  sub_step() skips calling frn_mcu_tick_lean() while sub_lean_skip > 0, and
 * sub_lean_settle() applies the exact closed-form counter advance for sub_lean_owed skipped ticks before
 * any event tick, I/O read/write, external interrupt/pulse, or async wake (frn_mcu_wake()).
 * Unused by the default loop: there sub_lean_skip and sub_lean_owed stay 0 so sub_lean_settle() is a no-op. */
static int64_t sub_lean_skip, sub_lean_owed;
static bool sub_wake_req;

void frn_mcu_wake(void)
{
    __atomic_store_n(&sub_wake_req, true, __ATOMIC_RELEASE);
}

static void sub_lean_settle(void)
{
    if (!sub_lean_owed) { sub_lean_skip = 0; return; }
    uint64_t n = (uint64_t)sub_lean_owed;
    uint64_t dphi = n * (uint64_t)frn_mcu_cpi;
    sub_lean_owed = 0;
    sub_lean_skip = 0;

    sub_tb += dphi;

    static const uint8_t csl_sh[4] = { 1, 3, 5, 5 };
    for (uint32_t tm = sub_tmr_mask; tm; tm &= tm - 1) {
        int i = __builtin_ctz(tm);
        SubTimer *t = &sub_tmr[i];
        uint16_t csr = sub_tmcsr(t);
        if (i == 2 && ((csr >> 10) & 3) == 3) continue;
        bool tin0 = i == 0 && ((csr >> 10) & 3) == 3;
        uint32_t sh_ = tin0 ? 9u : csl_sh[(csr >> 10) & 3], div = 1u << sh_;
        uint64_t acc = (uint64_t)t->pre + dphi;
        t->tmr = (uint16_t)(t->tmr - (uint16_t)(acc >> sh_));
        t->pre = (uint32_t)(acc & (div - 1));
    }

    if (unlikely(sub_uart_mask)) {
        for (uint32_t um = sub_uart_mask; um; um &= um - 1) {
            int i = __builtin_ctz(um);
            sub_uart[i].busy -= (int)n;
        }
    }

    if (unlikely(sub_ppg_mask)) {
        static const uint8_t cks_sh[4] = { 0, 2, 4, 6 };
        for (uint32_t pm = sub_ppg_mask; pm; pm &= pm - 1) {
            int i = __builtin_ctz(pm);
            SubPpg *g = &sub_ppg[i];
            uint32_t sh_ = cks_sh[(frn_mcu_io[g->base + 6] >> 2) & 3], div = 1u << sh_;
            uint64_t acc = (uint64_t)g->pre + dphi;
            g->ptmr = (uint16_t)(g->ptmr - (uint16_t)(acc >> sh_));
            g->pre = (uint32_t)(acc & (div - 1));
        }
    }

    if (!(frn_mcu_io[0xDB] & 0x10)) {
        uint32_t sh_ = 3u + (frn_mcu_io[0xDB] & 3u), div = 1u << sh_;
        uint64_t acc = (uint64_t)sub_frt_pre + dphi;
        sub_frt = (uint16_t)(sub_frt + (uint16_t)(acc >> sh_));
        sub_frt_pre = (uint32_t)(acc & (div - 1));
    }

    if (!(frn_mcu_io[0xD7] & 0x10)) {
        uint32_t sh_ = 3u + (frn_mcu_io[0xD7] & 3u), div = 1u << sh_;
        uint64_t acc = (uint64_t)sub_frt1_pre + dphi;
        sub_frt1 = (uint16_t)(sub_frt1 + (uint16_t)(acc >> sh_));
        sub_frt1_pre = (uint32_t)(acc & (div - 1));
    }

    {
        uint64_t acc = sub_wt_acc + dphi * 32768ULL;
        uint64_t ticks = acc / SUB_PHI_HZ;
        sub_wt_acc = acc - ticks * SUB_PHI_HZ;
        sub_wt_count = (uint32_t)((sub_wt_count + ticks) & 0x7fffu);
    }

    if (unlikely(sub_adc_mask)) {
        for (uint32_t am = sub_adc_mask; am; am &= am - 1) {
            int i = __builtin_ctz(am);
            sub_adc[i].busy -= (int)n;
        }
    }
}

void frn_mcu_tick_lean(void)
{
    if (sub_lean_skip > 0) { sub_lean_skip--; sub_lean_owed++; return; }
    sub_lean_settle();
    frn_mcu_tick();

    if (sub_body && sub_body->tick && (!sub_body->tick_idle || !sub_body->tick_idle())) {
        sub_lean_skip = 0;
        return;
    }

    /* Compute the earliest future companion tick K >= 1 on which any peripheral event can fire;
     * ticks 1..(K - 1) are guaranteed event-free and skipped in O(1). Cap at 16384 (~1 ms) to keep
     * sub_wt_acc arithmetic tiny and interactive UI events responsive. */
    uint64_t cpi = frn_mcu_cpi;
    uint64_t min_k = 16384ULL;
#define SUB_MIN_K(k_) do { uint64_t _k = (k_); if (_k < min_k) min_k = _k; } while (0)

    if (!(frn_mcu_io[0x482] & 0x80)) {
        static const uint8_t tb_sh[8] = { 11, 12, 13, 22, 23, 24, 25, 26 };
        uint64_t period = 1ULL << tb_sh[(frn_mcu_io[0x482] >> 3) & 7];
        uint64_t rem = period - (sub_tb & (period - 1));
        SUB_MIN_K((rem + cpi - 1) / cpi);
    }

    static const uint8_t csl_sh[4] = { 1, 3, 5, 5 };
    for (uint32_t tm = sub_tmr_mask; tm; tm &= tm - 1) {
        int i = __builtin_ctz(tm);
        SubTimer *t = &sub_tmr[i];
        uint16_t csr = sub_tmcsr(t);
        if (i == 2 && ((csr >> 10) & 3) == 3) continue;
        bool tin0 = i == 0 && ((csr >> 10) & 3) == 3;
        bool af_adc = tin0 && (frn_mcu_io[0x79] & 0x0cu) == 0x04u;
        uint32_t sh_ = tin0 ? 9u : csl_sh[(csr >> 10) & 3];
        uint64_t steps = af_adc ? 1ULL : ((uint64_t)t->tmr + 1ULL);
        uint64_t need = steps << sh_;
        SUB_MIN_K(t->pre >= need ? 1ULL : (need - t->pre + cpi - 1) / cpi);
    }

    if (unlikely(sub_uart_mask)) {
        for (uint32_t um = sub_uart_mask; um; um &= um - 1) {
            int i = __builtin_ctz(um);
            SUB_MIN_K(sub_uart[i].busy > 0 ? (uint64_t)sub_uart[i].busy : 1ULL);
        }
    }

    if (unlikely(sub_ppg_mask)) {
        static const uint8_t cks_sh[4] = { 0, 2, 4, 6 };
        for (uint32_t pm = sub_ppg_mask; pm; pm &= pm - 1) {
            int i = __builtin_ctz(pm);
            SubPpg *g = &sub_ppg[i];
            uint32_t sh_ = cks_sh[(frn_mcu_io[g->base + 6] >> 2) & 3];
            uint8_t irs = (frn_mcu_io[g->base + 7] >> 2) & 3;
            uint64_t steps = ((irs & 2) && g->pdut <= g->ptmr)
                           ? ((uint64_t)(g->ptmr - g->pdut) + 1ULL)
                           : ((uint64_t)g->ptmr + 1ULL);
            uint64_t need = steps << sh_;
            SUB_MIN_K(g->pre >= need ? 1ULL : (need - g->pre + cpi - 1) / cpi);
        }
    }

    if (!(frn_mcu_io[0xDB] & 0x10)) {
        uint8_t ocs = frn_mcu_io[0xED];
        if (ocs & 0x03) {
            uint32_t sh_ = 3u + (frn_mcu_io[0xDB] & 3u);
            uint64_t ev = 0;
            if (ocs & 0x02) {
                uint32_t d1 = (uint16_t)(((frn_mcu_io[0xE8] << 8) | frn_mcu_io[0xE9]) - sub_frt);
                ev = d1 ? d1 : 65536u;
            }
            if (ocs & 0x01) {
                uint32_t d0 = (uint16_t)(((frn_mcu_io[0xEA] << 8) | frn_mcu_io[0xEB]) - sub_frt);
                uint64_t s0 = d0 ? d0 : 65536u;
                if (!ev || s0 < ev) ev = s0;
            }
            uint64_t need = ev << sh_;
            SUB_MIN_K(sub_frt_pre >= need ? 1ULL : (need - sub_frt_pre + cpi - 1) / cpi);
        }
    }

    if (!(frn_mcu_io[0xD7] & 0x10)) {
        uint8_t ocs = frn_mcu_io[0xEF];
        if (ocs & 0x03) {
            uint32_t sh_ = 3u + (frn_mcu_io[0xD7] & 3u);
            uint64_t ev = 0;
            if (ocs & 0x02) {
                uint32_t d1 = (uint16_t)(((frn_mcu_io[0xE4] << 8) | frn_mcu_io[0xE5]) - sub_frt1);
                ev = d1 ? d1 : 65536u;
            }
            if (ocs & 0x01) {
                uint32_t d0 = (uint16_t)(((frn_mcu_io[0xE6] << 8) | frn_mcu_io[0xE7]) - sub_frt1);
                uint64_t s0 = d0 ? d0 : 65536u;
                if (!ev || s0 < ev) ev = s0;
            }
            uint64_t need = ev << sh_;
            SUB_MIN_K(sub_frt1_pre >= need ? 1ULL : (need - sub_frt1_pre + cpi - 1) / cpi);
        }
    }

    if (!(frn_mcu_io[0x48C] & 0x80)) {
        static const uint8_t ws_sh[4] = { 10, 13, 14, 15 };
        uint32_t m = (1u << ws_sh[(frn_mcu_io[0x48C] >> 1) & 3]) - 1;
        uint64_t s = (uint64_t)(m + 1u) - (sub_wt_count & m);
        uint64_t need = s * (uint64_t)SUB_PHI_HZ;
        uint64_t step = cpi * 32768ULL;
        SUB_MIN_K(sub_wt_acc >= need ? 1ULL : (need - sub_wt_acc + step - 1) / step);
    }

    if (unlikely(sub_adc_mask)) {
        for (uint32_t am = sub_adc_mask; am; am &= am - 1) {
            int i = __builtin_ctz(am);
            SUB_MIN_K(sub_adc[i].busy > 0 ? (uint64_t)sub_adc[i].busy : 1ULL);
        }
    }
#undef SUB_MIN_K
    sub_lean_skip = (int64_t)(min_k > 0 ? min_k - 1 : 0);
}

/* The FR60 up/down counters' count registers: channel 0 at 0xB3 (UDCR0), channel 1 at 0xB2 (UDCR1). The
 * quadrature inputs are not modelled; the body turns a counter with frn_mcu_udc_add(). */
static uint8_t sub_udc[2];
void frn_mcu_udc_add(int ch, uint8_t delta)
{
    if (ch == 0 || ch == 1) __atomic_add_fetch(&sub_udc[ch], delta, __ATOMIC_RELAXED);
}

/* the level of each input pin of a port: the body's, else all high (pulled up) */
static uint8_t sub_pins(uint32_t a)
{
    return sub_body && sub_body->port_pins ? sub_body->port_pins(a) : 0xff;
}

static uint8_t sub_rd8(uint32_t a)
{
    if (a == 0xB3) return __atomic_load_n(&sub_udc[0], __ATOMIC_RELAXED);
    if (a == 0xB2) return __atomic_load_n(&sub_udc[1], __ATOMIC_RELAXED);
    if (a == 0xB5 || a == 0xB9) return frn_mcu_io[a] | 0x08;   /* CCRL: the counter-clear bit reads 1 */
    if (a < 0x10) {                                        /* PDR0-F; DDR at 0x400+ (1 = output) */
        uint8_t ddr = frn_mcu_io[0x400 + a];
        uint8_t v = (frn_mcu_io[a] & ddr) | (sub_pins(a) & ~ddr);
        /* Port 4 bits 0-3 multiplex PPG0-3 outputs when PFR4 (0x424) selects peripheral function:
         * K100D P-TTL pre-flash (0xd7d8c / 0xd8086) polls PDR4 bit 3 to sync AE reads to PPG3. */
        if (a == 4) {
            uint8_t pfr4 = frn_mcu_io[0x424];
            for (int i = 0; i < 4; i++) {
                if ((pfr4 & (1u << i)) && sub_ppg[i].running) {
                    SubPpg *g = &sub_ppg[i];
                    uint8_t osel = frn_mcu_io[g->base + 7] & 1u;
                    uint8_t pgms = frn_mcu_io[g->base + 6] & 1u;
                    uint8_t lvl = pgms ? osel : ((uint8_t)(g->ptmr <= g->pdut) ^ osel);
                    if (lvl) v |= (1u << i); else v &= ~(1u << i);
                }
            }
        }
        return v;
    }
    for (int i = 0; i < SUB_NTMR; i++) {                   /* TMR: the running count; TRG reads 0 */
        SubTimer *t = &sub_tmr[i];
        if (a == t->base + 2) return t->tmr >> 8;
        if (a == t->base + 3) return t->tmr & 0xff;
        if (a == t->base + 7) return frn_mcu_io[a] & ~0x01;
    }
    for (int i = 0; i < 6; i++) {                          /* PTMR: the running count */
        SubPpg *g = &sub_ppg[i];
        if (a == g->base) return g->ptmr >> 8;
        if (a == g->base + 1) return g->ptmr & 0xff;
        if (a == g->base + 6) return frn_mcu_io[a] & ~0x40;    /* STGR reads 0 */
    }
    if (a == 0xD4) return sub_frt1 >> 8;                   /* TCDT1: the running count */
    if (a == 0xD5) return sub_frt1 & 0xff;
    if (a == 0xD8) return sub_frt >> 8;                    /* TCDT0: the running count */
    if (a == 0xD9) return sub_frt & 0xff;
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) return (frn_mcu_io[a] & 0x07) | (u->rdrf ? 0x10 : 0) | (u->tdre ? 0x08 : 0);
        if (a == u->base + 1) { u->rdrf = false; sub_irq_update(); return u->rx; }
    }
    return frn_mcu_io[a];
}

/* FRN_COMPANION_IOHIST=1: per on-chip I/O byte, how often the companion firmware writes it, how many distinct
 * values, the last value and the PC of the last write -- printed at exit, most-written first. The census of the
 * firmware's OUTPUTS (port data registers toggling LEDs/segments, PWM/PPG setups, serial display traffic): an
 * address written with changing values that no model consumes is an output device the emulator doesn't show. */
#define SUB_IOH_N 0x800
static struct { uint64_t n; uint32_t pc; uint8_t last; uint8_t seen[32]; } *sub_ioh;
static void sub_ioh_dump(void)
{
    if (!sub_ioh) return;
    int idx[SUB_IOH_N], k = 0;
    for (int a = 0; a < SUB_IOH_N; a++) if (sub_ioh[a].n) idx[k++] = a;
    for (int i = 1; i < k; i++) for (int j = i; j > 0 && sub_ioh[idx[j]].n > sub_ioh[idx[j - 1]].n; j--) {
        int x = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = x; }
    fprintf(stderr, "[companion-iohist] %d I/O bytes written\n", k);
    for (int i = 0; i < k; i++) {
        int a = idx[i], d = 0;
        for (int b = 0; b < 256; b++) d += (sub_ioh[a].seen[b >> 3] >> (b & 7)) & 1;
        fprintf(stderr, "[companion-iohist] io 0x%03x writes %llu distinct %d last 0x%02x pc 0x%05x\n", a,
                (unsigned long long)sub_ioh[a].n, d, sub_ioh[a].last, sub_ioh[a].pc);
    }
}
long k10d_main_ic(void);
/* FRN_COMPANION_IOWATCH=0x000,0x009,...: log every write to those I/O bytes with the MAIN CPU's instruction count
 * (the time base the [input] step lines use) and the companion's, so an output pin can be tied to a button press */
static uint8_t sub_iow[SUB_IOH_N]; static int sub_iow_on = -1;
static inline void sub_iow_note(uint32_t a, uint8_t v)
{
    if (sub_iow_on < 0) {
        const char *s = getenv("FRN_COMPANION_IOWATCH"); sub_iow_on = s ? 1 : 0;
        for (; s && *s; ) { char *e; unsigned long x = strtoul(s, &e, 0); if (e == s) break; if (x < SUB_IOH_N) sub_iow[x] = 1; s = *e ? e + 1 : e; }
    }
    if (sub_iow_on && a < SUB_IOH_N && sub_iow[a])
        fprintf(stderr, "[iow] io 0x%03x = 0x%02x main %ld sub %llu pc 0x%05x\n", a, v, k10d_main_ic(),
                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0), frn_mcu_env ? frn_mcu_env->pc : 0);
}
static inline void sub_ioh_note(uint32_t a, uint8_t v)
{
    static int on = -1;
    if (on < 0) { on = getenv("FRN_COMPANION_IOHIST") ? 1 : 0; if (on) { sub_ioh = calloc(SUB_IOH_N, sizeof *sub_ioh); atexit(sub_ioh_dump); } }
    if (!on || a >= SUB_IOH_N) return;
    sub_ioh[a].n++; sub_ioh[a].last = v; sub_ioh[a].seen[v >> 3] |= 1u << (v & 7);
    sub_ioh[a].pc = frn_mcu_env ? frn_mcu_env->pc : 0;
}
static void sub_wr8(uint32_t a, uint8_t v)
{
    sub_ioh_note(a, v); sub_iow_note(a, v);
    /* Up/down counter control CCRL0 (0xB5) / CCRL1 (0xB9): writing 0 to bit 3 clears that channel's count
     * (UDCR0 0xB3 / UDCR1 0xB2). The companion clears both on its ~10 s meter-off path and zeroes its own
     * baselines (0x3c04e/0x3c04f) with them; a count left standing there reads back as a fresh detent, which
     * re-arms the meter timer and repeats every cycle. */
    if (a == 0xB5 && !(v & 0x08)) __atomic_store_n(&sub_udc[0], 0, __ATOMIC_RELAXED);
    if (a == 0xB9 && !(v & 0x08)) __atomic_store_n(&sub_udc[1], 0, __ATOMIC_RELAXED);
    if (sub_body && sub_body->io_write) sub_body->io_write(a, v);
    for (int i = 0; i < SUB_NTMR; i++) {
        SubTimer *t = &sub_tmr[i];
        if (a == t->base + 0) { t->tmrlr = (t->tmrlr & 0x00ff) | v << 8; frn_mcu_io[a] = v; return; }
        if (a == t->base + 1) { t->tmrlr = (t->tmrlr & 0xff00) | v; frn_mcu_io[a] = v; return; }
        if (a == t->base + 7) {
            /* UF: write 0 clears, 1 keeps; CNTE: count enable; TRG: load TMRLR and start (with CNTE) */
            uint8_t uf = (v & 0x04) ? (frn_mcu_io[a] & 0x04) : 0;
            frn_mcu_io[a] = (v & ~0x05) | uf;
            if (!(v & 0x02)) { t->running = false; sub_tmr_mask &= (uint8_t)~(1u << i); }
            else if (v & 0x01) { t->tmr = t->tmrlr; t->pre = 0; t->running = true; sub_tmr_mask |= (uint8_t)(1u << i); }
            sub_irq_update();
            return;
        }
    }
    for (int i = 0; i < 6; i++) {
        SubPpg *g = &sub_ppg[i];
        uint32_t o = a - g->base;
        if (a < g->base || o > 7) continue;
        if (o == 2) { g->pcsr = (g->pcsr & 0x00ff) | v << 8; return; }
        if (o == 3) { g->pcsr = (g->pcsr & 0xff00) | v; return; }
        if (o == 4) { g->pdut = (g->pdut & 0x00ff) | v << 8; return; }
        if (o == 5) { g->pdut = (g->pdut & 0xff00) | v; return; }
        if (o == 6) {                                       /* PCNH: CNTE, STGR (trigger) */
            if (getenv("FRN_COMPANION_PPGLOG"))
                fprintf(stderr, "[companion] ppg%d PCNH 0x%02x PCNL 0x%02x pcsr 0x%04x at %llu\n", i, v, frn_mcu_io[g->base + 7],
                        g->pcsr, (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
            frn_mcu_io[a] = v & ~0x40;
            if (!(v & 0x80)) { g->running = false; sub_ppg_mask &= (uint8_t)~(1u << i); }
            else if ((v & 0x40) && (!g->running || (v & 0x10))) {
                g->ptmr = g->pcsr; g->pre = 0; g->running = true; sub_ppg_mask |= (uint8_t)(1u << i);
                if (((frn_mcu_io[g->base + 7] >> 2) & 3) == 0) frn_mcu_io[g->base + 7] |= 0x10;   /* IRS 00 */
            }
            sub_irq_update();
            return;
        }
        if (o == 7) {                                       /* PCNL: IRQF write 0 clears, 1 keeps */
            frn_mcu_io[a] = (v & ~0x10) | ((v & 0x10) ? (frn_mcu_io[a] & 0x10) : 0);
            sub_irq_update();
            return;
        }
        break;
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) { frn_mcu_io[a] = v & 0x07; sub_irq_update(); return; }   /* BDS RIE TIE */
        if (a == u->base + 1) {
            u->tx = v; u->tdre = false;
            u->busy = SUB_UART_INSNS;
            sub_uart_mask |= (uint8_t)(1u << i);
            if (sub_body && sub_body->uart_tx) sub_body->uart_tx(i, v);
            sub_irq_update();
            return;
        }
    }
    for (int i = 0; i < 2; i++) {                          /* ADCS1: STAR starts, BUSY 0 stops, INT 0 clears */
        SubAdc *d = &sub_adc[i];
        if (a != d->base + 1) continue;
        uint8_t old = frn_mcu_io[a];
        frn_mcu_io[a] = (v & 0x3c) | ((v & 0x40) ? (old & 0x40) : 0) | ((v & 0x80) ? (old & 0x80) : 0);
        if (!(v & 0x80)) { d->busy = 0; sub_adc_mask &= (uint8_t)~(1u << i); }
        if ((v & 0x02) && !d->busy) { d->busy = SUB_ADC_INSNS; sub_adc_mask |= (uint8_t)(1u << i); frn_mcu_io[a] = (frn_mcu_io[a] | 0x80) & ~0x40; }
        sub_irq_update();
        return;
    }
    if (a == 0xD4) { sub_frt1 = (sub_frt1 & 0x00ff) | v << 8; return; }   /* TCDT1: load the count */
    if (a == 0xD5) { sub_frt1 = (sub_frt1 & 0xff00) | v; return; }
    if (a == 0xD7) { if (v & 0x04) { sub_frt1 = 0; sub_frt1_pre = 0; } frn_mcu_io[a] = v & ~0x04; return; }
    if (a == 0xD8) { sub_frt = (sub_frt & 0x00ff) | v << 8; return; }   /* TCDT0: load the count */
    if (a == 0xD9) { sub_frt = (sub_frt & 0xff00) | v; return; }
    if (a == 0xDB) { if (v & 0x04) sub_frt = 0; frn_mcu_io[a] = v & ~0x04; return; }   /* TCCS0: CLR */
    if (a == 0xED) { frn_mcu_io[a] = (v & 0x3f) | (frn_mcu_io[a] & v & 0xc0); sub_irq_update(); return; }
    if (a == 0xEF) { frn_mcu_io[a] = (v & 0x3f) | (frn_mcu_io[a] & v & 0xc0); sub_irq_update(); return; }
    if (a == 0x48C) {                                      /* WPCR: WIF write 0 clears; WCL 0 clears count */
        frn_mcu_io[a] = (v & ~0x80) | ((v & 0x80) ? (frn_mcu_io[a] & 0x80) : 0);
        if (!(v & 0x01)) sub_wt_count = 0;
        sub_irq_update();
        return;
    }
    if (a == 0x482) {                                      /* TBCR: TBIF write 0 clears, 1 keeps */
        frn_mcu_io[a] = (v & ~0x80) | ((v & 0x80) ? (frn_mcu_io[a] & 0x80) : 0);
        sub_irq_update();
        return;
    }
    if (a == 0x483) {                                      /* CTBR: A5H then 5AH clears the counter */
        if (sub_ctbr_armed && v == 0x5A) sub_tb = 0;
        sub_ctbr_armed = (v == 0xA5);
        return;
    }
    if (a == 0x40 || a == 0xD0) { frn_mcu_io[a] &= v; sub_irq_update(); return; }   /* EIRR: write 0 clears */
    frn_mcu_io[a] = v;
    if (sub_body && sub_body->io_written) sub_body->io_written(a, v);
    if ((a >= 0x440 && a < 0x470) || a == 0x41 || a == 0xD1) sub_irq_update();  /* ICR, ENIR */
}

uint32_t frn_mcu_io_read(uint32_t off, unsigned size)
{
    sub_lean_settle();
    uint32_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | sub_rd8(off + i);
    if (unlikely(sub_iolog_left()))
        fprintf(stderr, "[companion] rd io 0x%03x sz%u = 0x%0*x pc 0x%05x rp 0x%05x\n", off, size,
                size * 2, v, frn_mcu_env ? frn_mcu_env->pc : 0,
                frn_mcu_env ? frn_mcu_env->rp : 0);
    return v;
}

void frn_mcu_io_write(uint32_t off, uint32_t v, unsigned size)
{
    sub_lean_settle();
    if (unlikely(sub_iolog_left()))
        fprintf(stderr, "[companion] wr io 0x%03x sz%u = 0x%0*x pc 0x%05x rp 0x%05x\n", off, size,
                size * 2, v, frn_mcu_env ? frn_mcu_env->pc : 0,
                frn_mcu_env ? frn_mcu_env->rp : 0);
    for (unsigned i = 0; i < size; i++) sub_wr8(off + i, v >> (8 * (size - 1 - i)));
}

static uint64_t sub_io_read(void *o, hwaddr off, unsigned size)
{
    return frn_mcu_io_read((uint32_t)off, size);
}

static void sub_io_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    frn_mcu_io_write((uint32_t)off, (uint32_t)v, size);
}

/*
 * Internal flash (MB91F36x, 256 KiB): FLCR at 0x7000 (bit 6 RDY, bit 1 WE), FLWC 0x7004 (wait
 * states). Programming is by 16-bit command writes into the flash while WE is set: unlock 0xAA to
 * 0x000D5556 and 0x55 to 0x000CAAAA, then 0xA0 + one half-word (programs: AND), or 0x80 + unlock +
 * 0x30 at a sector address (erases that sector's half of the two interleaved 16-bit banks: lanes +0
 * or +2 of each 4 bytes); 0xF0 resets. Sectors: 0xC0000 128K, 0xE0000 64K, 0xF0000 16K, 0xF4000 16K,
 * 0xF8000 32K (the program's table at 0x000F897C). Operations complete at once (RDY reads 1).
 */
static int sub_fl_state;
static bool sub_fl_dirty;

static void sub_fl_sector(uint32_t a, uint32_t *base, uint32_t *len)
{
    if (a < 0xE0000u)      { *base = 0xC0000u; *len = 0x20000u; }
    else if (a < 0xF0000u) { *base = 0xE0000u; *len = 0x10000u; }
    else if (a < 0xF4000u) { *base = 0xF0000u; *len = 0x04000u; }
    else if (a < 0xF8000u) { *base = 0xF4000u; *len = 0x04000u; }
    else                   { *base = 0xF8000u; *len = 0x08000u; }
}

static uint64_t sub_flash_read(void *o, hwaddr off, unsigned size)
{
    const uint8_t *p = (const uint8_t *)memory_region_get_ram_ptr(&sub_flash) + off;
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | p[i];
    return v;
}

static void sub_flash_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    uint8_t *rom = memory_region_get_ram_ptr(&sub_flash);
    uint32_t a = (SUB_FLASH_BASE + off) & ~1u, d = (size == 1) ? v : (v >> (8 * (size - 2))) & 0xffff;
    static int fllog = -1;     /* FRN_COMPANION_FLLOG=n: log the first n flash command writes */
    if (fllog < 0) { const char *e = getenv("FRN_COMPANION_FLLOG"); fllog = e ? atoi(e) : 0; }
    if (fllog > 0) {
        fllog--;
        fprintf(stderr, "[companion] flash wr 0x%05x sz%u = 0x%llx (word 0x%04x) state %d flcr 0x%02x pc 0x%x\n",
                SUB_FLASH_BASE + (unsigned)off, size, (unsigned long long)v, d, sub_fl_state, sub_flctl_store[0],
                frn_mcu_env ? frn_mcu_env->pc : 0);
    }
    if (!(sub_flctl_store[0] & 0x02)) return;                 /* WE off: the array is read-only */
    switch (sub_fl_state) {
    case 0: case 3:
        if ((d & 0xff) == 0xf0) { sub_fl_state = 0; break; }
        sub_fl_state = (a == 0xD5556u && (d & 0xff) == 0xaa) ? sub_fl_state + 1 : 0;
        break;
    case 1: case 4:
        sub_fl_state = (a == 0xCAAAAu && (d & 0xff) == 0x55) ? sub_fl_state + 1 : 0;
        break;
    case 2:
        sub_fl_state = (a == 0xD5556u && (d & 0xff) == 0xa0) ? 10 :
                       (a == 0xD5556u && (d & 0xff) == 0x80) ? 3 : 0;
        break;
    case 5:
        if ((d & 0xff) == 0x30) {
            uint32_t sb, sl;
            sub_fl_sector(a, &sb, &sl);
            for (uint32_t x = a & 2; x < sl; x += 4) { rom[sb - SUB_FLASH_BASE + x] = 0xff; rom[sb - SUB_FLASH_BASE + x + 1] = 0xff; }
            sub_fl_dirty = true;
        }
        sub_fl_state = 0;
        break;
    case 10:
        rom[a - SUB_FLASH_BASE] &= d >> 8;
        rom[a - SUB_FLASH_BASE + 1] &= d & 0xff;
        sub_fl_dirty = true;
        sub_fl_state = 0;
        break;
    default:
        sub_fl_state = 0;
    }
}

static const MemoryRegionOps sub_flash_ops = {
    .read = sub_flash_read, .write = sub_flash_write, .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

static uint64_t sub_flctl_read(void *o, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | (sub_flctl_store[off + i] | (off + i == 0 ? 0x40 : 0));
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

int frn_mcu_enabled(void)
{
    static int on = -1;
    if (on < 0) on = !(getenv("FRN_COMPANION") && getenv("FRN_COMPANION")[0] == '0');   /* default on */
    return on;
}

void frn_mcu_init(const char *cpu_type, const uint8_t *image, size_t image_len, size_t prog_offset,
                  const FrnMcuBody *body)
{
    if (!frn_mcu_enabled()) return;
    sub_body = body;
    if (image_len < prog_offset + SUB_FLASH_SIZE) {
        error_report("FRN_COMPANION needs the full image (companion program at 0x%zx)",
                     prog_offset);
        exit(1);
    }

    memory_region_init(&sub_root, NULL, "frn.mcu", 0x100000000ULL);
    memory_region_init_io(&sub_io_mr, NULL, &sub_io_ops, NULL, "frn.mcu.io", SUB_IO_SIZE);
    memory_region_add_subregion(&sub_root, SUB_IO_BASE, &sub_io_mr);
    const char *cpi = getenv("FRN_COMPANION_CPI");
    if (cpi && atoi(cpi) > 0) frn_mcu_cpi = atoi(cpi);
    memset(frn_mcu_io + 0x440, 0x1f, 0x30);              /* ICRs reset to level 31 (disabled) */
    frn_mcu_io[0xD7] = 0x10;                             /* TCCS1 resets stopped (STOP=1) */
    for (int i = 0; i < SUB_NUART; i++) sub_uart[i].tdre = true;   /* SSR reset 00001000B */
    if (body && body->init) body->init();
    for (int i = 0; body && i < SUB_NUART; i++) sub_uart[i].peer = body->uart[i];
    memory_region_init_io(&sub_flctl, NULL, &sub_flctl_ops, NULL, "frn.mcu.flctl",
                          SUB_FLCTL_SIZE);
    memory_region_add_subregion(&sub_root, SUB_FLCTL_BASE, &sub_flctl);
    memory_region_init_ram(&sub_ram, NULL, "frn.mcu.ram", SUB_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_RAM_BASE, &sub_ram);
    memory_region_init_rom_device(&sub_flash, NULL, &sub_flash_ops, NULL, "frn.mcu.flash",
                                  SUB_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_FLASH_BASE, &sub_flash);
    memcpy(memory_region_get_ram_ptr(&sub_flash), image + prog_offset, SUB_FLASH_SIZE);
    frn_mcu_ram_host = memory_region_get_ram_ptr(&sub_ram);
    frn_mcu_flash_host = memory_region_get_ram_ptr(&sub_flash);
    frn_mcu_flash_mr = &sub_flash;
    uint32_t code_end = SUB_FLASH_BASE + SUB_FLASH_SIZE;
    const char *xrom = getenv("FRN_COMPANION_XROM");
    if (xrom && *xrom) {
        static MemoryRegion sub_xrom;
        gchar *buf = NULL; gsize n = 0; GError *err = NULL;
        if (!g_file_get_contents(xrom, &buf, &n, &err) || n == 0 || n > SUB_XROM_MAX) {
            error_report("frn_mcu: FRN_COMPANION_XROM=%s: %s", xrom,
                         err ? err->message : (n ? "larger than 1 MiB" : "empty"));
            exit(1);
        }
        uint32_t sz = ((uint32_t)n + 0xfffu) & ~0xfffu;
        memory_region_init_rom(&sub_xrom, NULL, "frn.mcu.xrom", sz, &error_fatal);
        memset(memory_region_get_ram_ptr(&sub_xrom), 0xff, sz);
        memcpy(memory_region_get_ram_ptr(&sub_xrom), buf, n);
        memory_region_add_subregion(&sub_root, SUB_XROM_BASE, &sub_xrom);
        g_free(buf);
        code_end = SUB_XROM_BASE + sz;     /* contiguous with the flash: one handler range */
        frn_mcu_xrom_base = SUB_XROM_BASE;
        sub_xrom_ptr = memory_region_get_ram_ptr(&sub_xrom); sub_xrom_size = sz;
        frn_mcu_xrom_host = sub_xrom_ptr; frn_mcu_xrom_size = sz;
        fprintf(stderr, "[companion] extra code ROM: %s, %u bytes at 0x%06x\n", xrom, (unsigned)n, SUB_XROM_BASE);
    }

    /* the reset state lives in the CPU (survives reset); FR reset loads PC from the vector */
    Object *obj = object_new(cpu_type);
    CPUFRNState *env = &FRN_CPU(obj)->env;
    const uint8_t *vec = image + prog_offset + (SUB_TBR_RESET + 0x3FC - SUB_FLASH_BASE);
    env->reset_pc = (uint32_t)vec[0] << 24 | vec[1] << 16 | vec[2] << 8 | vec[3];
    env->reset_tbr = SUB_TBR_RESET;
    env->reset_state_set = true;
    env->board_main = false;
    env->code_lo = SUB_FLASH_BASE;
    env->code_hi = code_end;
    /* the interpreter's direct memory: RAM, the flash (direct only in ROM mode), the extra code ROM */
    FrnMemWindow win[3] = {
        { FRN_MCU_RAM_BASE, FRN_MCU_RAM_SIZE, FRN_MCU_RAM_SIZE, frn_mcu_ram_host, NULL, 0, frn_mcu_ram_host },
        { FRN_MCU_FLASH_BASE, FRN_MCU_FLASH_SIZE, FRN_MCU_FLASH_SIZE, frn_mcu_flash_host, frn_mcu_flash_mr, 0, NULL },
        { FRN_MCU_XROM_BASE, frn_mcu_xrom_size, frn_mcu_xrom_size, frn_mcu_xrom_host, NULL, 0, NULL },
    };
    frn_set_windows(env, win, frn_mcu_xrom_size ? 3 : 2);
    object_property_set_link(obj, "memory", OBJECT(&sub_root), &error_fatal);
    object_property_set_bool(obj, "start-powered-off", true, &error_fatal);
    qdev_realize(DEVICE(obj), NULL, &error_fatal);
    object_unref(obj);
    cpu_reset(CPU(obj));                 /* ILM 15, I = 0, S = 0, PC/TBR from the reset state */
    frn_mcu_env = env;
    fprintf(stderr, "[companion] FR CPU up: reset PC 0x%05x, TBR 0x%05x\n", env->pc, env->tbr);
}

const uint8_t *frn_mcu_flash(void)
{
    return frn_mcu_env ? memory_region_get_ram_ptr(&sub_flash) : NULL;
}

int frn_mcu_flash_dirty(void) { return sub_fl_dirty; }

uint16_t frn_mcu_tmr0(uint16_t *rlr)
{
    sub_lean_settle();
    if (rlr) *rlr = sub_tmr[0].tmrlr;
    return sub_tmr[0].tmr;
}
void frn_mcu_af_pulse(void)
{
    sub_lean_settle();
    SubTimer *t = &sub_tmr[2];
    if (t->running && ((sub_tmcsr(t) >> 10) & 3) == 3) {
        if (t->tmr-- == 0) {
            frn_mcu_io[t->base + 7] |= 0x04;               /* UF */
            if (sub_tmcsr(t) & 0x10) t->tmr = t->tmrlr;    /* RELD */
            else { t->running = false; sub_tmr_mask &= (uint8_t)~(1u << 2); frn_mcu_io[t->base + 7] &= ~0x02; }
        }
    }
    frn_mcu_io[0xD0] |= 0x20;                              /* EIRR1 ch5 -> vec 42 when ENIR1 b5 set */
    sub_irq_update();
}

/*
 * The companion runs one instruction per FRN_COMPANION_RATIO (default 4) main ones, stepped after each main
 * batch so both stay on the instruction time base (deterministic).
 */
static inline __attribute__((always_inline)) void sub_step(CPUFRNState *c, long *pclog_p, const int lean)
{
    long pclog = *pclog_p;
    c->icount++;
    frn_cpu_take_irq(c);
    static long long pcfrom = -1;   /* FRN_COMPANION_PCLOG_FROM=n: start at its instruction n */
    if (pcfrom < 0) { const char *f = getenv("FRN_COMPANION_PCLOG_FROM"); pcfrom = f ? atoll(f) : 0; }
    if (unlikely(pclog > 0) && (long long)c->icount >= pcfrom) {
        pclog--; *pclog_p = pclog;
        fprintf(stderr, "[companion] #%llu pc 0x%05x sp 0x%05x r4 %08x r12 %08x ilm %u i %u\n",
                (unsigned long long)c->icount, c->pc, c->regs[15], c->regs[4], c->regs[12],
                c->ilm, c->i_flag);
    }
    /* the recompiled companion (FRN_COMPANION_XROM) runs only from its extra ROM: an instruction
     * fetched below it is stock code -- a hybrid. Halt, loudly. */
    if (unlikely(frn_mcu_xrom_base && c->pc < frn_mcu_xrom_base)
        && !frn_mcu_ours_in_ram(c->pc)) {
        fprintf(stderr, "\n[companion] *** STOCK CODE EXECUTED at 0x%05x (rp 0x%05x, ic %llu): the "
                "recompiled companion must not run stock code ***\n", c->pc, c->rp,
                (unsigned long long)c->icount);
        exit(3);
    }
    frn_cpu_exec(c, lean);
    if (lean) {
        if (likely(sub_lean_skip > 0)) {
            sub_lean_skip--;
            sub_lean_owed++;
        } else {
            frn_mcu_tick_lean();
        }
    } else {
        frn_mcu_tick();
    }
}

void frn_mcu_run(CPUFRNState *main, int insns, int lean)
{
    if (!frn_mcu_env) return;
    static int owed;
    CPUFRNState *c = frn_mcu_env;
    static long pclog = -1;   /* FRN_COMPANION_PCLOG=n: log its first n instructions */
    if (pclog < 0) { const char *pl = getenv("FRN_COMPANION_PCLOG"); pclog = pl ? strtol(pl, NULL, 0) : 0; }
    static int ratio = -1;    /* FRN_COMPANION_RATIO: main instructions per companion one */
    if (ratio < 0) { const char *rr = getenv("FRN_COMPANION_RATIO"); ratio = rr && atoi(rr) > 0 ? atoi(rr) : 4; }
    if (lean) {
        if (unlikely(__atomic_load_n(&sub_wake_req, __ATOMIC_ACQUIRE))) {
            __atomic_store_n(&sub_wake_req, false, __ATOMIC_RELAXED);
            sub_lean_settle();
        }
        for (owed += insns; owed >= ratio; owed -= ratio) sub_step(c, &pclog, 1);
    } else {
        for (owed += insns; owed >= ratio; owed -= ratio) sub_step(c, &pclog, 0);
    }
}
