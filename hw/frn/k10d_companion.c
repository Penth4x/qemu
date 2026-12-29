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
#include "k10d_sound.h"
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
/* FRN_COMPANION_XROM=<file>: an extra code ROM at 0x100000 (up to 1 MiB), right after the flash, for a
 * recompiled companion whose code does not fit the 256 KiB flash. Emulator-only: the real part has no
 * memory there. Unset (the default) maps nothing and changes nothing. */
#define SUB_XROM_BASE   0x00100000u
#define SUB_XROM_MAX    0x00100000u
/* with FRN_COMPANION_XROM loaded, the companion's code is ALL in the extra ROM: an instruction fetched from
 * the stock flash below it means stock code ran (a hybrid). target/frn/op_helper.c halts on it. 0 = no XROM. */
uint32_t k10d_companion_xrom_base;
static const uint8_t *sub_xrom_ptr; static uint32_t sub_xrom_size;
static MemoryRegion sub_ram;
uint8_t *k10d_comp_ram_host, *k10d_comp_flash_host;
MemoryRegion *k10d_comp_flash_mr;
const uint8_t *k10d_comp_xrom_host;
uint32_t k10d_comp_xrom_size;

/* FRN_COMPANION_RAMCODE=run,size,load: the recompiled companion copies code (its RAM flasher) from its extra
 * ROM at load to RAM at run and executes it there. An instruction fetched in [run, run+size) is ours only if
 * the bytes at pc still equal the XROM image at load+(pc-run): anything else in that RAM (stale data, stock
 * code) is still reported by the stock-code guard. Returns 1 when pc is such a verified RAM copy. */
int k10d_companion_ours_in_ram(uint32_t pc)
{
    static int init; static uint32_t run, size, load;
    if (!init) {
        const char *v = getenv("FRN_COMPANION_RAMCODE"); init = 1;
        if (v && sscanf(v, "%i,%i,%i", (int *)&run, (int *)&size, (int *)&load) != 3) {
            error_report("k10d: FRN_COMPANION_RAMCODE=%s: want run,size,load", v); exit(1);
        }
    }
    if (!size || !sub_xrom_ptr || pc < run || pc >= run + size || pc < SUB_RAM_BASE || run + size > SUB_RAM_BASE + SUB_RAM_SIZE)
        return 0;
    if (load < SUB_XROM_BASE || load - SUB_XROM_BASE + size > sub_xrom_size) return 0;
    const uint8_t *ram = memory_region_get_ram_ptr(&sub_ram);
    uint32_t n = run + size - pc; if (n > 6) n = 6;      /* the longest FR instruction (LDI:32) */
    return memcmp(ram + (pc - SUB_RAM_BASE), sub_xrom_ptr + (load - SUB_XROM_BASE) + (pc - run), n) == 0;
}

CPUFRNState *k10d_companion_env;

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

static uint8_t sub_io[SUB_IO_SIZE];          /* every register's latched byte */
static uint8_t sub_pin_in[16];               /* external pin levels, ports 0-F (the board drives them) */
static uint8_t brd_slot_mask(void);           /* the SD card-slot switch (port 1 bit 5), see brd_init */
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
};
#define SUB_NTMR ((int)(sizeof(sub_tmr) / sizeof(sub_tmr[0])))

/*
 * 16-bit free-running timer 0 and its output compare unit: TCDT 0xD8 (the count), TCCS 0xDA/0xDB
 * (low byte: STOP bit 4, MODE bit 3 = clear the count on a compare-0 match, CLR bit 2 = write 1 to
 * clear, CLK bits 1-0), OCCP1 0xE8, OCCP0 0xEA, OCS1/OCS0 0xEC/0xED (OCS0: IOP1 bit 7 / IOP0 bit 6
 * match flags, write 0 clears, 1 keeps; IOE1 bit 5 / IOE0 bit 4; CST1 bit 1 / CST0 bit 0 enable the
 * compares). A compare-1 match with IOE1 requests vector 62, the program's metering and shutter
 * scheduler: it runs OCCP0 = 0x7D00 as the period and re-arms OCCP1 relative to TCDT. The count
 * clock for CLK 0-3 is taken as phi/4, /8, /16, /32 (an assumption; the program uses CLK 3).
 */
static uint16_t sub_frt;
static uint32_t sub_frt_pre;                 /* phi cycles toward the next count */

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
 * (standard) and one at 0x84. Inputs: FRN_COMPANION_ADC=ch:value,... (10-bit), else 0x300 (channel 1:
 * 0x080).
 */
#define SUB_ADC_INSNS 200
typedef struct { uint32_t base; int busy; } SubAdc;
static SubAdc sub_adc[2] = { { 0x078 }, { 0x084 } };
static uint16_t sub_adc_in[16];

static inline __attribute__((always_inline)) void sub_adc_done(SubAdc *d)
{
    uint8_t cs2 = sub_io[d->base];
    int ch = cs2 >> 4, last = (cs2 & 0x01) ? (ch | 3) : ch;
    for (; ch <= last; ch++) {
        uint32_t r = d->base + 4 + 2 * (ch & 3);
        sub_io[r] = sub_adc_in[ch] >> 8;
        sub_io[r + 1] = sub_adc_in[ch] & 0xff;
    }
    sub_io[d->base + 1] = (sub_io[d->base + 1] & ~0x80) | 0x40;       /* not BUSY, INT */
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
    K10dCompanionUartPeer peer;
} SubUart;
static SubUart sub_uart[] = {
    { 0x060, 27, 30 }, { 0x068, 28, 31 }, { 0x070, 29, 32 }, { 0x0C0, 44, 45 },
};
#define SUB_NUART ((int)(sizeof(sub_uart) / sizeof(sub_uart[0])))

static void sub_irq_update(void);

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

/*
 * ---- the K10D board around the companion (external chips on its port pins) ----
 *
 * EEPROM: a 93C86 (1024 x 16, Microwire), protocol from the 93C86 datasheet: start bit, 2-bit
 * opcode, 10-bit address, MSB first on DI at CLK rising edges; READ shifts a dummy 0 then 16 bits
 * out on DO; EWEN/EWDS gate WRITE/ERASE/WRAL/ERAL, which complete at once (DO reads ready = 1).
 * Wiring: CS = port 2 bit 2, CLK/DI/DO = port 0 bits 2/1/0. Contents: FRN_COMPANION_EEPROM=<2 KiB
 * big-endian file>, else zero with words 0x3E0-0x3E2 = 0x0505 (mirror/shutter brake and reverse
 * timings the program loads at 0x000E9E8A).
 *
 * Switch-matrix / power ASIC on a 4-bit bus over port 0 while the EEPROM is deselected: bits 0-3
 * data, bit 4 high/low nibble, bit 5 rising = latch the register number (bits 0-4), bit 6 rising =
 * write a nibble (port 0 bits 0-3 driven), bit 6 low with bits 0-3 input = read. Register 1 reads
 * the button row selected by register 5 bits 6-4 (0x60 row 0, 0x50 row 1, 0x30 row 2; active low;
 * row 0: bit 0 right, 1 left, 2 down, 3 up, 4 OK, 7 MENU). Register 3: bit 7 low = power OK, bit 4
 * low = AC adapter, so the program powers the main CPU. A write to register 0x0E starts an AF
 * sensor integration. The AF module (SAFOX) is also a serial peripheral on channel 1, selected by
 * port 2 bit 3: its ready line is port 5 bit 7, pulled LOW once it has processed a command (a byte
 * received on channel 1, or an integration started by register 0x0E) and released high when the
 * program drops port 2 bit 3 to start the next one. The program checks this at power-up (0x000D003A
 * waits for the line with a timer); a module that never answers keeps it in standby.
 * Port 0 bit 0 is pulled up as an input (normal boot, no service jig).
 */
static uint16_t brd_eeprom[1024];
static int brd_ee_state, brd_ee_bits, brd_ee_out_bits, brd_ee_wen;
static uint32_t brd_ee_in;
static uint16_t brd_ee_out;
static uint8_t brd_ee_do = 1;
static uint8_t brd_asic[16], brd_asic_reg, brd_sw_row[3] = { 0xff, 0xff, 0xff };
static uint8_t brd_p0_prev, brd_p2_prev;
static int brd_af_busy;                   /* instructions until the AF module is ready */
static bool brd_af_ready;                 /* port 5 bit 7 low */

/* channel 1's other end, the AF module: each command byte makes it busy, then ready */
static uint8_t brd_af_xfer(void *opaque, uint8_t tx)
{
    brd_af_busy = 200;
    brd_af_ready = false;
    return 0xff;
}

/*
 * Button records from the UI / FRN_INPUT (k10d_cpucom_post_key_record): 9 bytes in the layout of the
 * program's own switch report ("A" message) -- byte 0 = port 1 pins (an all-zero record = power off),
 * 2 = ASIC register 0, 3/4/5 = switch-matrix rows 0/1/2 (row 2 bit 2 inverted). Applied one at a
 * time, FRN_KEY_GAP million main instructions apart (default 6), so the 31.25 ms scan sees each.
 */
static uint8_t brd_key_ring[16][9];
static unsigned brd_key_w, brd_key_r;
static uint64_t brd_key_next;

void k10d_companion_post_key_record(const uint8_t *rec)
{
    unsigned w = brd_key_w;
    if (w - brd_key_r >= 16) return;
    memcpy(brd_key_ring[w % 16], rec, 9);
    __atomic_store_n(&brd_key_w, w + 1, __ATOMIC_RELEASE);
}

/*
 * Mirror / shutter-charge motor and its cam (one revolution: mirror up, then mirror down and
 * shutter charge). Port 5 bits 3/4 drive the motor's H-bridge, active low: bit 3 low with bit 4
 * high runs it forward (the program's release drive, 0xF2 at 0x000ED6A2); any other combination
 * (brake, coast, the reverse brake pulses) stops it -- no inertia is modelled. The cam's contacts
 * are ASIC register 3: bit 5 is low while the cam is at 20-60 and 140-180 degrees (mirror), bit 7
 * high at 200-270 and 300-355 (charge); at rest (0) both read as at power-on. The contact windows
 * follow Cairn's model (7cecf41791), the arrangement with which the stock program completes a
 * release. Speed: one degree per FRN_COMPANION_CAM_PHI phi cycles (default 300, ~6.5 ms per turn).
 */
static uint32_t brd_cam_pos, brd_cam_acc;

static inline __attribute__((always_inline)) void brd_cam_tick(void)
{
    static long per = -1;
    if (per < 0) { const char *e = getenv("FRN_COMPANION_CAM_PHI"); per = e && atol(e) > 0 ? atol(e) : 300; }
    uint8_t drive = (sub_io[0x05] | ~sub_io[0x405]) & 0x18;            /* undriven pins float high */
    if (drive == 0x10)
        for (brd_cam_acc += sub_cpi; brd_cam_acc >= (uint32_t)per; brd_cam_acc -= per)
            if (++brd_cam_pos >= 360) brd_cam_pos = 0;
    uint32_t c = brd_cam_pos;
    bool mirror = (c >= 20 && c < 60) || (c >= 140 && c < 180);
    bool charge = (c >= 200 && c < 270) || (c >= 300 && c < 355);
    uint8_t r3 = (brd_asic[3] & ~0xa0) | (mirror ? 0 : 0x20) | (charge ? 0x80 : 0);
    if (r3 != brd_asic[3] && getenv("FRN_COMPANION_PWRLOG"))
        fprintf(stderr, "[companion] cam %u: asic reg 3 %02x -> %02x at %llu\n", c, brd_asic[3], r3,
                (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
    brd_asic[3] = r3;
}

static inline __attribute__((always_inline)) void brd_key_tick(void)
{
    if (brd_key_r == __atomic_load_n(&brd_key_w, __ATOMIC_ACQUIRE)) return;
    uint64_t now = k10d_companion_env ? k10d_companion_env->icount : 0;
    if (now < brd_key_next) return;
    static long gap = -1;
    if (gap < 0) { const char *g = getenv("FRN_KEY_GAP"); gap = (g ? atol(g) : 6) * 1000000L / 4; }
    const uint8_t *r = brd_key_ring[brd_key_r % 16];
    int off = !r[0] && !r[2] && !r[3];
    sub_pin_in[1] = off ? 0xff : (r[0] & 0xfb & brd_slot_mask());
    brd_asic[0] = r[2];
    brd_sw_row[0] = r[3];
    brd_sw_row[1] = r[4];
    brd_sw_row[2] = r[5] ^ 0x04;
    if (getenv("FRN_COMPANION_KEYLOG"))
        fprintf(stderr, "[companion] key record applied at %llu: p1 %02x rows %02x %02x %02x\n",
                (unsigned long long)now, sub_pin_in[1], brd_sw_row[0], brd_sw_row[1], brd_sw_row[2]);
    brd_key_r++;
    brd_key_next = now + gap;
}

void k10d_companion_button_row(int row, uint8_t active_low)
{
    if (row >= 0 && row < 3) brd_sw_row[row] = active_low;
}

/* FRN_COMPANION_EELOG=1: every EEPROM command (read with the word returned, write with the word stored) */
static int brd_ee_log(void) { static int on = -1; if (on < 0) on = getenv("FRN_COMPANION_EELOG") ? 1 : 0; return on; }

/* The beeper: ASIC register 7 bit 0 (the companion's 4-bit field 7, shadow 0x3c008 bits 0-1). Measured on
 * stock: a beep-enabled RAW toggle makes toggle_state_bit_and_call_handler write 1, and manage_flag_8_state
 * writes 0 when its countdown (0x3c028/0x3c029) ends; with Set-up > Beep > RAW unticked neither runs (the
 * companion gates on 0x3c3ed, copied from the setting). The tone is emitted when the bit falls, placed at the
 * rise, for the time it was on. */
static void brd_beeper(int on)
{
    static int64_t t0 = -1;
    if (on && t0 < 0) t0 = frn_clock_ns();
    else if (!on && t0 >= 0) {
        int ms = (int)((frn_clock_ns() - t0) / 1000000);
        k10d_sound_event_at(K10D_SND_BEEP, 0, ms > 0 ? ms : 1, t0);
        t0 = -1;
    }
}

static void brd_ee_cmd_done(void)
{
    uint32_t op = (brd_ee_in >> 10) & 3, addr = brd_ee_in & 0x3ff;
    brd_ee_state = 0;
    if (brd_ee_log())
        fprintf(stderr, "[companion] eeprom %s 0x%03x%s%s\n", op == 2 ? "READ" : op == 1 ? "WRITE" : op == 3 ? "ERASE" : "CTRL",
                addr, op == 2 ? " -> " : "", op == 2 ? (char[8]){0} : "");
    if (brd_ee_log() && op == 2) fprintf(stderr, "[companion] eeprom   = 0x%04x\n", brd_eeprom[addr]);
    if (op == 2) {                                             /* READ */
        brd_ee_out = brd_eeprom[addr]; brd_ee_out_bits = 16; brd_ee_do = 0; brd_ee_state = 3;
    } else if (op == 1) {                                      /* WRITE: 16 data bits follow */
        brd_ee_state = 2; brd_ee_bits = 0;
    } else if (op == 3) {                                      /* ERASE */
        if (brd_ee_wen) brd_eeprom[addr] = 0xffff;
        brd_ee_do = 1;
    } else {                                                   /* 00: by address bits 9-8 */
        switch (addr >> 8) {
        case 0: brd_ee_wen = 0; break;                         /* EWDS */
        case 3: brd_ee_wen = 1; break;                         /* EWEN */
        case 2: if (brd_ee_wen) memset(brd_eeprom, 0xff, sizeof(brd_eeprom)); break;   /* ERAL */
        case 1: brd_ee_state = 4; brd_ee_bits = 0; break;      /* WRAL: 16 data bits follow */
        }
        brd_ee_do = 1;
    }
}

static void brd_ee_clock(int di)
{
    switch (brd_ee_state) {
    case 0: if (di) { brd_ee_state = 1; brd_ee_in = 1; brd_ee_bits = 1; } break;   /* start bit */
    case 1:
        brd_ee_in = brd_ee_in << 1 | di;
        if (++brd_ee_bits == 13) brd_ee_cmd_done();
        break;
    case 2: case 4: {                                          /* WRITE / WRAL data */
        brd_ee_out = brd_ee_out << 1 | di;
        if (++brd_ee_bits == 16) {
            if (brd_ee_wen) {
                if (brd_ee_log()) fprintf(stderr, "[companion] eeprom   %s 0x%03x <- 0x%04x\n",
                                          brd_ee_state == 2 ? "store" : "store-all", brd_ee_in & 0x3ff, brd_ee_out);
                if (brd_ee_state == 2) brd_eeprom[brd_ee_in & 0x3ff] = brd_ee_out;
                else for (int i = 0; i < 1024; i++) brd_eeprom[i] = brd_ee_out;
            }
            brd_ee_state = 0; brd_ee_do = 1;
        }
        break;
    }
    case 3:                                                    /* READ: shift out MSB first */
        if (brd_ee_out_bits > 0) { brd_ee_do = brd_ee_out >> 15; brd_ee_out <<= 1; brd_ee_out_bits--; }
        else brd_ee_do = 0;
        break;
    }
}

/* a port latch or direction changed: drive the chips */
static void brd_port_written(uint32_t a)
{
    uint8_t p0 = sub_io[0x00], p2 = sub_io[0x02];
    int cs = p2 & 0x04;
    if (cs && !(brd_p2_prev & 0x04)) { brd_ee_state = 0; brd_ee_do = 1; }   /* CS rising: new command */
    if (cs) {
        if ((p0 & 0x04) && !(brd_p0_prev & 0x04)) brd_ee_clock((p0 >> 1) & 1);
    } else {
        if ((p0 & 0x20) && !(brd_p0_prev & 0x20)) brd_asic_reg = brd_p0_prev & 0x1f;
        if ((p0 & 0x40) && !(brd_p0_prev & 0x40) && (sub_io[0x400] & 0x0f)) {
            uint8_t r = brd_asic_reg & 0x0f, nib = brd_p0_prev & 0x0f;
            if ((brd_asic_reg | brd_p0_prev) & 0x10) brd_asic[r] = (brd_asic[r] & 0x0f) | nib << 4;
            else brd_asic[r] = (brd_asic[r] & 0xf0) | nib;
            if (r == 0x0e) { brd_af_busy = 40; brd_af_ready = false; }
            if (r == 0x07) brd_beeper(brd_asic[7] & 0x01);
            if (getenv("FRN_COMPANION_PWRLOG"))
                fprintf(stderr, "[companion] asic reg %x <- %02x at %llu\n", r, brd_asic[r],
                        (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
        }
    }
    if ((brd_p2_prev & 0x08) && !(p2 & 0x08)) { brd_af_busy = 0; brd_af_ready = false; }
    brd_p0_prev = p0;
    brd_p2_prev = p2;
    if (getenv("FRN_COMPANION_PWRLOG") && a != 0 && a != 0x400) {
        static uint8_t last[16]; uint32_t port = a & 0xf;
        uint8_t out = sub_io[port] & sub_io[0x400 + port];
        if (out != last[port] && port != 0)
            fprintf(stderr, "[companion] port %x out %02x (ddr %02x) at %llu\n", port, out, sub_io[0x400 + port],
                    (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
        last[port] = out;
    }
}

/* the level of each input pin of a port, as the board drives it */
static uint8_t brd_port_pins(uint32_t a)
{
    /* only ports 0-5, 7 and D have external inputs on this board; the others read back their own
     * output latch (nothing drives them) */
    if (!(a <= 5 || a == 7 || a == 0x0D)) return sub_io[a];
    uint8_t pins = sub_pin_in[a];
    if (a == 0) {
        uint8_t p0 = sub_io[0x00];
        pins |= 0x01;                                          /* P0.0 pull-up */
        if (sub_io[0x02] & 0x04) {
            pins = (pins & ~0x01) | (brd_ee_do & 1);
        } else if (!(p0 & 0x40) && !(sub_io[0x400] & 0x0f)) {
            uint8_t r = brd_asic_reg & 0x0f, v = brd_asic[r];
            if (r == 1) {
                uint8_t sel = brd_asic[5] & 0x70;
                v = sel == 0x60 ? brd_sw_row[0] : sel == 0x50 ? brd_sw_row[1] : sel == 0x30 ? brd_sw_row[2] : v;
            }
            uint8_t nib = ((brd_asic_reg | p0) & 0x10) ? v >> 4 : v & 0x0f;
            pins = (pins & 0xf0) | nib;
        }
    }
    if (a == 5) pins = brd_af_ready ? (pins & ~0x80) : (pins | 0x80);
    return pins;
}

/* The SD card-slot switch: companion port 1 bit 5, low while a card is in the slot (the switch record's
 * byte 0 bit 0x20 -> the program's "card present", which enables the top-LCD shot counter -- without it the
 * counter reads "----" as with no card -- and the reading of MODSET.TXT). Closed whenever FRN_SD gives a card
 * image; FRN_CARD_SLOT=0 opens it (a camera whose card is readable but whose slot switch says empty: the
 * pre-0b2aa67261 behaviour the no-card scenarios are pinned to). */
static uint8_t brd_slot_mask(void)
{
    static int m = -1;
    if (m < 0) {
        const char *s = getenv("FRN_CARD_SLOT"), *sd = getenv("FRN_SD");
        m = ((!s || atoi(s)) && sd && *sd) ? 0xdf : 0xff;
    }
    return m;
}

static void brd_init(void)
{
    /* input pins idle high (pull-ups); port 1 bit 2 low = power switch ON; port 5 bits 0-2 are the
     * main CPU's request/power/busy lines (low until it drives them) */
    memset(sub_pin_in, 0xff, sizeof(sub_pin_in));
    sub_pin_in[1] = 0xfb & brd_slot_mask();
    sub_pin_in[5] &= ~0x07;
    /* FRN_COMPANION_PINS=port:value,... overrides input pin levels (hex port 0-F, byte value) */
    for (const char *e = getenv("FRN_COMPANION_PINS"); e && *e; ) {
        char *x; long port = strtol(e, &x, 16);
        if (*x != ':') break;
        long val = strtol(x + 1, &x, 0);
        if (port >= 0 && port < 16) sub_pin_in[port] = val;
        e = (*x == ',') ? x + 1 : x;
    }
    memset(brd_asic, 0xff, sizeof(brd_asic));
    brd_asic[3] &= ~0x90;                                      /* power OK, AC adapter */
    brd_eeprom[0x3e0] = brd_eeprom[0x3e1] = brd_eeprom[0x3e2] = 0x0505;
    const char *e = getenv("FRN_COMPANION_EEPROM");
    FILE *f = e ? fopen(e, "rb") : NULL;
    if (f) {
        uint8_t b[2048];
        size_t n = fread(b, 1, sizeof(b), f);
        fclose(f);
        for (size_t i = 0; i + 1 < n; i += 2) brd_eeprom[i / 2] = b[i] << 8 | b[i + 1];
        fprintf(stderr, "[companion] EEPROM: %zu bytes from %s\n", n, e);
    }
    const char *bm = getenv("FRN_BOOT_MENU");                 /* hold MENU from power-on */
    if (bm && atoi(bm)) brd_sw_row[0] &= ~0x80;
}

/*
 * ---- the link to the main CPU ----
 *
 * Handshake lines (main GPIO byte 0x50000106): the main drives bits 5/6/7 (power / request / busy),
 * which reach the companion as port 5 bits 1/0/2; the request also drives external interrupt bank 1
 * channel 0 (vector 37). The companion drives port A bits 7/6 (power-ack / busy) back as main bits
 * 0/1, and port 3 bit 0 (SO0, high at power-on while MENU is held) as main bit 3. A busy rising edge
 * outside a transfer is the main's vector 31 (the companion has a message); a power-ack rising edge
 * is the main's vector 30 (capture/release sync).
 *
 * Serial link: the companion's channel 3 (0xC0, clock-synchronous) clocks it. Per byte (measured on
 * the lines): the companion raises busy, the main preloads its SPI data register (0x5c004043) and
 * raises request; the companion's request interrupt loads its SODR, which clocks the byte -- its
 * byte to the main, the main's preloaded byte into its SIDR; then busy drops, request drops. A transfer is "in progress" from the first byte until the
 * companion re-arms its request interrupt (ENIR1 bit 0 written 1).
 */
static uint8_t lk_main_lines, lk_main_tx, lk_main_rx, lk_pa_prev;
static bool lk_main_busy;                    /* the main SPI's BUSY: preloaded, not yet clocked */
static bool lk_in_txn, lk_irq31, lk_irq30;

static uint8_t lk_out(uint32_t a)               /* a port's driven output levels (DDR = 1 bits) */
{
    return sub_io[a] & sub_io[0x400 + a];
}

uint8_t k10d_companion_link_lines(uint8_t stored)
{
    uint8_t pa = lk_out(0x0A), v = stored & 0xf4;
    if (pa & 0x80) v |= 0x01;
    if (pa & 0x40) v |= 0x02;
    if (lk_out(0x03) & 0x01) v |= 0x08;
    static int last = -1;
    if (getenv("FRN_COMPANION_UARTLOG") && v != last)
        fprintf(stderr, "[companion] link main reads lines 0x%02x (pa out 0x%02x ddr 0x%02x)\n", v, pa, sub_io[0x40A]);
    last = v;
    return v;
}

void k10d_companion_link_main_write(uint8_t v)
{
    if (getenv("FRN_COMPANION_UARTLOG") && v != lk_main_lines)
        fprintf(stderr, "[companion] link main writes lines 0x%02x\n", v);
    lk_main_lines = v;
    k10d_companion_set_pin(5, 0, (v >> 6) & 1);              /* request */
    k10d_companion_set_pin(5, 1, (v >> 5) & 1);              /* power */
    k10d_companion_set_pin(5, 2, (v >> 7) & 1);              /* busy */
    k10d_companion_extint(1, 0, (v >> 6) & 1);
}

void k10d_companion_link_txn_start(void) { }

/* the main's data write only preloads its shift register; the companion clocks the byte */
/* main_ic/pc/rp: the main CPU's state at the data write, so a message can be traced back to the main's
 * code (the effect trace indexes calls by the main's icount) */
void k10d_companion_link_tx(uint8_t byte, uint32_t pc, uint32_t rp, uint64_t main_ic)
{
    lk_main_tx = byte;
    lk_main_busy = true;
    if (getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link main preloads 0x%02x main ic %llu pc 0x%08x rp 0x%08x\n", byte,
                (unsigned long long)main_ic, pc, rp);
}

void k10d_companion_link_clock(void)
{
    if (getenv("FRN_COMPANION_UARTLOG")) fprintf(stderr, "[companion] link main starts a transfer\n");
}

/* channel 3's other end: the companion clocks a byte out of its SODR and the main's preloaded byte in */
static uint8_t lk_xfer(void *opaque, uint8_t comp_tx)
{
    lk_main_rx = comp_tx;
    lk_in_txn = true;
    if (getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link main->comp 0x%02x comp->main 0x%02x at %llu\n", lk_main_tx, comp_tx,
                (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
    return lk_main_tx;
}

uint8_t k10d_companion_link_rx(void) { return lk_main_rx; }

/* the main SPI status BUSY bit (0x0400): the main's driver (gpio_dsp_ack_check) waits on it after
 * raising request, then reads the byte -- so it is set from the main's data write until the
 * companion's clock has shifted the byte */
int k10d_companion_link_busy(void) { return lk_main_busy; }

/* The main CPU's start: the program drives port D bit 0 high (DDRD/PDRD bit 0, 0x000E7B0C) in the
 * routine that powers the main processor up; the main CPU starts on that first rise. The pin later
 * drops while the main keeps running (the language screen stays up on the camera), so it is not
 * simply the main's supply -- what the later levels mean is not known, and they are ignored. */
int k10d_companion_main_power(void)
{
    static bool started;
    if (!started && (sub_io[0x0D] & sub_io[0x40D] & 0x01)) started = true;
    return started;
}

int k10d_companion_link_irq31(void) { int r = lk_irq31; lk_irq31 = false; return r; }
int k10d_companion_link_irq30(void) { int r = lk_irq30; lk_irq30 = false; return r; }

/* port A or its direction changed: edges on the lines to the main */
static void lk_port_a_changed(void)
{
    uint8_t pa = lk_out(0x0A), rise = pa & ~lk_pa_prev;
    if ((rise & 0x40) && getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link busy rises (main req %d, in txn %d) -> vec31 %s\n",
                !!(lk_main_lines & 0x40), lk_in_txn, (!(lk_main_lines & 0x40) && !lk_in_txn) ? "yes" : "no");
    /* no attention edges while a transfer runs (the main firmware relies on it -- on the board this is
     * its own interrupt masking during a transfer, not modelled here); FRN_COMPANION_TXNMASK=0 lifts it */
    static int mask = -1;
    if (mask < 0) { const char *m = getenv("FRN_COMPANION_TXNMASK"); mask = !(m && m[0] == '0'); }
    if ((rise & 0x40) && !(lk_main_lines & 0x40) && !(mask && lk_in_txn)) lk_irq31 = true;
    if (rise & 0x80) lk_irq30 = true;
    if (((pa ^ lk_pa_prev) & 0x80) && getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link ack line %s at %llu\n", (pa & 0x80) ? "rises" : "falls",
                (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
    lk_pa_prev = pa;
}

static int sub_iolog_left(void)
{
    static int left = -1;
    if (left < 0) { const char *e = getenv("FRN_COMPANION_IOLOG"); left = e ? (atoi(e) > 1 ? atoi(e) : 400) : 0; }
    static long long from = -1;    /* FRN_COMPANION_IOLOG_FROM=n: start at companion instruction n */
    if (from < 0) { const char *f = getenv("FRN_COMPANION_IOLOG_FROM"); from = f ? atoll(f) : 0; }
    if (from && k10d_companion_env && (long long)k10d_companion_env->icount < from) return 0;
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
    for (int i = 0; i < 6; i++) {                       /* PPG: IRQF && IREN */
        uint8_t lo = sub_io[sub_ppg[i].base + 7];
        if (sub_ppg[i].vec && (lo & 0x10) && (lo & 0x20)) SUB_REQ(sub_ppg[i].vec);
    }
    /* external interrupts: EIRR & ENIR; bank 0 (0x40) -> vectors 16..23; bank 1 (0xD0) -> one
     * vector, 37 (its handler reads EIRR1 0xD0) */
    uint8_t p0 = sub_io[0x40] & sub_io[0x41];
    for (int ch = 0; ch < 8; ch++) if (p0 & (1u << ch)) SUB_REQ(16 + ch);
    if (sub_io[0xD0] & sub_io[0xD1]) SUB_REQ(37);
    if ((sub_io[0xED] & 0xA0) == 0xA0) SUB_REQ(62);       /* OCU compare 1: IOP1 && IOE1 */
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        uint8_t ssr = sub_io[u->base];
        if (u->rdrf && (ssr & 0x02)) SUB_REQ(u->vec_rx);
        if (u->tdre && (ssr & 0x01)) SUB_REQ(u->vec_tx);
    }
    if ((sub_io[0x48C] & 0xC0) == 0xC0) SUB_REQ(49);        /* watch timer: WIF && WIE */
    if ((sub_io[0x79] & 0x60) == 0x60) SUB_REQ(38);         /* A/D: INT && INTE */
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
            fprintf(stderr, "[companion] uart%d tx 0x%02x rx 0x%02x at %llu\n", i, u->tx, in, (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
        if ((sub_io[u->base + 3] >> 6) == 2) { u->rx = in; u->rdrf = true; }   /* clock-synchronous */
        dirty = true;
    }
    static const uint8_t cks_sh[4] = { 0, 2, 4, 6 };
    for (int i = 0; i < 6; i++) {
        SubPpg *g = &sub_ppg[i];
        if (!g->running) continue;
        uint8_t hi = sub_io[g->base + 6];
        uint32_t div = 1u << cks_sh[(hi >> 2) & 3];
        for (g->pre += sub_cpi; g->pre >= div; g->pre -= div) {
            uint8_t irs = (sub_io[g->base + 7] >> 2) & 3;
            if (g->ptmr == g->pdut && (irs & 2)) { sub_io[g->base + 7] |= 0x10; dirty = true; }
            if (g->ptmr-- != 0) continue;
            if (irs & 1) { sub_io[g->base + 7] |= 0x10; dirty = true; }     /* borrow */
            if (irs & 1 && getenv("FRN_COMPANION_PPGLOG"))
                fprintf(stderr, "[companion] ppg%d borrow at %llu (pcsr 0x%04x cks %d)\n", i,
                        (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0), g->pcsr, (hi >> 2) & 3);
            if (hi & 0x20) { g->running = false; break; }                   /* one-shot */
            g->ptmr = g->pcsr;
        }
    }
    if (!(sub_io[0xDB] & 0x10)) {                          /* free-running timer 0 + compares */
        uint32_t div = 4u << (sub_io[0xDB] & 3);
        for (sub_frt_pre += sub_cpi; sub_frt_pre >= div; sub_frt_pre -= div) {
            sub_frt++;
            uint8_t ocs = sub_io[0xED];
            if ((ocs & 0x02) && sub_frt == (sub_io[0xE8] << 8 | sub_io[0xE9])) { sub_io[0xED] |= 0x80; dirty = true; }
            if ((ocs & 0x01) && sub_frt == (sub_io[0xEA] << 8 | sub_io[0xEB])) {
                sub_io[0xED] |= 0x40;
                if (sub_io[0xDB] & 0x08) sub_frt = 0;
            }
        }
    }
    for (sub_wt_acc += (uint64_t)sub_cpi * 32768; sub_wt_acc >= SUB_PHI_HZ; sub_wt_acc -= SUB_PHI_HZ) {
        static const uint8_t ws_sh[4] = { 10, 13, 14, 15 };
        sub_wt_count = (sub_wt_count + 1) & 0x7fff;
        uint32_t m = (1u << ws_sh[(sub_io[0x48C] >> 1) & 3]) - 1;
        if ((sub_wt_count & m) == 0 && !(sub_io[0x48C] & 0x80)) { sub_io[0x48C] |= 0x80; dirty = true; }
    }
    for (int i = 0; i < 2; i++)
        if (sub_adc[i].busy && !--sub_adc[i].busy) { sub_adc_done(&sub_adc[i]); dirty = true; }
    brd_key_tick();
    brd_cam_tick();
    if (brd_af_busy && !--brd_af_busy) brd_af_ready = true;
    if (dirty) sub_irq_update();
}

/* FRN_JIT=1: k10d_companion_tick with the same effects, fewer host instructions.  The reload-timer and PPG
 * prescaler loops run n = (pre + cpi) / div steps per tick (n = 2 at cks/csl 0 with the default cpi), each step
 * a decrement with checks.  A step can only act when the count is 0 (underflow / borrow) or, for a PPG with
 * IRS bit 1, when the count equals the duty value; if neither can happen within the n steps, the n steps are
 * exactly count -= n and pre -= n * div, which is what this does.  Otherwise the original per-step loop runs.
 * Every other part is the original code; nothing is deferred, so every register read sees the same state. */
void k10d_companion_tick_lean(void)
{
    bool dirty = false;
    uint64_t was = sub_tb;
    sub_tb += sub_cpi;
    static const uint8_t tb_sh[8] = { 11, 12, 13, 22, 23, 24, 25, 26 };
    int sh = tb_sh[(sub_io[0x482] >> 3) & 7];
    if ((was >> sh) != (sub_tb >> sh) && !(sub_io[0x482] & 0x80)) { sub_io[0x482] |= 0x80; dirty = true; }
    static const uint8_t csl_sh[4] = { 1, 3, 5, 5 };
    for (int i = 0; i < SUB_NTMR; i++) {
        SubTimer *t = &sub_tmr[i];
        if (!t->running) continue;
        uint16_t csr = sub_tmcsr(t);
        uint32_t sh_ = csl_sh[(csr >> 10) & 3], div = 1u << sh_;
        uint32_t acc = t->pre + sub_cpi, n = acc >> sh_;               /* div is a power of two */
        if (n <= t->tmr) { t->tmr -= n; t->pre = acc & (div - 1); continue; }   /* no underflow in n steps */
        for (t->pre += sub_cpi; t->pre >= div; t->pre -= div) {
            if (t->tmr-- != 0) continue;
            sub_io[t->base + 7] |= 0x04;
            dirty = true;
            if (csr & 0x10) t->tmr = t->tmrlr;
            else { t->running = false; sub_io[t->base + 7] &= ~0x02; break; }
        }
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (!u->busy || --u->busy) continue;
        u->tdre = true;
        uint8_t in = u->peer.xfer ? u->peer.xfer(u->peer.opaque, u->tx) : 0xff;
        if (getenv("FRN_COMPANION_UARTLOG"))
            fprintf(stderr, "[companion] uart%d tx 0x%02x rx 0x%02x at %llu\n", i, u->tx, in, (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
        if ((sub_io[u->base + 3] >> 6) == 2) { u->rx = in; u->rdrf = true; }
        dirty = true;
    }
    static const uint8_t cks_sh[4] = { 0, 2, 4, 6 };
    for (int i = 0; i < 6; i++) {
        SubPpg *g = &sub_ppg[i];
        if (!g->running) continue;
        uint8_t hi = sub_io[g->base + 6];
        uint32_t sh_ = cks_sh[(hi >> 2) & 3], div = 1u << sh_;
        uint32_t acc = g->pre + sub_cpi, n = acc >> sh_;
        /* the n steps test the counts ptmr, ptmr-1, .., ptmr-n+1: no borrow if all are >= 1, no duty match
         * if pdut is not among them (only tested when IRS bit 1 is set) */
        if (n <= g->ptmr && !(((sub_io[g->base + 7] >> 2) & 2) && g->pdut <= g->ptmr && g->pdut + n > g->ptmr)) {
            g->ptmr -= n; g->pre = acc & (div - 1); continue;
        }
        for (g->pre += sub_cpi; g->pre >= div; g->pre -= div) {
            uint8_t irs = (sub_io[g->base + 7] >> 2) & 3;
            if (g->ptmr == g->pdut && (irs & 2)) { sub_io[g->base + 7] |= 0x10; dirty = true; }
            if (g->ptmr-- != 0) continue;
            if (irs & 1) { sub_io[g->base + 7] |= 0x10; dirty = true; }
            if (irs & 1 && getenv("FRN_COMPANION_PPGLOG"))
                fprintf(stderr, "[companion] ppg%d borrow at %llu (pcsr 0x%04x cks %d)\n", i,
                        (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0), g->pcsr, (hi >> 2) & 3);
            if (hi & 0x20) { g->running = false; break; }
            g->ptmr = g->pcsr;
        }
    }
    if (!(sub_io[0xDB] & 0x10)) {
        uint32_t div = 4u << (sub_io[0xDB] & 3);
        for (sub_frt_pre += sub_cpi; sub_frt_pre >= div; sub_frt_pre -= div) {
            sub_frt++;
            uint8_t ocs = sub_io[0xED];
            if ((ocs & 0x02) && sub_frt == (sub_io[0xE8] << 8 | sub_io[0xE9])) { sub_io[0xED] |= 0x80; dirty = true; }
            if ((ocs & 0x01) && sub_frt == (sub_io[0xEA] << 8 | sub_io[0xEB])) {
                sub_io[0xED] |= 0x40;
                if (sub_io[0xDB] & 0x08) sub_frt = 0;
            }
        }
    }
    for (sub_wt_acc += (uint64_t)sub_cpi * 32768; sub_wt_acc >= SUB_PHI_HZ; sub_wt_acc -= SUB_PHI_HZ) {
        static const uint8_t ws_sh[4] = { 10, 13, 14, 15 };
        sub_wt_count = (sub_wt_count + 1) & 0x7fff;
        uint32_t m = (1u << ws_sh[(sub_io[0x48C] >> 1) & 3]) - 1;
        if ((sub_wt_count & m) == 0 && !(sub_io[0x48C] & 0x80)) { sub_io[0x48C] |= 0x80; dirty = true; }
    }
    for (int i = 0; i < 2; i++)
        if (sub_adc[i].busy && !--sub_adc[i].busy) { sub_adc_done(&sub_adc[i]); dirty = true; }
    brd_key_tick();
    brd_cam_tick();
    if (brd_af_busy && !--brd_af_busy) brd_af_ready = true;
    if (dirty) sub_irq_update();
}

/* The e-dials: the program reads the FR60 up/down counters' count registers, channel 0 at 0xB3 (front
 * e-dial -> its switch report byte 7) and channel 1 at 0xB2 (rear e-dial -> byte 8), every switch scan
 * (update_two_counter_deltas, 0x3c043/0x3c044): the change since the last scan divided by 2 is the number of
 * detents turned (an odd count takes its resync path), so a detent is 2 counts here. The counters' quadrature
 * inputs are not modelled; k10d_companion_dial() turns a dial by whole detents, + = clockwise (right).
 * Raw count per clockwise detent: channel 1 (rear) counts DOWN, -2; the program negates it (byte 8 =
 * -raw), so byte 8 > 0 on clockwise, as measured on Body #2 (rear CW steps the aperture toward f/16).
 * Channel 0 (front) counts UP, +2, and byte 7 = +raw: inferred from that negation, not yet measured. */
static uint8_t sub_udc[2];
void k10d_companion_dial(int dial, int detents)
{
    static const int8_t cw_counts[2] = { +2, -2 };
    if (dial == 0 || dial == 1)
        __atomic_add_fetch(&sub_udc[dial], (uint8_t)(cw_counts[dial] * detents), __ATOMIC_RELAXED);
}

static uint8_t sub_rd8(uint32_t a)
{
    if (a == 0xB3) return __atomic_load_n(&sub_udc[0], __ATOMIC_RELAXED);
    if (a == 0xB2) return __atomic_load_n(&sub_udc[1], __ATOMIC_RELAXED);
    if (a == 0xB5 || a == 0xB9) return sub_io[a] | 0x08;   /* CCRL: the counter-clear bit reads 1 */
    if (a < 0x10) {                                        /* PDR0-F; DDR at 0x400+ (1 = output) */
        uint8_t ddr = sub_io[0x400 + a];
        return (sub_io[a] & ddr) | (brd_port_pins(a) & ~ddr);
    }
    for (int i = 0; i < SUB_NTMR; i++) {                   /* TMR: the running count; TRG reads 0 */
        SubTimer *t = &sub_tmr[i];
        if (a == t->base + 2) return t->tmr >> 8;
        if (a == t->base + 3) return t->tmr & 0xff;
        if (a == t->base + 7) return sub_io[a] & ~0x01;
    }
    for (int i = 0; i < 6; i++) {                          /* PTMR: the running count */
        SubPpg *g = &sub_ppg[i];
        if (a == g->base) return g->ptmr >> 8;
        if (a == g->base + 1) return g->ptmr & 0xff;
        if (a == g->base + 6) return sub_io[a] & ~0x40;    /* STGR reads 0 */
    }
    if (a == 0xD8) return sub_frt >> 8;                    /* TCDT: the running count */
    if (a == 0xD9) return sub_frt & 0xff;
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) return (sub_io[a] & 0x07) | (u->rdrf ? 0x10 : 0) | (u->tdre ? 0x08 : 0);
        if (a == u->base + 1) { u->rdrf = false; sub_irq_update(); return u->rx; }
    }
    return sub_io[a];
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
                (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0), k10d_companion_env ? k10d_companion_env->pc : 0);
}
/* The segment-LCD driver (top LCD + viewfinder display): on the companion's serial channel 0 (clock-synchronous,
 * SOT0/SCK0 on flex T910), selected by port 1 bit 6 (high). Measured on stock 1.31: with the select high the
 * program sends address/data pairs, address 0x70-0x7F then one data byte -- 16 bytes (128 segments) of display
 * memory, sent only when the shown content changes (all zero at power-on, drawn after the setup screens, a few
 * bits after a shot, all zero in playback). The program also clocks 19-byte reads (0xFF out) with the select
 * high; they read back 0xFF here, as with nothing connected. Known so far: byte 0x78 bits 4 and 7 = RAW (the
 * RAW button and the file-format setting toggle both); 0x72 bit 7, 0x76 bit 4, 0x7E bit 5, 0x7F bit 2 are
 * viewfinder segments lit only while the meter is on (they go dark ~10 s after the last input, with the
 * viewfinder illumination -- the PPG at 0x13A-0x13F, routed to its pin by 0x42D bit 1 / 0x092 bit 0 -- and
 * come back on any button). All bytes are zero while the rear screen shows a menu or playback.
 * k10d_lcd_ram() exposes the memory to the GUI; FRN_LCDLOG=1 logs every change with the main CPU's
 * instruction count. */
static uint8_t lcd_ram[16];
static int lcd_sel, lcd_addr = -1;
uint8_t k10d_lcd_ram(int i) { return (i >= 0 && i < 16) ? lcd_ram[i] : 0; }
/* ASIC reg 9 = the 11-point SAFOX VIII AF-LED matrix selector (companion 0x3c00a -> nibble bus);
 * the display lights the point whose 0xFC5E0 value matches (bit 1 / 0x02 is a separate status bit). */
uint8_t k10d_af_leds(void) { return brd_asic[9]; }
static void lcd_select(uint8_t p9)
{
    /* The UART0 Top-LCD/VF chip-select is Port 9 bit 5, ACTIVE-LOW (adc_flash_sr_ops_7.c:918-1035:
     * IO8(0x9) &= ~0x20 before each addr/data, |= 0x20 after). Gating on P9.5 (not the coincidentally-
     * idle-high Port 1 bit 6) keeps lens/EEPROM/flash UART0 transfers from polluting lcd_ram. */
    int sel = (p9 & 0x20u) == 0;
    if (sel && !lcd_sel) lcd_addr = -1;                    /* P9.5 falling edge: a new transaction, address first */
    lcd_sel = sel;
}
static uint8_t lcd_xfer(void *opaque, uint8_t tx)
{
    static int log = -1;
    if (log < 0) log = getenv("FRN_LCDLOG") ? 1 : 0;
    if (!lcd_sel) return 0xff;
    if (lcd_addr < 0) {
        if (tx >= 0x70 && tx <= 0x7f) lcd_addr = tx & 0x0f;
    } else {
        if (log && lcd_ram[lcd_addr] != tx)
            fprintf(stderr, "[lcd] %x: %02x -> %02x main %ld\n", 0x70 + lcd_addr, lcd_ram[lcd_addr], tx, k10d_main_ic());
        lcd_ram[lcd_addr] = tx; lcd_addr = -1;
    }
    return 0xff;
}

/* The shutter's sounds, from the companion's drive lines (measured on stock 1.31, capture scenario, main
 * instruction counts): the release is a port 2 bit 2 pulse train (232.95M, 13 pulses), then port 5 bit 1 rises
 * (233.19M) with a ~5 ms burst of bit 3/4 magnet pulses under it -- mirror up, both curtains. The charge motor
 * then steps port 8 bits 3-5 through its phases (233.23M, then 236.9M-251.4M, ~0.45 s). A later port 5 bit 1
 * burst with no port 2 train before it (285.3M) is not a release and makes no sound here. So: the release click
 * on the port 5 bit 1 rise that follows a port 2 train; the closing click (second curtain, mirror down) and the
 * motor at the start of the next motor run (the port 8 change ~1.5k instructions after the release is part of
 * the release, not the motor: changes within ~30 ms of it are ignored); any other motor run (a gap of more than ~0.3 s between phase changes
 * starts a new one) just whirs. */
static inline void sub_shutter_sound(uint32_t a, uint8_t v)
{
    static uint8_t p2 = 0xff, p5 = 0xff, p8 = 0xff;
    static long last_p2_pulse = -1000000000L, last_p8_main = -1000000000L, release_main;
    static int armed;                          /* a release happened: the next motor run closes the shutter */
    long now = k10d_main_ic();
    if (a == 2) {
        if (p2 != 0xff && ((p2 ^ v) & 0x04)) last_p2_pulse = now;
        p2 = v;
    } else if (a == 5) {
        if (p5 != 0xff && !(p5 & 0x02) && (v & 0x02) && now - last_p2_pulse < 2000000L) {
            k10d_sound_event(K10D_SND_RELEASE, 0, 0); armed = 1; release_main = now;
        }
        p5 = v;
    } else if (a == 8) {
        if (p8 != 0xff && ((p8 ^ v) & 0x38) && !(armed && now - release_main < 1000000L)) {
            if (armed) {
                k10d_sound_event(K10D_SND_CLOSE, 0, 0); k10d_sound_event(K10D_SND_MOTOR, 0, 450); armed = 0;
            } else if (now - last_p8_main > 10000000L) {
                k10d_sound_event(K10D_SND_MOTOR, 0, 450);
            }
            last_p8_main = now;
        }
        p8 = v;
    }
}
static inline void sub_ioh_note(uint32_t a, uint8_t v)
{
    static int on = -1;
    if (on < 0) { on = getenv("FRN_COMPANION_IOHIST") ? 1 : 0; if (on) { sub_ioh = calloc(SUB_IOH_N, sizeof *sub_ioh); atexit(sub_ioh_dump); } }
    if (!on || a >= SUB_IOH_N) return;
    sub_ioh[a].n++; sub_ioh[a].last = v; sub_ioh[a].seen[v >> 3] |= 1u << (v & 7);
    sub_ioh[a].pc = k10d_companion_env ? k10d_companion_env->pc : 0;
}

/* The companion's clocked serial link to the camera's peripheral controller: data 0xc1, chip select 0xd1 bit 0
 * (low while selected; toggle_bit_and_call_two_routines), command byte first. FRN_PERIPH_LOG=1 logs each
 * transaction. Not the beeper: a RAW toggle sends 0x83 whether or not Set-up > Beep > RAW is ticked, and the
 * whole run's I/O (both CPUs) is identical either way -- the beep is decided before any hardware is told. */
static void sub_periph_link(uint32_t a, uint8_t v)
{
    static bool selected;
    static uint8_t tx[64]; static int ntx;
    static int log = -1;
    if (log < 0) log = getenv("FRN_PERIPH_LOG") ? 1 : 0;
    if (a == 0xd1) {
        bool s = !(v & 1);
        if (s && !selected) ntx = 0;
        if (!s && selected && log && ntx) {          /* end of a transaction: the bytes sent, command first */
            fprintf(stderr, "[periph] main %ld sub %llu tx", k10d_main_ic(),
                    (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
            for (int i = 0; i < ntx; i++) fprintf(stderr, " %02x", tx[i]);
            fprintf(stderr, "\n");
        }
        selected = s;
    } else if (a == 0xc1 && selected) {
        if (ntx < (int)sizeof tx) tx[ntx++] = v;
    }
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
    if (a == 0xd1 || a == 0xc1) sub_periph_link(a, v);
    if (a == 9) lcd_select(v);   /* UART0 Top-LCD/VF chip-select = Port 9 bit 5 (active-low) */
    if (a == 2 || a == 5 || a == 8) sub_shutter_sound(a, v);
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
                fprintf(stderr, "[companion] ppg%d PCNH 0x%02x PCNL 0x%02x pcsr 0x%04x at %llu\n", i, v, sub_io[g->base + 7],
                        g->pcsr, (unsigned long long)(k10d_companion_env ? k10d_companion_env->icount : 0));
            sub_io[a] = v & ~0x40;
            if (!(v & 0x80)) g->running = false;
            else if ((v & 0x40) && (!g->running || (v & 0x10))) {
                g->ptmr = g->pcsr; g->pre = 0; g->running = true;
                if (((sub_io[g->base + 7] >> 2) & 3) == 0) sub_io[g->base + 7] |= 0x10;   /* IRS 00 */
            }
            sub_irq_update();
            return;
        }
        if (o == 7) {                                       /* PCNL: IRQF write 0 clears, 1 keeps */
            sub_io[a] = (v & ~0x10) | ((v & 0x10) ? (sub_io[a] & 0x10) : 0);
            sub_irq_update();
            return;
        }
        break;
    }
    for (int i = 0; i < SUB_NUART; i++) {
        SubUart *u = &sub_uart[i];
        if (a == u->base) { sub_io[a] = v & 0x07; sub_irq_update(); return; }   /* BDS RIE TIE */
        if (a == u->base + 1) {
            u->tx = v; u->tdre = false;
            u->busy = SUB_UART_INSNS;
            /* the link channel: the byte is in the main's receive register as the clock runs -- valid
             * before the companion drops busy (measured: the main reads it on that edge) */
            if (i == 3) { lk_main_rx = v; lk_main_busy = false; }
            sub_irq_update();
            return;
        }
    }
    for (int i = 0; i < 2; i++) {                          /* ADCS1: STAR starts, BUSY 0 stops, INT 0 clears */
        SubAdc *d = &sub_adc[i];
        if (a != d->base + 1) continue;
        uint8_t old = sub_io[a];
        sub_io[a] = (v & 0x3c) | ((v & 0x40) ? (old & 0x40) : 0) | ((v & 0x80) ? (old & 0x80) : 0);
        if (!(v & 0x80)) d->busy = 0;
        if ((v & 0x02) && !d->busy) { d->busy = SUB_ADC_INSNS; sub_io[a] = (sub_io[a] | 0x80) & ~0x40; }
        sub_irq_update();
        return;
    }
    if (a == 0xD8) { sub_frt = (sub_frt & 0x00ff) | v << 8; return; }   /* TCDT: load the count */
    if (a == 0xD9) { sub_frt = (sub_frt & 0xff00) | v; return; }
    if (a == 0xDB) { if (v & 0x04) sub_frt = 0; sub_io[a] = v & ~0x04; return; }   /* TCCS: CLR */
    if (a == 0xED) { sub_io[a] = (v & 0x3f) | (sub_io[a] & v & 0xc0); sub_irq_update(); return; }
    if (a == 0x48C) {                                      /* WPCR: WIF write 0 clears; WCL 0 clears count */
        sub_io[a] = (v & ~0x80) | ((v & 0x80) ? (sub_io[a] & 0x80) : 0);
        if (!(v & 0x01)) sub_wt_count = 0;
        sub_irq_update();
        return;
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
    if (a < 0x10 || (a >= 0x400 && a < 0x410)) brd_port_written(a);             /* PDR, DDR */
    if (a == 0x0A || a == 0x40A) lk_port_a_changed();
    if (a == 0xD1 && (v & 0x01) && lk_in_txn) {
        /* the transfer is over; a busy edge it masked (the companion already has its reply) is
         * announced now, while busy is still up and the main is not requesting */
        lk_in_txn = false;
        if ((lk_out(0x0A) & 0x40) && !(lk_main_lines & 0x40)) lk_irq31 = true;
    }
    if ((a >= 0x440 && a < 0x470) || a == 0x41 || a == 0xD1) sub_irq_update();  /* ICR, ENIR */
}

static uint64_t sub_io_read(void *o, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | sub_rd8(off + i);
    if (sub_iolog_left())
        fprintf(stderr, "[companion] rd io 0x%03x sz%u = 0x%0*llx pc 0x%05x rp 0x%05x\n", (unsigned)off, size,
                size * 2, (unsigned long long)v, k10d_companion_env ? k10d_companion_env->pc : 0,
                k10d_companion_env ? k10d_companion_env->rp : 0);
    return v;
}

static void sub_io_write(void *o, hwaddr off, uint64_t v, unsigned size)
{
    if (sub_iolog_left())
        fprintf(stderr, "[companion] wr io 0x%03x sz%u = 0x%0*llx pc 0x%05x rp 0x%05x\n", (unsigned)off, size,
                size * 2, (unsigned long long)v, k10d_companion_env ? k10d_companion_env->pc : 0,
                k10d_companion_env ? k10d_companion_env->rp : 0);
    for (unsigned i = 0; i < size; i++) sub_wr8(off + i, v >> (8 * (size - 1 - i)));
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
                k10d_companion_env ? k10d_companion_env->pc : 0);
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

int k10d_companion_enabled(void)
{
    static int on = -1;
    if (on < 0) on = !(getenv("FRN_COMPANION") && getenv("FRN_COMPANION")[0] == '0');   /* default on */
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
    brd_init();
    for (int i = 0; i < 16; i++) sub_adc_in[i] = 0x300;
    sub_adc_in[1] = 0x080;   /* the power-up check (0x000D0138) rejects a channel-1 reading above 0xF0 */
    for (const char *e = getenv("FRN_COMPANION_ADC"); e && *e; ) {
        char *x; long ch = strtol(e, &x, 0);
        if (*x != ':') break;
        long val = strtol(x + 1, &x, 0);
        if (ch >= 0 && ch < 16) sub_adc_in[ch] = val & 0x3ff;
        e = (*x == ',') ? x + 1 : x;
    }
    sub_uart[3].peer = (K10dCompanionUartPeer){ .xfer = lk_xfer };
    sub_uart[1].peer = (K10dCompanionUartPeer){ .xfer = brd_af_xfer };
    sub_uart[0].peer = (K10dCompanionUartPeer){ .xfer = lcd_xfer };
    memory_region_init_io(&sub_flctl, NULL, &sub_flctl_ops, NULL, "k10d.companion.flctl",
                          SUB_FLCTL_SIZE);
    memory_region_add_subregion(&sub_root, SUB_FLCTL_BASE, &sub_flctl);
    memory_region_init_ram(&sub_ram, NULL, "k10d.companion.ram", SUB_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_RAM_BASE, &sub_ram);
    memory_region_init_rom_device(&sub_flash, NULL, &sub_flash_ops, NULL, "k10d.companion.flash",
                                  SUB_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_FLASH_BASE, &sub_flash);
    memcpy(memory_region_get_ram_ptr(&sub_flash), image + SUB_IMG_OFFSET, SUB_FLASH_SIZE);
    k10d_comp_ram_host = memory_region_get_ram_ptr(&sub_ram);
    k10d_comp_flash_host = memory_region_get_ram_ptr(&sub_flash);
    k10d_comp_flash_mr = &sub_flash;
    uint32_t code_end = SUB_FLASH_BASE + SUB_FLASH_SIZE;
    const char *xrom = getenv("FRN_COMPANION_XROM");
    if (xrom && *xrom) {
        static MemoryRegion sub_xrom;
        gchar *buf = NULL; gsize n = 0; GError *err = NULL;
        if (!g_file_get_contents(xrom, &buf, &n, &err) || n == 0 || n > SUB_XROM_MAX) {
            error_report("k10d: FRN_COMPANION_XROM=%s: %s", xrom,
                         err ? err->message : (n ? "larger than 1 MiB" : "empty"));
            exit(1);
        }
        uint32_t sz = ((uint32_t)n + 0xfffu) & ~0xfffu;
        memory_region_init_rom(&sub_xrom, NULL, "k10d.companion.xrom", sz, &error_fatal);
        memset(memory_region_get_ram_ptr(&sub_xrom), 0xff, sz);
        memcpy(memory_region_get_ram_ptr(&sub_xrom), buf, n);
        memory_region_add_subregion(&sub_root, SUB_XROM_BASE, &sub_xrom);
        g_free(buf);
        code_end = SUB_XROM_BASE + sz;     /* contiguous with the flash: one handler range */
        k10d_companion_xrom_base = SUB_XROM_BASE;
        sub_xrom_ptr = memory_region_get_ram_ptr(&sub_xrom); sub_xrom_size = sz;
        k10d_comp_xrom_host = sub_xrom_ptr; k10d_comp_xrom_size = sz;
        fprintf(stderr, "[companion] extra code ROM: %s, %u bytes at 0x%06x\n", xrom, (unsigned)n, SUB_XROM_BASE);
    }

    /* the reset state lives in the CPU (survives reset); FR reset loads PC from the vector */
    Object *obj = object_new(cpu_type);
    CPUFRNState *env = &FRN_CPU(obj)->env;
    const uint8_t *vec = image + SUB_IMG_OFFSET + (SUB_TBR_RESET + 0x3FC - SUB_FLASH_BASE);
    env->reset_pc = (uint32_t)vec[0] << 24 | vec[1] << 16 | vec[2] << 8 | vec[3];
    env->reset_tbr = SUB_TBR_RESET;
    env->reset_state_set = true;
    env->board_main = false;
    env->code_lo = SUB_FLASH_BASE;
    env->code_hi = code_end;
    /* the interpreter's direct memory: RAM, the flash (direct only in ROM mode), the extra code ROM */
    env->win[0] = (FrnMemWindow){ K10D_COMP_RAM_BASE, K10D_COMP_RAM_SIZE, K10D_COMP_RAM_SIZE, k10d_comp_ram_host, NULL };
    env->win[1] = (FrnMemWindow){ K10D_COMP_FLASH_BASE, K10D_COMP_FLASH_SIZE, K10D_COMP_FLASH_SIZE,
                                  k10d_comp_flash_host, k10d_comp_flash_mr };
    env->nwin = 2;
    if (k10d_comp_xrom_size)
        env->win[env->nwin++] = (FrnMemWindow){ K10D_COMP_XROM_BASE, k10d_comp_xrom_size, k10d_comp_xrom_size,
                                                k10d_comp_xrom_host, NULL };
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

int k10d_companion_flash_dirty(void) { return sub_fl_dirty; }
