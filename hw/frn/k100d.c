/*
 * Pentax K100D (previous-generation Fujitsu Milbeaut, 6 MP CCD): bring-up board for the v1.02 firmware update
 * image FWDC156B.BIN, loaded with -bios.
 *
 * Measured from the firmware (running it, d363):
 *   0x10000000  the update image as loaded: the main program in the low 4 MiB, the companion CPU's 256 KiB
 *               program at image offset 0x400000 (same layout as the K10D's at 0x800000); reset vector at
 *               image offset 0xFFFFC = 0x100F0000 (the boot block)
 *   0x80000000  SDRAM (64 MiB; the 256 MiB window aliases)
 *   0x00000000  FR60 on-chip registers and RAM (the boot block's first stack is 0x42000)
 *   0x50040000-0x5008ffff, 0x6c000000, 0x70000000  peripherals written during init (not modelled yet)
 * Everything not modelled reads back what was written (FRN_LOG_UNMAPPED=1 logs each address once).
 *
 * Modelled devices:
 *   0x6c000060..77 four 16-bit reload timers, 6 bytes apart (control +0, count +2, reload +4): underflow,
 *                  control bit 2, after reload + 1 us.
 *   0x70000108/0c  cable detects, active low, read as idle: port 8 bit 3 (video out), port C bit 6 (USB).
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "accel/tcg/cpu-ldst.h"
#include "cpu.h"
#include "target/frn/board.h"
#include "hw/frn/frn_mcu.h"
#include "hw/frn/k10d_companion.h"
#include "hw/frn/frn_i2c_rtc.h"
#include "hw/frn/k10d_lcd.h"

#define K100D_ROM_BASE    0x10000000u
#define K100D_ROM_SIZE    0x00800000u     /* window; the image is 0x440000 bytes */
#define K100D_SDRAM_BASE  0x80000000u
#define K100D_SDRAM_WIN   0x10000000u
#define K100D_SDRAM_SIZE  0x04000000u     /* default 64 MiB (FRN_SDRAM_SIZE overrides), aliased across the window */
#define K100D_LOW_SIZE    0x01000000u     /* on-chip block, as RAM */
#define K100D_ENTRY       0x100F0000u     /* reset vector (image offset 0xFFFFC) */

static uint8_t *k100d_host_low, *k100d_host_rom, *k100d_host_sdram;
static uint32_t k100d_sdram_size = K100D_SDRAM_SIZE;

/* ---- the unmodelled bus: read-your-writes, every address logged once (FRN_LOG_UNMAPPED) ---- */
static GHashTable *bg_store;     /* addr + 1 -> byte + 1 */

static void bg_log(const char *kind, hwaddr a, uint64_t v, unsigned size)
{
    static int on = -1;
    static GHashTable *seen;
    if (on < 0) on = getenv("FRN_LOG_UNMAPPED") != NULL;
    if (!on) return;
    if (!seen) seen = g_hash_table_new(g_direct_hash, g_direct_equal);
    if (g_hash_table_contains(seen, GUINT_TO_POINTER((uint32_t)a + 1))) return;
    g_hash_table_add(seen, GUINT_TO_POINTER((uint32_t)a + 1));
    fprintf(stderr, "[UNMAPPED %s] 0x%08x = 0x%08x (sz%u) pc~0x%08x\n", kind, (uint32_t)a, (uint32_t)v, size,
            current_cpu ? FRN_CPU(current_cpu)->env.pc : 0);
}

static uint64_t bg_read(void *opaque, hwaddr a, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        gpointer p = bg_store ? g_hash_table_lookup(bg_store, GUINT_TO_POINTER((uint32_t)a + i + 1)) : NULL;
        v = (v << 8) | (p ? (uint8_t)(GPOINTER_TO_UINT(p) - 1) : 0);
    }
    bg_log("RD", a, v, size);
    return v;
}

static void bg_write(void *opaque, hwaddr a, uint64_t v, unsigned size)
{
    if (!bg_store) bg_store = g_hash_table_new(g_direct_hash, g_direct_equal);
    for (unsigned i = 0; i < size; i++)
        g_hash_table_insert(bg_store, GUINT_TO_POINTER((uint32_t)a + i + 1),
                            GUINT_TO_POINTER(((v >> (8 * (size - 1 - i))) & 0xff) + 1));
    bg_log("WR", a, v, size);
}

static const MemoryRegionOps bg_ops = {
    .read = bg_read,
    .write = bg_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
    .impl.min_access_size = 1,
    .impl.max_access_size = 4,
};

/* ---- the board (target/frn/board.h) ---- */
static void k100d_tick(CPUFRNState *env) { }

/*
 * Display frame interrupt. The display controller's interrupt enable (+0x10) and status (+0x12, write 1 to
 * clear) registers: while enable bit 0x400 is set, status bit 0x400 rises once per frame. The SoC's interrupt
 * summary at 0x70000012 shows it as bit 0x10, and the summary drives vector 18 (the firmware's dispatcher sends
 * its source code 0x113 = vector 18 to the summary demux 0x10111022, which posts event 0x9020; the display
 * driver then wakes the UI task). Frame rate 60 Hz on the emulated clock -- an assumption, not measured.
 */
#define K100D_FRAME_NS 16666667LL
static uint16_t dc_ien, dc_ist;
static int64_t dc_next_frame;

static uint16_t dc_out;
static void k100d_display_frames(void)
{
    if (!(dc_ien & 0x400) && !(dc_out & 0x8000)) { dc_next_frame = 0; return; }
    int64_t now = frn_clock_ns();
    if (!dc_next_frame) dc_next_frame = now + K100D_FRAME_NS;
    if (now >= dc_next_frame) {
        if (dc_ien & 0x400) dc_ist |= 0x400;
        if (dc_out & 0x8000) dc_ist |= 0x0004;   /* hypothesis: end of frame, not gated by the enable register */
        dc_next_frame += K100D_FRAME_NS;
        if (dc_next_frame <= now) dc_next_frame = now + K100D_FRAME_NS;
    }
}
static uint16_t k100d_irq_summary(void) { return (dc_ist & ((dc_ien & 0x400) | 0x0004)) ? 0x10 : 0; }

/*
 * The main/companion link: the K10D's CPUCOM protocol (full-duplex [cmd][len][payload] frames, the same per-byte
 * request/busy handshake; the companion program's routines and RAM are the K10D's at shifted addresses), with the
 * K100D's own pins, read from both programs:
 *  - power: the main runs only once the companion has powered it -- companion port A bit 2 (k100d_main_powered);
 *  - serial: the companion's UART 3 (0xC0..) with the main's serial channel 1 at 0x68 (status: RDRF bit 4, TDRE
 *    bit 3) / 0x69 (data), driver 0x1019fb44. The companion's UART 0 drives the top LCD, as on the K10D. (The main's
 *    channel 0 at 0x60, driver 0x101468dc, only streams set-up tables to another chip and receives nothing.)
 *  - main -> companion, on port 3: bit 4 = request, set after each byte is loaded (0x1019fbde) and cleared after
 *    the companion drops busy (0x1019fcd2) -> companion port 5 bit 0 and its rising-edge interrupt; bit 3 = wake
 *    (raised at power-up, dropped on the acknowledgement) -> port 5 bit 1; bit 5 -> port 5 bit 2. (Companion port
 *    1 bit 2 is the power switch, active low, left to the body: it is not a line from the main.)
 *  - companion -> main: port A bit 7 (acknowledge) = main port 3 bit 0 and external interrupt channel 5 (vector
 *    21); port A bit 6 (busy) = main port 3 bit 1, its rising edge outside a transfer (a message) = external
 *    interrupt channel 6 (vector 22). Both are taken only while the main enables them (ENIR 0x41 bits 5 / 6).
 *  - 0x6c000060 + 6 * n (control) / + 4 (reload): four 16-bit reload timers; channel 0 times the driver's per-byte
 *    waits, channel 1 the panel start-up delays. Underflow (bit 2) after reload + 1 microseconds.
 * Found with Keel (K10D CPUCOM decompile).
 */
static int lk_attn, lk_ack_irq;
static uint8_t lk_rx, lk_tx, lk_p3, lk_p4;
static bool lk_rdrf, lk_tx_full;
static struct { uint16_t csr, rlr; bool run; int64_t end_ns; } k100d_tmr[4];   /* 0x6c000060 + 6 * channel */

static void k100d_link_lines(void)
{
    if (!frn_mcu_env) return;
    k10d_companion_link_main_write((uint8_t)((((lk_p3 >> 4) & 1u) << 6) | (((lk_p3 >> 3) & 1u) << 5) |
                                             (((lk_p3 >> 5) & 1u) << 7)));
}

/* board interrupt sources: 0 = SoC interrupt summary (vec 18), 1 = companion busy PA6 (vec 22 / dev 0xb6), 2 = companion ack PA7 (vec 21 / dev 0xb5) */
static const uint8_t k100d_irq_vec[3] = { 18, 22, 21 };
static const char *const k100d_irq_name[3] = { "soc-summary", "companion-busy", "companion-ack" };
static uint32_t k100d_irq_poll(CPUFRNState *env, int lean)
{
    k100d_display_frames();
    if (!lk_attn && frn_mcu_env && k10d_companion_link_irq31()) lk_attn = 1;
    if (!lk_ack_irq && frn_mcu_env && k10d_companion_link_irq30()) lk_ack_irq = 1;
    uint8_t enir = cpu_ldub_data(env, 0x41u);
    return (k100d_irq_summary() ? 1u : 0) |
           ((lk_attn && (enir & 0x40u)) ? 2u : 0) |
           ((lk_ack_irq && (enir & 0x20u)) ? 4u : 0);
}
static void k100d_irq_taken(CPUFRNState *env, int src)
{
    if (src == 1) lk_attn = 0;
    if (src == 2) lk_ack_irq = 0;
}

static uint8_t k100d_link_xfer(void *opaque, uint8_t from_companion)
{
    uint8_t to_companion = lk_tx_full ? lk_tx : 0xff;
    lk_tx_full = false;
    lk_rx = from_companion;
    lk_rdrf = true;
    if (getenv("FRN_LINK_LOG"))
        fprintf(stderr, "[link] companion 0x%02x -> main, main 0x%02x -> companion\n", from_companion, to_companion);
    return to_companion;
}

/*
 * Display controller at 0x50060000 (located by its driver: the same enable handshake as the K10D's 0x40040004).
 * +0x80 output control/status: two request/active pairs -- bit 14 (0x4000) requests and bit 15 reports active
 * (driver waits for & 0xc000 == 0xc000, as the K10D's), bit 12 (0x1000) requests and bit 13 reports active
 * (waits for & 0x3000 == 0x3000). The active bits follow the request bits; other bits read as written. Layer buffer
 * addresses are written to +0x8c/+0x90/+0x94 (SDRAM addresses, e.g. 0x801a5800 / 0x801c1a00).
 */

static bool k100d_bus_read(CPUFRNState *e, uint32_t a, int size, uint32_t *v)
{
    if (a == 0x50060080u && size == 2) { *v = dc_out; return true; }
    if (a == 0x70000103u && size == 1 && frn_mcu_env) {                    /* port 3: bit 0 = PA7 ack, bit 1 = PA6 busy */
        *v = (cpu_ldub_data(e, a) & ~0x03u) | (k10d_companion_link_lines(0) & 0x03u);
        return true;
    }
    if (a == 0x50060010u && size == 2) { *v = dc_ien; return true; }        /* display interrupt enable */
    if (a == 0x50060012u && size == 2) { *v = dc_ist; return true; }        /* display interrupt status */
    if (a == 0x70000012u && size == 2) { *v = k100d_irq_summary(); return true; }   /* SoC interrupt summary */
    if (size == 1 && a == 0x60u) {           /* serial ch0 (dev 0xcc, AFE/TG init 0x101468dc): instant ready */
        *v = (cpu_ldub_data(e, a) & 0x07u) | 0x18u;
        return true;
    }
    if (size == 1 && a == 0x68u) {           /* serial ch1 (dev 0xcd, CPUCOM link): RDRF bit 4, TDRE bit 3 */
        *v = (cpu_ldub_data(e, a) & 0x07u) | (lk_rdrf ? 0x10u : 0) | (lk_tx_full ? 0 : 0x08u);
        return true;
    }
    if (size == 1 && a == 0x69u) {           /* link receive data: reading takes it */
        *v = lk_rx;
        lk_rdrf = false;
        return true;
    }
    if (size == 2 && a >= 0x6c000060u && a < 0x6c000078u && (a - 0x6c000060u) % 6u == 0) {   /* reload timer control */
        unsigned ch = (a - 0x6c000060u) / 6u;
        if (k100d_tmr[ch].run && frn_clock_ns() >= k100d_tmr[ch].end_ns) {
            k100d_tmr[ch].csr |= 0x0004u;
            if (!(k100d_tmr[ch].csr & 0x0010u)) k100d_tmr[ch].run = false;
        }
        *v = k100d_tmr[ch].csr;
        return true;
    }
    if (a == 0x70000108u && size == 1) { *v = cpu_ldub_data(e, a) | 0x08u; return true; }   /* no video cable */
    if (a == 0x7000010cu && size == 1) { *v = cpu_ldub_data(e, a) | 0x40u; return true; }   /* no USB cable */
    return false;
}
static void k100d_bus_write(CPUFRNState *e, uint32_t a, int size, uint32_t v, int phase)
{
    if (size == 1 && a == 0x69u && phase == FRN_BUS_AFTER_STORE) {               /* link send (serial ch1) */
        lk_tx = v;
        lk_tx_full = true;
    }
    if (size == 1 && (a == 0x70000103u || a == 0x70000104u) && phase == FRN_BUS_AFTER_STORE) {   /* link lines */
        if (a == 0x70000103u) lk_p3 = (uint8_t)v; else lk_p4 = (uint8_t)v;
        k100d_link_lines();
    }
    if (size == 2 && a >= 0x6c000060u && a < 0x6c000078u && phase == FRN_BUS_AFTER_STORE) {   /* reload timers */
        unsigned ch = (a - 0x6c000060u) / 6u, reg = (a - 0x6c000060u) % 6u;
        if (reg == 4) k100d_tmr[ch].rlr = (uint16_t)v;
        if (reg == 0) {
            uint16_t w = (uint16_t)v;
            if (!(w & 0x0004u)) k100d_tmr[ch].csr &= ~0x0004u;
            k100d_tmr[ch].csr = (k100d_tmr[ch].csr & 0x0004u) | (w & ~0x0005u);
            if ((w & 0x0003u) == 0x0003u) {
                k100d_tmr[ch].csr &= ~0x0004u;
                k100d_tmr[ch].run = true;
                k100d_tmr[ch].end_ns = frn_clock_ns() + ((int64_t)k100d_tmr[ch].rlr + 1) * 1000LL;
            } else if (!(w & 0x0002u)) {
                k100d_tmr[ch].run = false;
            }
        }
    }
    if (a >= 0x50060000u && a < 0x50070000u && phase == FRN_BUS_AFTER_STORE && getenv("FRN_LCD_LOG"))
        fprintf(stderr, "[disp] reg +0x%03x <- 0x%0*x (size %d)\n", a - 0x50060000u, size * 2, v, size);
    if (size == 2 && a == 0x50060010u && phase == FRN_BUS_AFTER_STORE) {
        if (getenv("FRN_LCD_LOG") && v != dc_ien) fprintf(stderr, "[disp] interrupt enable 0x%04x\n", v & 0xffff);
        dc_ien = v;
    }
    if (size == 2 && a == 0x50060012u && phase == FRN_BUS_AFTER_STORE) dc_ist &= ~v;   /* write 1 to clear */
    if (size == 2 && a == 0x50060080u && phase == FRN_BUS_AFTER_STORE) {                              /* display output */
        dc_out = (uint16_t)((v & ~0xa000u) | ((v & 0x4000u) << 1) | ((v & 0x1000u) << 1));
        if (getenv("FRN_LCD_LOG")) fprintf(stderr, "[disp] output control 0x%04x -> status 0x%04x\n", v & 0xffff, dc_out);
    }
}

static bool k100d_key(const char *name, bool down) { return false; }
static unsigned k100d_led_ons(void) { return 0; }
static int k100d_frames(long ic, uint64_t *hash) { return -1; }

static void k100d_dump_state(FILE *f)
{
    fprintf(f, "low=%016llx\n", (unsigned long long)frn_hash_bytes(k100d_host_low, K100D_LOW_SIZE));
    fprintf(f, "sdram=%016llx\n", (unsigned long long)frn_hash_bytes(k100d_host_sdram, k100d_sdram_size));
    fprintf(f, "rom=%016llx\n", (unsigned long long)frn_hash_bytes(k100d_host_rom, K100D_ROM_SIZE));
}

/* As on the K10D, the main CPU runs only once the companion has powered it: companion port A bit 2 (latched) */
static bool k100d_main_powered(void)
{
    static bool on;
    if (!frn_mcu_env || on) return true;
    on = (frn_mcu_io[0x0A] & frn_mcu_io[0x40A] & 0x04) != 0;
    return on;
}

static const FrnBoard k100d_board = {
    .main_powered = k100d_main_powered,
    .name = "k100d",
    .tick = k100d_tick,
    .tick_lean = k100d_tick,
    .irq_vec = k100d_irq_vec,
    .irq_name = k100d_irq_name,
    .n_irq = 3,
    .irq_poll = k100d_irq_poll,
    .irq_taken = k100d_irq_taken,
    .bus_read = k100d_bus_read,
    .bus_write = k100d_bus_write,
    .run_others = frn_mcu_run,   /* the companion CPU, when attached (FRN_COMPANION=1) */
    .key = k100d_key,
    .led_ons = k100d_led_ons,
    .frames_tick = k100d_frames,
    .frames_final = k100d_frames,
    .dump_state = k100d_dump_state,
};

/*
 * The K100D body around the companion MCU: only the serial link to the main CPU is modelled. Assumptions, none
 * yet measured on a K100D: the input pins that nothing drives read high (pulled up) -- the chip's default with
 * no port_pins hook -- and the A/D inputs read full scale (0x3ff), the chip's default with no adc_in hook.
 */
static const FrnMcuBody k100d_body = {
    .uart = { [3] = { .xfer = k100d_link_xfer } },   /* the link to the main CPU, as on the K10D */
};

static void k100d_init(MachineState *machine)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *bg = g_new(MemoryRegion, 1), *low = g_new(MemoryRegion, 1);
    MemoryRegion *rom = g_new(MemoryRegion, 1), *sdram = g_new(MemoryRegion, 1);
    FRNCPU *cpu = FRN_CPU(cpu_create(machine->cpu_type));

    memory_region_init_io(bg, NULL, &bg_ops, NULL, "k100d.unmodelled", 0x100000000ULL);
    memory_region_add_subregion_overlap(sysmem, 0, bg, -1);
    memory_region_init_ram(low, NULL, "k100d.low", K100D_LOW_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0, low);
    memory_region_init_ram(rom, NULL, "k100d.rom", K100D_ROM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, K100D_ROM_BASE, rom);
    if (getenv("FRN_SDRAM_SIZE")) {     /* bytes, a power of two up to the window */
        uint32_t v = (uint32_t)strtoul(getenv("FRN_SDRAM_SIZE"), NULL, 0);
        if (v && !(v & (v - 1)) && v <= K100D_SDRAM_WIN) k100d_sdram_size = v;
    }
    memory_region_init_ram(sdram, NULL, "k100d.sdram", k100d_sdram_size, &error_fatal);
    memory_region_add_subregion(sysmem, K100D_SDRAM_BASE, sdram);
    for (uint32_t off = k100d_sdram_size; off < K100D_SDRAM_WIN; off += k100d_sdram_size) {
        MemoryRegion *al = g_new(MemoryRegion, 1);
        memory_region_init_alias(al, NULL, "k100d.sdram.alias", sdram, 0, k100d_sdram_size);
        memory_region_add_subregion(sysmem, K100D_SDRAM_BASE + off, al);
    }
    frn_i2c_rtc_init(sysmem, 0x6c000120);   /* the RTC's I2C bus: same controller and RTC as the K10D's */
    /* the rear TFT panel's CSIO channel (same layout, baud 0x88 and panel register 0x11 as the K10D's at
     * 0x5c004000); its chip-select GPIO and interrupt line are not identified yet: always selected, no IRQ */
    frn_lcd_panel_init(sysmem, 0x6c000100, 0, 0, NULL);
    k100d_host_low = memory_region_get_ram_ptr(low);
    k100d_host_rom = memory_region_get_ram_ptr(rom);
    k100d_host_sdram = memory_region_get_ram_ptr(sdram);
    memset(k100d_host_rom, 0xff, K100D_ROM_SIZE);

    if (!machine->firmware) {
        error_report("k100d: -bios <FWDC156B.BIN> is required");
        exit(1);
    }
    int sz = load_image_size(machine->firmware, k100d_host_rom, K100D_ROM_SIZE);
    if (sz < 0x00440000) {
        error_report("k100d: %s: expected the 0x440000-byte update image, got %d bytes", machine->firmware, sz);
        exit(1);
    }

    /* FRN_COMPANION=1: the companion MCU, its program at image offset 0x400000 (same MCU and layout as the
     * K10D's) */
    /* The companion's body: the K10D body's inputs (switch matrix, slot and power pins, ADC values, EEPROM, AF
     * module) as the working hypothesis -- the two cameras are expected to be very similar, and with them the
     * K100D boots through the I2C RTC, the panel and display bring-up (with the bare body it stops at the first
     * companion exchanges), with the K100D's link on UART 3 as on the K10D and the K10D's top-LCD driver on
     * UART 0. FRN_K100D_BODY=minimal: the bare body (inputs pulled up, ADC full scale). */
    static FrnMcuBody body_k10d_inputs;
    const FrnMcuBody *body = &k100d_body;
    if (!getenv("FRN_K100D_BODY") || strcmp(getenv("FRN_K100D_BODY"), "minimal")) {
        body_k10d_inputs = *k10d_body_ops();
        body_k10d_inputs.uart[3] = k100d_body.uart[3];
        body = &body_k10d_inputs;
    }
    frn_mcu_init(machine->cpu_type, k100d_host_rom, sz, 0x00400000u, body);

    CPUFRNState *env = &cpu->env;
    env->board_main = true;
    env->board = &k100d_board;
    env->code_lo = K100D_ROM_BASE;
    env->code_hi = K100D_ROM_BASE + K100D_ROM_SIZE;
    const FrnMemWindow win[] = {
        { K100D_SDRAM_BASE, K100D_SDRAM_WIN, k100d_sdram_size, k100d_host_sdram, NULL, 0 },
        { K100D_ROM_BASE, K100D_ROM_SIZE, K100D_ROM_SIZE, k100d_host_rom, NULL, 0 },
    };
    frn_set_windows(env, win, ARRAY_SIZE(win));
    env->onchip_host = k100d_host_low;
    env->pc = getenv("FRN_ENTRY") ? (uint32_t)strtoul(getenv("FRN_ENTRY"), NULL, 16) : K100D_ENTRY;
}

static void k100d_machine_init(MachineClass *mc)
{
    mc->desc = "Pentax K100D (previous-generation Fujitsu Milbeaut, FR) -- bring-up";
    mc->init = k100d_init;
    mc->default_cpu_type = TYPE_FRN_CPU;
}

DEFINE_MACHINE("k100d", k100d_machine_init)
