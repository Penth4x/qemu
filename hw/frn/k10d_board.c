/*
 * The K10D board as the FR CPU core sees it (target/frn/board.h): the per-instruction device time of the
 * K10D's models. hw/frn/k10d.c attaches it to the main CPU.
 */
#include "qemu/osdep.h"
#include "target/frn/board.h"
#include "hw/frn/k10d_board.h"
#include "hw/frn/k10d_imgproc.h"
#include "hw/frn/k10d_capture.h"
#include "hw/frn/k10d_cpucom.h"
#include "hw/frn/k10d_usb.h"
#include "hw/frn/k10d_sd.h"
#include "hw/frn/k10d_companion.h"
#include "hw/frn/k10d_prime_irq.h"
#include "hw/frn/k10d_link.h"
#include "hw/frn/k10d_display.h"
#include "accel/tcg/cpu-ldst.h"

/* one instruction of device time: image-processor and capture engine countdowns, the timed companion-CPU
 * messages, and the opt-in USB socket / SD card-eject polls */
static void k10d_tick(CPUFRNState *env)
{
    k10d_img_tick_fast();                             /* image-processor operation timing */
    if (k10d_cap_enabled()) {
        frn_bus_set_env(env); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
        k10d_cap_tick();
    }
    k10d_cpucom_tick();                               /* timed companion-CPU messages */
    if (unlikely(k10d_usb_active)) k10d_usb_tick();   /* opt-in MB86S02 USB socket poll */
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick(); /* opt-in SDHCI card-eject poll */
}

/* FRN_JIT: k10d_tick with the capture model's no-op ticks skipped (k10d_cap_tick_lean) */
static void k10d_tick_lean(CPUFRNState *env)
{
    k10d_img_tick_fast();
    if (k10d_cap_enabled()) {
        frn_bus_set_env(env); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
        k10d_cap_tick_lean();
    }
    k10d_cpucom_tick();
    if (unlikely(k10d_usb_active)) k10d_usb_tick();
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick();
}

/*
 * Interrupt sources on the K10D board, in the order requests of equal level are taken. Bit i of
 * k10d_irq_poll's result = source i.
 */
enum {
    KI_CPUCOM, KI_SUBCPU, KI_IMG, KI_RC0, KI_RC1, KI_C34, KI_C36, KI_C37, KI_C38, KI_C41, KI_C42, KI_C44, KI_C47,
    KI_USB, KI_SD, KI_P43, KI_P50, KI_CSIO, KI_N
};
static const uint8_t k10d_irq_vec[KI_N] = {
    [KI_CPUCOM] = 31, [KI_SUBCPU] = 30, [KI_IMG] = 35, [KI_RC0] = 39, [KI_RC1] = 40,
    [KI_C34] = 34, [KI_C36] = 36, [KI_C37] = 37, [KI_C38] = 38, [KI_C41] = 41, [KI_C42] = 42, [KI_C44] = 44,
    [KI_C47] = 47, [KI_USB] = 48, [KI_SD] = 49, [KI_P43] = 43, [KI_P50] = 50, [KI_CSIO] = 53,
};
static const char *const k10d_irq_name[KI_N] = {
    [KI_CPUCOM] = "cpucom", [KI_SUBCPU] = "subcpu", [KI_IMG] = "imgproc", [KI_RC0] = "rescon", [KI_RC1] = "rescon",
    [KI_C34] = "cap", [KI_C36] = "cap", [KI_C37] = "cap", [KI_C38] = "cap", [KI_C41] = "cap", [KI_C42] = "cap",
    [KI_C44] = "cap", [KI_C47] = "cap", [KI_USB] = "usb", [KI_SD] = "sdhc", [KI_P43] = "prime43",
    [KI_P50] = "prime50", [KI_CSIO] = "csio",
};

static int cpucom_attn;      /* companion-CPU attention line (vector 31), latched until taken */
static int subcpu_rel_irq;   /* companion capture sync line (vector 30), latched until taken */

static uint32_t k10d_irq_poll(CPUFRNState *e, int lean)
{
    uint32_t m = 0;
    /* Companion-CPU attention line (k10d_companion.c, or the k10d_cpucom.c message model): vector 31,
     * level from ICR15. */
    if (!cpucom_attn) {
        if (k10d_companion_env) { if (k10d_companion_link_irq31()) cpucom_attn = 1; }
        else if (k10d_cpucom_enabled() && k10d_cpucom_attention()) cpucom_attn = 1;
    }
    if (cpucom_attn) m |= 1u << KI_CPUCOM;
    /* Companion-CPU capture sync line (P0A.7 -> 0x50000106 bit 0): vector 30, ICR14 (0x44e). */
    if (k10d_companion_env) {
        if (k10d_companion_link_irq30() && frn_irq_level(e, 30) < 0x1F) subcpu_rel_irq = 1;
        if (subcpu_rel_irq) m |= 1u << KI_SUBCPU;
    }
    /* Image-processor operation engine (k10d_imgproc.c): vector 35, level-triggered. */
    if (lean ? k10d_img_irq_fast() : k10d_img_irq()) m |= 1u << KI_IMG;
    /* Resolution converters (k10d_imgproc.c): vectors 39 / 40. */
    if (k10d_rc_irq_fast(0)) m |= 1u << KI_RC0;
    if (k10d_rc_irq_fast(1)) m |= 1u << KI_RC1;
    /* Milbeaut M-4 capture/develop/codec blocks (k10d_capture.c): opt-in (FRN_CAP_MODEL=1). */
    if (k10d_cap_enabled()) {
        if (lean) {
            /* FRN_JIT: the same eight pure bank reads in one call (k10d_cap_irq_mask bit order) */
            uint32_t c = k10d_cap_irq_mask();
            if (c & 0x01) m |= 1u << KI_C34;
            if (c & 0x02) m |= 1u << KI_C36;
            if (c & 0x04) m |= 1u << KI_C37;
            if (c & 0x08) m |= 1u << KI_C38;
            if (c & 0x10) m |= 1u << KI_C41;
            if (c & 0x20) m |= 1u << KI_C42;
            if (c & 0x40) m |= 1u << KI_C44;
        } else {
            if (k10d_cap_irq34()) m |= 1u << KI_C34;
            if (k10d_cap_irq36()) m |= 1u << KI_C36;
            if (k10d_cap_irq37()) m |= 1u << KI_C37;
            if (k10d_cap_irq38()) m |= 1u << KI_C38;
            if (k10d_cap_irq41()) m |= 1u << KI_C41;
            if (k10d_cap_irq42()) m |= 1u << KI_C42;
            if (k10d_cap_irq44()) m |= 1u << KI_C44;
            if (k10d_cap_irq47()) m |= 1u << KI_C47;
        }
    }
    /* Unified event-driven level-IRQ summary (USB vec48, SDHCI vec49, PRIME vec43/50, CSIO vec53): single
     * global load on the hot path; zero out-of-line calls and zero per-channel checks when idle. */
    uint32_t db = k10d_dev_irq_bits;
    if (unlikely(db)) {
        if (db & K10D_DEV_IRQ_USB)  m |= 1u << KI_USB;
        if (db & K10D_DEV_IRQ_SD)   m |= 1u << KI_SD;
        if (db & K10D_DEV_IRQ_P43)  m |= 1u << KI_P43;
        if (db & K10D_DEV_IRQ_P50)  m |= 1u << KI_P50;
        if ((db & K10D_DEV_IRQ_CSIO_ANY) && k10d_csio_irq53()) m |= 1u << KI_CSIO;
    }
    return m;
}

static void k10d_irq_taken(CPUFRNState *e, int src)
{
    if (src == KI_CPUCOM) cpucom_attn = 0;
    if (src == KI_SUBCPU) subcpu_rel_irq = 0;
}

/*
 * The main CPU's bus outside its direct windows (board.h bus_read / bus_write): the image processor and
 * capture blocks, serial channel 2, the GPIO input port, the LCD scanout register (logged), and the companion
 * link (hw/frn/k10d_link.c).
 */
static uint64_t k10d_lcd_writes;      /* debug: count of LCD-reg writes */
static uint32_t k10d_lcd_scanout;     /* debug: scanout base once programmed */

static bool k10d_bus_read(CPUFRNState *e, uint32_t a, int size, uint32_t *v)
{
    switch (size) {
    case 1:
        if (a == 0x5c004023u || a == 0x5c004024u) { *v = 0xffu; return true; }   /* serial channel 2 RX (idle bus) */
        { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read8(a, &cv)) { *v = cv & 0xffu; return true; } }
        /* Black-box DSP GPIO handshake at 0x50000106: the firmware sets bit 0x40 ("byte
         * ready" req to DSP) and polls bit 0x01 ("DSP ready" ack). Model the DSP acking:
         * bit 0x01 mirrors bit 0x40 (ack follows req), so the per-byte handshake proceeds. */
        /* 0x5c005000..0x5c00500f (Fujitsu I2C + Ricoh R2025S RTC) is modeled by hw/frn/k10d_rtc.c. */
        /* FRN_GPIO107=hex: main-CPU input pins on port 0x50000107, ORed into reads. Bits 0x20 /
         * 0x80 / 0x40 are the active-low inputs the screen manager reports as status items
         * 0x2b / 0x2c / 0x2d (flag objects at screen manager +0x68/+0x6c/+0x70); the port is
         * RAM-backed and reads 0 (= all asserted) without this. Default 0x80: item 0x2c released.
         * With it asserted, every companion status update sends the mode controller to mode 0
         * (rear display off) instead of passing keys to the UI. 0x40 is left asserted (with it
         * released the key messages are not processed). 0x20 is the video-out cable detect, active
         * low (k10d-firmware-c issue #7: item 0x2b -> event 30/230 -> 0x1048fbb6 programs the
         * 0x4004xxxx video block, PAL or NTSC by setting 0xaa); the default leaves it asserted, i.e.
         * the firmware sees a TV cable plugged in -- FRN_GPIO107=a0 is a camera without one.
         * FRN_GPIO107=0 = old behaviour. */
        if (a == 0x50000107u) { static int g = -2;
            if (g == -2) { const char *gv = getenv("FRN_GPIO107"); g = gv ? (int)strtol(gv, NULL, 16) : 0x80; }
            if (g) { *v = cpu_ldub_data(e, a) | (uint32_t)g; return true; } }
        return k10d_link_read8(e, a, v);
    case 2:
        /* Serial channel 2 at 0x5c004020 (same layout as the companion link at 0x5c004040:
         * +0 control/status, bit 0x100 start, bit 0x800 transfer done; data +3). The capture
         * task's start-up (0x1041dc02 -> 0x104115ec) talks to a device on it and busy-waits on
         * bit 0x800 with no timeout. Model: transfers complete at once (device not identified;
         * received bytes read 0xff). FRN_CH2_LOG=1 logs the bytes sent. */
        if (a == 0x5c004020u) { *v = cpu_lduw_be_data(e, a) | 0x0800u; return true; }
        { uint32_t iv; if (k10d_img_read16(a, &iv)) { *v = iv & 0xffff; return true; } }   /* image-processor model */
        { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read16(a, &cv)) { *v = cv & 0xffff; return true; } }
        return k10d_link_read16(e, a, v);
    case 4:
        { uint32_t iv; if (k10d_img_read32(a, &iv)) { *v = iv; return true; } }   /* image-processor model */
        { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read32(a, &cv)) { *v = cv; return true; } }
        return false;
    }
    return false;
}

static void k10d_bus_write(CPUFRNState *e, uint32_t a, int size, uint32_t v, int phase)
{
    if (size == 1 && phase == FRN_BUS_BEFORE_STORE) {
        if ((a == 0x5c004023u || a == 0x5c004024u)) { static int lg = -1, n; if (lg < 0) lg = getenv("FRN_CH2_LOG") ? 1 : 0;
            if (lg && n++ < 400) fprintf(stderr, "[ch2] tx 0x%02x (reg %x) pc~0x%08x\n", v & 0xff, a & 0xff, e->pc); }
        if ((a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) k10d_img_write8(a, v);   /* converter LUT bytes */
        if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
            frn_bus_set_env(e); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
            k10d_cap_write8(a, v & 0xffu, e->pc, frn_trace_out());
        }
    } else if (size == 1 && phase == FRN_BUS_AFTER_STORE) {
        k10d_link_write8(e, a, v);
    } else if (size == 2 && phase == FRN_BUS_AFTER_STORE) {
        if (a == 0xd64 && (v & 0x8000)) k10d_sddma_start(e);   /* the SD block mover (k10d_sddma.c) */
        if ((a & 0xffff0000u) == 0x40060000u || (a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) {   /* image-processor model */
            frn_bus_set_env(e); k10d_img_set_store(frn_bus_st8); k10d_img_set_load(frn_bus_ld8);
            k10d_img_write16(a, v & 0xffff, frn_trace_out(), frn_bus_ld16, frn_bus_ld32);
        } else if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
            frn_bus_set_env(e); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
            k10d_cap_write16(a, v & 0xffff, e->pc, frn_trace_out());
        }
        k10d_link_write16(e, a, v);
    } else if (size == 4 && phase == FRN_BUS_BEFORE_STORE) {
        if ((a & 0xffff0000u) == 0x40060000u || (a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) {   /* image-processor model: two halfwords */
            frn_bus_set_env(e); k10d_img_set_store(frn_bus_st8); k10d_img_set_load(frn_bus_ld8);
            k10d_img_write16(a, v >> 16, frn_trace_out(), frn_bus_ld16, frn_bus_ld32);
            k10d_img_write16(a + 2, v & 0xffff, frn_trace_out(), frn_bus_ld16, frn_bus_ld32);
        } else if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
            frn_bus_set_env(e); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
            k10d_cap_write32(a, v, e->pc, frn_trace_out());
        }
        if (a >= 0x40100000 && a < 0x40101000) {
            k10d_lcd_writes++;
            if (a == 0x40100800 && v && !k10d_lcd_scanout) {
                k10d_lcd_scanout = v;
                fprintf(stderr, "[LCD] *** scanout base programmed: 0x40100800 <- %08x (lcd_writes=%llu) ***\n",
                        v, (unsigned long long)k10d_lcd_writes);
            }
        }
    }
}

/*
 * The companion MCU (hw/frn/k10d_companion.c) as the board's second CPU: the main CPU runs only once the
 * companion has powered it (port D bit 0), and the companion runs one instruction per FRN_COMPANION_RATIO
 * (default 4) main ones, stepped after each main batch so both stay on the instruction time base
 * (deterministic).
 */
static bool k10d_main_powered(void)
{
    return !k10d_companion_env || k10d_companion_main_power();
}

static inline __attribute__((always_inline)) void k10d_companion_step(CPUFRNState *c, long *pclog_p, const int lean)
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
    if (unlikely(k10d_companion_xrom_base && c->pc < k10d_companion_xrom_base)
        && !k10d_companion_ours_in_ram(c->pc)) {
        fprintf(stderr, "\n[companion] *** STOCK CODE EXECUTED at 0x%05x (rp 0x%05x, ic %llu): the "
                "recompiled companion must not run stock code ***\n", c->pc, c->rp,
                (unsigned long long)c->icount);
        exit(3);
    }
    frn_cpu_exec(c, lean);
    if (lean) k10d_companion_tick_lean(); else k10d_companion_tick();
}

static void k10d_run_others(CPUFRNState *main, int insns, int lean)
{
    if (!k10d_companion_env) return;
    static int owed;
    CPUFRNState *c = k10d_companion_env;
    static long pclog = -1;   /* FRN_COMPANION_PCLOG=n: log its first n instructions */
    if (pclog < 0) { const char *pl = getenv("FRN_COMPANION_PCLOG"); pclog = pl ? strtol(pl, NULL, 0) : 0; }
    static int ratio = -1;    /* FRN_COMPANION_RATIO: main instructions per companion one */
    if (ratio < 0) { const char *rr = getenv("FRN_COMPANION_RATIO"); ratio = rr && atoi(rr) > 0 ? atoi(rr) : 4; }
    if (lean)
        for (owed += insns; owed >= ratio; owed -= ratio) k10d_companion_step(c, &pclog, 1);
    else
        for (owed += insns; owed >= ratio; owed -= ratio) k10d_companion_step(c, &pclog, 0);
}


/* FRN_ENDSTATE: the companion CPU and every host-backed memory, in the order the dump has always used */
extern uint8_t *k10d_host_lowram, *k10d_host_rom, *k10d_host_rom_hi, *k10d_host_sdram, *k10d_host_wram;
extern uint32_t k10d_sdram_size;
static void k10d_dump_state(FILE *f)
{
    frn_dump_cpu(f, "comp", k10d_companion_env);
    fprintf(f, "lowram=%016llx\n", (unsigned long long)frn_hash_bytes(k10d_host_lowram, 0x01000000));
    fprintf(f, "sdram=%016llx\n",  (unsigned long long)frn_hash_bytes(k10d_host_sdram, k10d_sdram_size));
    fprintf(f, "wram=%016llx\n",   (unsigned long long)frn_hash_bytes(k10d_host_wram, 0x00100000));
    fprintf(f, "rom=%016llx\n",    (unsigned long long)frn_hash_bytes(k10d_host_rom, 0x00800000));
    fprintf(f, "rom_hi=%016llx\n", (unsigned long long)frn_hash_bytes(k10d_host_rom_hi, 0x00800000));
}

const FrnBoard k10d_board = {
    .name = "k10d",
    .tick = k10d_tick,
    .tick_lean = k10d_tick_lean,
    .irq_vec = k10d_irq_vec,
    .irq_name = k10d_irq_name,
    .n_irq = KI_N,
    .irq_poll = k10d_irq_poll,
    .irq_taken = k10d_irq_taken,
    .bus_read = k10d_bus_read,
    .main_powered = k10d_main_powered,
    .run_others = k10d_run_others,
    .key = k10d_key_inject,
    .led_ons = k10d_sd_led_ons,
    .frames_tick = k10d_frames_tick,
    .frames_final = k10d_frames_final,
    .bus_write = k10d_bus_write,
    .dump_state = k10d_dump_state,
};
