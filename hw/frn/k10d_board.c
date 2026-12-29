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
    .dump_state = k10d_dump_state,
};
