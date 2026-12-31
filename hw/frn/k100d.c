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
 *   0x50060000     the display controller's scan-out, shown in a qemu window and saved by FRN_FRAMES (below);
 *                  keys typed in the window are the rear buttons (k100d_key).
 *   0x72000000     SDHCI host controller (backed by k10d_sd.c / FRN_SD), FR60 on-chip DMAC ch 4 (0x220/0x224,
 *                  0x1020/0x1024), and on-chip reload timer 0x58/0x5e (used by the SD driver's delay loop).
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
#include "hw/frn/k10d_sound.h"
#include "hw/frn/frn_i2c_rtc.h"
#include "hw/frn/k10d_lcd.h"
#include "hw/frn/k10d_sd.h"
#include "hw/frn/k10d_usb.h"
#include "hw/frn/k10d_capture.h"
#include "hw/frn/prime/prime_kernels.h"
#include "ui/console.h"
#include "ui/input.h"
#include "qapi/qapi-types-ui.h"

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

static uint16_t dc_ien, dc_ist;   /* display/DMA interrupt enable / status (+0x10 / +0x12), below */
static uint16_t k100d_soc_sum;    /* cached SoC interrupt summary (0x70000012), updated on register/event changes */
static uint32_t k100d_poll_flags; /* nonzero when soc_sum, deferred JPEG/capture, or TG VD state needs slow poll */
static uint8_t lk_enir_mask = 0x01u; /* bit 6 = lk_attn, bit 5 = lk_ack_irq, bit 0 = 1 (TG VD enable) */
static void k100d_soc_sum_update(void);
static inline void k100d_poll_flags_update(void);
static uint16_t dc_ywarn = 0xff00, dc_yblink = 0x0f0f;   /* YWARNINGLEVEL (+0x88) and blink period (+0x8a) */
static uint16_t ccd_sro_ist, ccd_sro_cfg, ccd_sro_ien = 0xffff;
static uint16_t ccd_dma_ctrl, b2y_ctrl, b2y_ien = 0x8000, b2y_ist, b2y_dma_ctrl, raw_dma_ctrl;
static bool ccd_vd_armed, ccd_dma_active, b2y_pend, raw_dma_pend, ccd_tg_vd_irq, ccd_frame_dark;
static int64_t ccd_vd_due_ns, ccd_tg_vd_next_ns, ccd_tg_vd_next_tick, b2y_due_ns, raw_dma_due_ns;
static uint32_t ccd_dma_addr, ccd_dma_active_addr, ccd_field0_addr;

static uint32_t k100d_reg(uint32_t a, unsigned n)
{
    uint8_t b[4] = { 0 };
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, n);
    return n == 2 ? (uint32_t)b[0] << 8 | b[1] : (uint32_t)b[0] << 24 | b[1] << 16 | b[2] << 8 | b[3];
}

/*
 * Fill engine at 0x50060180, which clears a frame before the firmware draws into it (as the K10D's image-processor
 * fills do): +0x180 mode (bit 14 = start, bit 2 = fill; bits 1-0 the format: 0 = planar YCbCr 4:2:0, 1 = 4:2:2,
 * 2 = a single plane, e.g. an overlay's alpha plane), +0x18e line stride, +0x190 width and +0x192 height in bytes,
 * +0x194 the value
 * (Y << 16 | Cb << 8 | Cr; a single plane takes the Y byte), +0x1a4 / +0x1a8 / +0x1ac the Y / Cb / Cr planes.
 * Mode bit 2 clear is a copy that decimates M-of-N (decoded by Keel from the setters 0x10152914..0x101529bc and the
 * callers of 0x1020122e): source planes +0x198 / +0x19c / +0x1a0, source line stride +0x18c, +0x182 = vertical
 * period << 8 | horizontal period (5 bits each, 0 = 32), +0x184 / +0x188 the vertical / horizontal keep masks,
 * most significant bit first (period 2 with 0xc0000000 = 1:1; period 4 with 0x90000000 = 1/2).
 * Jobs finish at once: start reads back clear and display interrupt status bit 0x0004 rises (job done).
 */
static void k100d_fill_plane(uint32_t base, unsigned stride, unsigned w, unsigned h, uint8_t val)
{
    for (unsigned y = 0; y < h; y++)
        for (unsigned x = 0; x < w; x++)
            k100d_host_sdram[(base + y * stride + x) & (k100d_sdram_size - 1)] = val;
}

static void k100d_copy_plane(uint32_t src, unsigned sstr, uint32_t dst, unsigned dstr,
                             unsigned w, unsigned h, unsigned hp, unsigned vp, uint32_t hmask, uint32_t vmask)
{
    uint32_t m = k100d_sdram_size - 1u;
    unsigned dy = 0;
    for (unsigned sy = 0; sy < h; sy++) {
        if (!((vmask >> (31u - (sy % vp))) & 1u)) continue;
        unsigned dx = 0;
        for (unsigned sx = 0; sx < w; sx++) {
            if (!((hmask >> (31u - (sx % hp))) & 1u)) continue;
            k100d_host_sdram[(dst + dy * dstr + dx) & m] = k100d_host_sdram[(src + sy * sstr + sx) & m];
            dx++;
        }
        dy++;
    }
}

static void k100d_fill(uint32_t mode)
{
    dc_ist |= 0x0004;
    k100d_soc_sum_update();
    unsigned stride = k100d_reg(0x5006018e, 2), w = k100d_reg(0x50060190, 2), h = k100d_reg(0x50060192, 2);
    unsigned fmt = mode & 3u, ch = fmt == 0 ? h / 2 : h;   /* chroma rows: 4:2:0 half, 4:2:2 full */
    if (!(mode & 0x0004u)) {
        unsigned sstr = k100d_reg(0x5006018c, 2);
        uint16_t per = k100d_reg(0x50060182, 2);
        unsigned hp = (per & 0x1fu) ? (per & 0x1fu) : 32u;
        unsigned vp = ((per >> 8) & 0x1fu) ? ((per >> 8) & 0x1fu) : 32u;
        uint32_t vmask = k100d_reg(0x50060184, 4), hmask = k100d_reg(0x50060188, 4);
        k100d_copy_plane(k100d_reg(0x50060198, 4), sstr, k100d_reg(0x500601a4, 4), stride, w, h, hp, vp, hmask, vmask);
        if (fmt < 2) {
            unsigned chp = hp > 1 ? hp / 2 : 1u, cvp = (fmt == 0 && vp > 1) ? vp / 2 : vp;
            uint32_t chm = 0, cvm = (fmt == 0) ? 0 : vmask;
            for (unsigned i = 0; i < chp; i++)
                if ((hmask >> (31u - i * 2u)) & 1u) chm |= 1u << (31u - i);
            if (fmt == 0) {
                for (unsigned i = 0; i < cvp; i++)
                    if ((vmask >> (31u - i * 2u)) & 1u) cvm |= 1u << (31u - i);
            }
            /* fmt == 0 copy converts 4:2:2 source -> 4:2:0 dest (step 2 source chroma rows = sstr bytes per dest row) */
            unsigned csstr = (fmt == 0) ? sstr : (sstr / 2);
            k100d_copy_plane(k100d_reg(0x5006019c, 4), csstr, k100d_reg(0x500601a8, 4), stride / 2,
                             w / 2, ch, chp, cvp, chm, cvm);
            k100d_copy_plane(k100d_reg(0x500601a0, 4), csstr, k100d_reg(0x500601ac, 4), stride / 2,
                             w / 2, ch, chp, cvp, chm, cvm);
        }
        if (getenv("FRN_LCD_LOG"))
            fprintf(stderr, "[disp] copy mode 0x%04x %ux%u sstr=%u dstr=%u per=%ux%u mask=%08x/%08x 0x%08x->0x%08x\n",
                    mode, w, h, sstr, stride, hp, vp, hmask, vmask,
                    k100d_reg(0x50060198, 4), k100d_reg(0x500601a4, 4));
        return;
    }
    uint32_t val = k100d_reg(0x50060194, 4);
    k100d_fill_plane(k100d_reg(0x500601a4, 4), stride, w, h, val >> 16);
    if (fmt < 2) {
        k100d_fill_plane(k100d_reg(0x500601a8, 4), stride / 2, w / 2, ch, val >> 8);
        k100d_fill_plane(k100d_reg(0x500601ac, 4), stride / 2, w / 2, ch, val);
    }
    if (getenv("FRN_LCD_LOG"))
        fprintf(stderr, "[disp] fill mode 0x%04x %ux%u stride %u value 0x%06x at 0x%08x\n", mode, w, h, stride, val,
                k100d_reg(0x500601a4, 4));
}

/*
 * Single-plane resizer at 0x50020000 + DMA at 0x50060140 (0x10200caa / 0x10200e4c):
 *   0x50060146 src stride, 0x50060144 dst stride, 0x5006014c src base, 0x50060148 dst base;
 *   0x50020006 dst height, 0x50020008 dst width, 0x5002000a V step (8.8), 0x5002000c H step (8.8);
 *   started by 0x50020000 bit 3 (after 0x50060140 bit 14); raises display interrupt status bit 0x0008.
 */
static void k100d_resize(void)
{
    unsigned sstr = k100d_reg(0x50060146, 2), dstr = k100d_reg(0x50060144, 2);
    uint32_t src = k100d_reg(0x5006014c, 4), dst = k100d_reg(0x50060148, 4);
    unsigned dh = k100d_reg(0x50020006, 2), dw = k100d_reg(0x50020008, 2);
    unsigned vs = k100d_reg(0x5002000a, 2), hs = k100d_reg(0x5002000c, 2);
    if (!vs) vs = 0x100u;
    if (!hs) hs = 0x100u;
    uint32_t m = k100d_sdram_size - 1u;
    for (unsigned y = 0; y < dh; y++) {
        unsigned sy = (y * vs) >> 8;
        for (unsigned x = 0; x < dw; x++) {
            unsigned sx = (x * hs) >> 8;
            k100d_host_sdram[(dst + y * dstr + x) & m] = k100d_host_sdram[(src + sy * sstr + sx) & m];
        }
    }
    dc_ist |= 0x0008u;
    k100d_soc_sum_update();
    if (getenv("FRN_LCD_LOG"))
        fprintf(stderr, "[disp] resize %ux%u sstr=%u dstr=%u step=%u,%u 0x%08x->0x%08x\n",
                dw, dh, sstr, dstr, hs, vs, src, dst);
}

/*
 * JPEG codec at 0x50030000 + DMA at 0x50060100 (shared Milbeaut core with K10D 0x40030000/0x40030f00):
 *   Phase 1: 0x50030001 bit 0 starts AnalyzeMarker (raises 0x5003000f |= 0x08, 0x50030402 |= 0x0080).
 *   Phase 2: 0x50030001 bit 1 resumes Decode via frn_jpg_decode (raises 0x5003000f |= 0x40, 0x50030402 |= 0x0080).
 *   Deferred 10 us so Phase 2 written inside the Phase 1 ISR is not wiped by the ISR's W1C on 0x50030402.
 */
static uint8_t k100d_jpg_core[0x500];
static uint8_t k100d_jpg_dma[0x30];
static uint8_t k100d_jpg_pend_cmd;
static int64_t k100d_jpg_due_ns;
static void k100d_jpg_poll(void)
{
    if (!k100d_jpg_pend_cmd || frn_clock_ns() < k100d_jpg_due_ns) return;
    uint8_t cmd = k100d_jpg_pend_cmd;
    k100d_jpg_pend_cmd = 0;
    FrnJpgState j = { k100d_host_sdram, k100d_sdram_size, true,
                      k100d_jpg_core, NULL, k100d_jpg_dma };
    if (cmd == 2) {
        int rc = frn_jpg_decode(&j);
        if (getenv("FRN_CAP_LOG"))
            fprintf(stderr, "[k100d-jpg] decode rc=%d core=%ux%u dma=%ux%u Y=0x%08x strm=0x%08x\n",
                    rc,
                    (k100d_jpg_core[9] << 8) | k100d_jpg_core[10],
                    (k100d_jpg_core[7] << 8) | k100d_jpg_core[8],
                    (k100d_jpg_dma[4] << 8) | k100d_jpg_dma[5],
                    (k100d_jpg_dma[6] << 8) | k100d_jpg_dma[7],
                    ((uint32_t)k100d_jpg_dma[0x10] << 24) | ((uint32_t)k100d_jpg_dma[0x11] << 16) |
                    ((uint32_t)k100d_jpg_dma[0x12] << 8) | k100d_jpg_dma[0x13],
                    ((uint32_t)k100d_jpg_dma[0x28] << 24) | ((uint32_t)k100d_jpg_dma[0x29] << 16) |
                    ((uint32_t)k100d_jpg_dma[0x2a] << 8) | k100d_jpg_dma[0x2b]);
        k100d_jpg_core[0x00f] |= (rc == 0) ? 0x40u : 0x20u;
        k100d_jpg_core[0x403] |= 0x80u;
    } else if (cmd == 1) {
        int rc = frn_jpg_analyze(&j);
        if (getenv("FRN_CAP_LOG"))
            fprintf(stderr, "[k100d-jpg] analyze rc=%d -> %ux%u fmt=%u strm=0x%08x lim=%u*512\n",
                    rc,
                    (k100d_jpg_core[9] << 8) | k100d_jpg_core[10],
                    (k100d_jpg_core[7] << 8) | k100d_jpg_core[8],
                    k100d_jpg_core[0] & 7u,
                    ((uint32_t)k100d_jpg_dma[0x28] << 24) | ((uint32_t)k100d_jpg_dma[0x29] << 16) |
                    ((uint32_t)k100d_jpg_dma[0x2a] << 8) | k100d_jpg_dma[0x2b],
                    (k100d_jpg_dma[0x24] << 8) | k100d_jpg_dma[0x25]);
        k100d_jpg_core[0x00f] |= (rc == 0) ? 0x08u : 0x20u;
        k100d_jpg_core[0x403] |= 0x80u;
    } else if (cmd == 3) {
        int rc = frn_jpg_encode(&j);
        uint32_t sz = ((uint32_t)k100d_jpg_core[0x00b] << 16) |
                      ((uint32_t)k100d_jpg_core[0x00c] << 8) | k100d_jpg_core[0x00d];
        uint32_t secs = (sz + 511u) >> 9;
        if (secs > 0xffffu) secs = 0xffffu;
        k100d_jpg_dma[0x26] = (uint8_t)(secs >> 8);
        k100d_jpg_dma[0x27] = (uint8_t)(secs & 0xffu);
        if (getenv("FRN_CAP_LOG"))
            fprintf(stderr, "[k100d-jpg] encode rc=%d %ux%u (dma %ux%u) Y=0x%08x -> strm=0x%08x %u bytes\n",
                    rc,
                    (k100d_jpg_core[9] << 8) | k100d_jpg_core[10],
                    (k100d_jpg_core[7] << 8) | k100d_jpg_core[8],
                    (k100d_jpg_dma[4] << 8) | k100d_jpg_dma[5],
                    (k100d_jpg_dma[6] << 8) | k100d_jpg_dma[7],
                    ((uint32_t)k100d_jpg_dma[0x10] << 24) | ((uint32_t)k100d_jpg_dma[0x11] << 16) |
                    ((uint32_t)k100d_jpg_dma[0x12] << 8) | k100d_jpg_dma[0x13],
                    ((uint32_t)k100d_jpg_dma[0x28] << 24) | ((uint32_t)k100d_jpg_dma[0x29] << 16) |
                    ((uint32_t)k100d_jpg_dma[0x2a] << 8) | k100d_jpg_dma[0x2b], sz);
        if (rc == 0 || rc == 1) {
            /* Stream-limit overflow (rc==1) still raises 0x50030403 bit 7; firmware compares 0x50060126 vs limit (0x10135016). */
            k100d_jpg_core[0x00f] |= 0x40u;
            k100d_jpg_core[0x403] |= 0x80u;
        } else {
            k100d_jpg_core[0x00f] |= 0x20u;
            k100d_jpg_core[0x403] |= 0x80u;
        }
    }
    k100d_soc_sum_update();
}
static inline bool k100d_jpg_irq(void)
{
    uint16_t r402 = ((uint16_t)k100d_jpg_core[0x402] << 8) | k100d_jpg_core[0x403];
    return (((r402 >> 8) & r402 & 0xbc) != 0);
}
static void k100d_soc_sum_update(void)
{
    bool sro_irq = ((ccd_sro_ist & ~ccd_sro_ien & 0x07ffu) != 0);
    bool b2y_irq = ((b2y_ist & ~b2y_ien & 0x8000u) != 0);
    k100d_soc_sum = ((dc_ist & dc_ien) ? 0x0010u : 0u) | (k100d_jpg_irq() ? 0x0020u : 0u) |
                    (b2y_irq ? 0x0080u : 0u) | (sro_irq ? 0x0100u : 0u);
    k100d_poll_flags_update();
}
static void k100d_tick(CPUFRNState *env)
{
    if (unlikely(k10d_usb_active)) k100d_usb_tick();
}

/*
 * Display frame interrupt. The display controller's interrupt enable (+0x10) and status (+0x12, write 1 to
 * clear) registers: while enable bit 0x400 is set, status bit 0x400 rises once per frame. The SoC's interrupt
 * summary at 0x70000012 shows it as bit 0x10, and the summary drives vector 18 (the firmware's dispatcher sends
 * its source code 0x113 = vector 18 to the summary demux 0x10111022, which posts event 0x9020; the display
 * driver then wakes the UI task). Frame rate 60 Hz on the emulated clock -- an assumption, not measured.
 * Status bit 0x0004 is the fill engine's job done (k100d_fill), with its own enable bit 0x0004; it does not depend
 * on the display being on (shooting mode turns the rear display off and still waits for fills, 0x1012cd84).
 */
#define K100D_FRAME_NS 16666667LL
static int64_t dc_next_frame, dc_next_frame_tick = INT64_MAX;

static uint16_t dc_out;
static inline void k100d_display_frames(void)
{
    if (!(dc_ien & 0x400)) { dc_next_frame = 0; dc_next_frame_tick = INT64_MAX; return; }
    if (likely(frn_clock_ticks() < dc_next_frame_tick)) return;
    int64_t now = frn_clock_ns();
    if (!dc_next_frame) {
        dc_next_frame = now + K100D_FRAME_NS;
        dc_next_frame_tick = frn_clock_tick_of_ns(dc_next_frame);
    }
    if (now >= dc_next_frame) {
        dc_ist |= 0x400;
        k100d_soc_sum_update();
        dc_next_frame += K100D_FRAME_NS;
        if (dc_next_frame <= now) dc_next_frame = now + K100D_FRAME_NS;
        dc_next_frame_tick = frn_clock_tick_of_ns(dc_next_frame);
    }
}
static void k100d_ccd_fill_field(uint32_t addr)
{
    unsigned h_half = k100d_reg(0x5006004cu, 2);
    unsigned w = k100d_reg(0x5006004eu, 2);
    unsigned stride = k100d_reg(0x50060050u, 2);
    if (!w || !h_half || !stride || w > 8192u || h_half > 4096u) return;
    unsigned parity = 0;
    if (ccd_field0_addr && addr == ccd_field0_addr + stride) {
        parity = 1;
    } else {
        ccd_field0_addr = addr;
        /* If the mechanical 1st curtain did not open since the previous CCD frame (e.g. Bulb /
         * Long-Exposure NR dark frame), read out a synthetic zero-level dark frame instead of
         * repeating the light scene. */
        ccd_frame_dark = (frn_mcu_env != NULL) && !k100d_shutter_consume_exposed();
    }
    unsigned h_full = h_half * 2u;
    bool pack12 = (stride == (w * 3u) / 2u);
    unsigned row_bytes = pack12 ? stride : w * 2u;
    uint32_t m = k100d_sdram_size - 1u;
    uint16_t *row = g_malloc((size_t)w * sizeof(uint16_t));
    for (unsigned r = 0; r < h_half; r++) {
        unsigned y = r * 2u + parity;
        uint32_t row_off = (addr + r * stride * 2u) & m;
        if (row_off + row_bytes > k100d_sdram_size) continue;
        if (ccd_frame_dark) {
            memset(row, 0, (size_t)w * sizeof(uint16_t));
        } else {
            frn_sraw_row_u16(y, w, h_full, row);
        }
        uint8_t *dst = k100d_host_sdram + row_off;
        if (pack12) {
            for (unsigned x = 0; x + 1u < w; x += 2u) {
                uint16_t p0 = row[x] & 0x0fffu, p1 = row[x + 1u] & 0x0fffu;
                unsigned o = (x >> 1) * 3u;
                dst[o]      = (uint8_t)(p0 >> 4);
                dst[o + 1u] = (uint8_t)(((p0 & 0x0fu) << 4) | (p1 >> 8));
                dst[o + 2u] = (uint8_t)(p1 & 0xffu);
            }
        } else {
            for (unsigned x = 0; x < w; x++) {
                dst[x * 2u] = (uint8_t)(row[x] >> 8);
                dst[x * 2u + 1u] = (uint8_t)(row[x] & 0xffu);
            }
        }
    }
    g_free(row);
    if (getenv("FRN_CAP_LOG"))
        fprintf(stderr, "[k100d-cap] CCD field %u -> 0x%08x (%ux%u stride=%u %s%s)\n",
                parity, addr, w, h_half, stride, pack12 ? "p12" : "u16",
                ccd_frame_dark ? " dark" : "");
}

/*
 * 2D RAW / arithmetic-blend engine at 0x500601c0 (drivers 0x101ff634 / 0x101ff72c / 0x101ff80e):
 *   +0x1c2 width, +0x1c4 height, +0x1c6 sub clamp, +0x1c8 srcA, +0x1cc srcB, +0x1d0 dst, +0x1d4 wA<<8|wB.
 *   mode 0x00 (ctrl & 0xff == 0, RAW/PEF capture 0x1012ca94 / 0x1012d342):
 *     unpacks 12-bit BE packed RAW (srcA) into 16-bit BE unpacked RAW (dst) for B2Y preview development.
 *   mode 0xa1 (Long-Exposure NR dark-frame sub 0x101ff634 via 0x1012cad2, 16-bit BE unpacked RAW):
 *     clamp(srcA - srcB, 0, clip) per 16-bit BE pixel (clip = +0x1c6, 0x0fff; dst may alias srcA).
 *   mode 0x01 (Long-Exposure NR dark-frame sub 0x101ff634 via 0x1012cae2, 12-bit BE packed -> 16-bit BE):
 *     unpacks 12-bit BE packed srcA and srcB, writes clamp(srcA - srcB, 0, clip) as 16-bit BE u16 to dst.
 *   modes 0xf9..0xfb (ctrl & 0xfc == 0xf8, Digital Filters 0x1020b520..0x1020d8fc):
 *     8-bit unsigned per-pixel ops (dst may alias srcA or srcB):
 *       0xf9 (op 1 SUB, Color negative tint):  clamp(srcA - srcB, 0, clip) (clip = +0x1c6, 0x00ff -> 255)
 *       0xfa (op 2 ADD, Color/Brightness):     clamp(srcA + srcB, 0, 255)
 *       0xfb (op 3 BLEND, Soft/Brightness):    clamp((srcA * wA + srcB * wB) >> 7, 0, 255)
 */
static void k100d_raw_dma_exec(void)
{
    unsigned w = k100d_reg(0x500601c2u, 2), h = k100d_reg(0x500601c4u, 2);
    uint32_t src = k100d_reg(0x500601c8u, 4), srcb = k100d_reg(0x500601ccu, 4);
    uint32_t dst = k100d_reg(0x500601d0u, 4);
    uint8_t mode = (uint8_t)(raw_dma_ctrl & 0x00ffu);
    uint32_t m = k100d_sdram_size - 1u;
    if (mode == 0x00u && w && h && w <= 8192u && h <= 8192u) {
        unsigned sstr = (w * 3u) / 2u, dstr = w * 2u;
        for (unsigned y = 0; y < h; y++) {
            uint32_t so = (src + y * sstr) & m, doff = (dst + y * dstr) & m;
            if (so + sstr > k100d_sdram_size || doff + dstr > k100d_sdram_size) continue;
            const uint8_t *sp = k100d_host_sdram + so;
            uint8_t *dp = k100d_host_sdram + doff;
            for (unsigned x = 0; x + 1u < w; x += 2u) {
                unsigned o = (x >> 1) * 3u;
                uint16_t p0 = (uint16_t)(((uint16_t)sp[o] << 4) | (sp[o + 1u] >> 4));
                uint16_t p1 = (uint16_t)(((uint16_t)(sp[o + 1u] & 0x0fu) << 8) | sp[o + 2u]);
                dp[x * 2u]      = (uint8_t)(p0 >> 8);
                dp[x * 2u + 1u] = (uint8_t)(p0 & 0xffu);
                dp[x * 2u + 2u] = (uint8_t)(p1 >> 8);
                dp[x * 2u + 3u] = (uint8_t)(p1 & 0xffu);
            }
        }
    } else if (mode == 0xa1u && w && h && w <= 8192u && h <= 8192u) {
        unsigned clip = k100d_reg(0x500601c6u, 2);
        if (!clip) clip = 0x0fffu;
        unsigned str = w * 2u;
        for (unsigned y = 0; y < h; y++) {
            uint32_t ao = (src + y * str) & m, bo = (srcb + y * str) & m, doff = (dst + y * str) & m;
            if (ao + str > k100d_sdram_size || bo + str > k100d_sdram_size ||
                doff + str > k100d_sdram_size) continue;
            const uint8_t *ap = k100d_host_sdram + ao, *bp = k100d_host_sdram + bo;
            uint8_t *dp = k100d_host_sdram + doff;
            for (unsigned x = 0; x < w; x++) {
                int a = ((int)ap[x * 2u] << 8) | ap[x * 2u + 1u];
                int b = ((int)bp[x * 2u] << 8) | bp[x * 2u + 1u];
                int v = a - b;
                if (v < 0) v = 0;
                if (v > (int)clip) v = (int)clip;
                dp[x * 2u]      = (uint8_t)(v >> 8);
                dp[x * 2u + 1u] = (uint8_t)(v & 0xffu);
            }
        }
    } else if (mode == 0x01u && w && h && w <= 8192u && h <= 8192u) {
        unsigned clip = k100d_reg(0x500601c6u, 2);
        if (!clip || clip > 0x0fffu) clip = 0x0fffu;
        unsigned sstr = (w * 3u) / 2u, dstr = w * 2u;
        for (unsigned y = 0; y < h; y++) {
            uint32_t ao = (src + y * sstr) & m, bo = (srcb + y * sstr) & m, doff = (dst + y * dstr) & m;
            if (ao + sstr > k100d_sdram_size || bo + sstr > k100d_sdram_size ||
                doff + dstr > k100d_sdram_size) continue;
            const uint8_t *ap = k100d_host_sdram + ao, *bp = k100d_host_sdram + bo;
            uint8_t *dp = k100d_host_sdram + doff;
            for (unsigned x = 0; x + 1u < w; x += 2u) {
                unsigned o = (x >> 1) * 3u;
                int a0 = ((int)ap[o] << 4) | (ap[o + 1u] >> 4);
                int a1 = ((int)(ap[o + 1u] & 0x0fu) << 8) | ap[o + 2u];
                int b0 = ((int)bp[o] << 4) | (bp[o + 1u] >> 4);
                int b1 = ((int)(bp[o + 1u] & 0x0fu) << 8) | bp[o + 2u];
                int v0 = a0 - b0, v1 = a1 - b1;
                if (v0 < 0) v0 = 0;
                if (v0 > (int)clip) v0 = (int)clip;
                if (v1 < 0) v1 = 0;
                if (v1 > (int)clip) v1 = (int)clip;
                dp[x * 2u]      = (uint8_t)(v0 >> 8);
                dp[x * 2u + 1u] = (uint8_t)(v0 & 0xffu);
                dp[x * 2u + 2u] = (uint8_t)(v1 >> 8);
                dp[x * 2u + 3u] = (uint8_t)(v1 & 0xffu);
            }
        }
    } else if ((mode & 0xfcu) == 0xf8u && (mode & 3u) != 0u && w && h && w <= 8192u && h <= 8192u) {
        unsigned op = mode & 3u;
        unsigned clip = k100d_reg(0x500601c6u, 2);
        if (!clip || clip > 255u) clip = 255u;
        unsigned w16 = k100d_reg(0x500601d4u, 2);
        int wa = (int)(w16 >> 8), wb = (int)(w16 & 0xffu);
        uint64_t n = (uint64_t)w * (uint64_t)h;
        for (uint64_t i = 0; i < n; i++) {
            int a = k100d_host_sdram[(src + i) & m];
            int b = k100d_host_sdram[(srcb + i) & m];
            int v;
            if (op == 1u) {
                v = a - b;
                if (v < 0) v = 0;
                if (v > (int)clip) v = (int)clip;
            } else if (op == 2u) {
                v = a + b;
                if (v > 255) v = 255;
            } else {
                v = (a * wa + b * wb) >> 7;
                if (v < 0) v = 0;
                if (v > 255) v = 255;
            }
            k100d_host_sdram[(dst + i) & m] = (uint8_t)v;
        }
    } else {
        static uint32_t warned_modes[8];
        if (!(warned_modes[mode >> 5] & (1u << (mode & 31u)))) {
            warned_modes[mode >> 5] |= 1u << (mode & 31u);
            fprintf(stderr, "[k100d] unmodelled 0x500601c0 mode 0x%04x (%ux%u, src=0x%08x srcb=0x%08x dst=0x%08x)\n",
                    raw_dma_ctrl, w, h, src, srcb, dst);
        }
    }
    if (getenv("FRN_CAP_LOG"))
        fprintf(stderr, "[k100d-cap] RAW DMA ctrl=0x%04x %ux%u 0x%08x/0x%08x -> 0x%08x\n",
                raw_dma_ctrl, w, h, src, srcb, dst);
}

static inline int k100d_sxt10(uint32_t v)
{
    v &= 0x3ffu;
    return (v & 0x200u) ? (int)(v | ~0x3ffu) : (int)v;
}

static void k100d_b2y_unpack_row(const PrimeB2y *p, uint32_t base, unsigned in_stride, unsigned in_w,
                                 int sy, unsigned out_w, uint16_t *dst)
{
    if (sy < 0) sy = 0;
    uint32_t m = k100d_sdram_size - 1u;
    uint32_t row_off = (base + (uint32_t)sy * in_stride) & m;
    for (unsigned i = 0; i < out_w + 4u; i++) {
        int sx = (int)i - 2;
        if (sx < 0) sx = 0;
        if ((unsigned)sx >= in_w) sx = (int)in_w - 1;
        uint32_t po = (row_off + (uint32_t)sx * 2u) & m;
        int v = ((int)k100d_host_sdram[po] << 8) | k100d_host_sdram[(po + 1u) & m];
        int site = ((sy & 1) << 1) | (sx & 1);
        v = (v * p->gain[site] + 128) >> 8;
        if (v < 0) v = 0;
        if (v > p->pre_clip[site]) v = p->pre_clip[site];
        dst[i] = (uint16_t)v;
    }
}

/*
 * Milbeaut M-3 B2Y Bayer -> planar YCbCr develop (core 0x50010000, DMA 0x500600c0..0x500600e0):
 *   input 12-bit unpacked BE Bayer at +0xd0 (width +0xc4, stride = in_w * 2),
 *   output Y/Cb/Cr at +0xd4/+0xd8/+0xdc (width +0xc6, height = (+0xc8 & 0x1fff)*64 + ((+0xc8 >> 13) & 3)*16,
 *   chroma mode from +0xc2[1:0]: 1 = 4:2:2, 0 = 4:2:0, 2 = 4:4:4).
 *   WB gains 0x5001002a..30 (R, B, Gr, Gb), 10-bit signed CCM 0x50010060..70 (/256), clip 0x50010082..86.
 *   Shares prime_b2y_develop_row() / prime_srgb_lut() from hw/frn/prime/prime_kernels.c.
 */
static void k100d_b2y_exec(void)
{
    unsigned in_w = k100d_reg(0x500600c4u, 2);
    unsigned out_w = k100d_reg(0x500600c6u, 2);
    unsigned r_c8 = k100d_reg(0x500600c8u, 2);
    unsigned out_h = (r_c8 & 0x1fffu) * 64u + ((r_c8 >> 13) & 3u) * 16u;
    uint32_t in_addr = k100d_reg(0x500600d0u, 4);
    uint32_t out_y = k100d_reg(0x500600d4u, 4);
    uint32_t out_cb = k100d_reg(0x500600d8u, 4);
    uint32_t out_cr = k100d_reg(0x500600dcu, 4);
    if (!in_w || !out_w || !out_h || in_w > 8192u || out_w > 8192u || out_h > 8192u) return;

    PrimeB2y p;
    memset(&p, 0, sizeof p);
    uint16_t gr = k100d_reg(0x5001002au, 2), gb = k100d_reg(0x5001002cu, 2);
    uint16_t ggr = k100d_reg(0x5001002eu, 2), ggb = k100d_reg(0x50010030u, 2);
    p.gain[0] = gr ? gr : 0x100;
    p.gain[1] = ggr ? ggr : 0x100;
    p.gain[2] = ggb ? ggb : 0x100;
    p.gain[3] = gb ? gb : 0x100;
    for (int i = 0; i < 4; i++) {
        uint16_t cl = k100d_reg(0x50010032u + i * 2u, 2) & 0x0fffu;
        p.pre_clip[i] = cl ? cl : 0x0fff;
    }
    int cc_sum = 0;
    for (int i = 0; i < 9; i++) {
        p.cc[i] = k100d_sxt10(k100d_reg(0x50010060u + i * 2u, 2));
        cc_sum += p.cc[i] < 0 ? -p.cc[i] : p.cc[i];
    }
    p.ccm_on = (cc_sum != 0);
    for (int i = 0; i < 3; i++) {
        uint16_t cl = k100d_reg(0x50010082u + i * 2u, 2) & 0x0fffu;
        p.rgb_clip[i] = cl ? cl : 0x0fff;
    }
    p.gamma_en = 1;
    p.gamma_r = p.gamma_g = p.gamma_b = prime_srgb_lut();
    p.ycbcr_en = 1;
    p.cbcr_xor = 1;
    static const int bt601[9] = { 77, 150, 29, -43, -85, 128, 128, -107, -21 };
    memcpy(p.yc, bt601, sizeof bt601);
    unsigned cfmt = k100d_reg(0x500600c2u, 2) & 3u;
    p.chroma_mode = (cfmt == 0u) ? 2 : (cfmt == 2u) ? 1 : 0;   /* 0=4:2:2, 1=4:4:4, 2=4:2:0 */

    unsigned in_stride = in_w * 2u;
    unsigned c_str = (p.chroma_mode == 1) ? out_w : (out_w >> 1);
    unsigned bw = out_w + 4u;
    uint16_t *win = g_malloc((size_t)5u * bw * sizeof(uint16_t));
    uint8_t *rcb = g_malloc(out_w), *rcr = g_malloc(out_w);
    uint8_t *cb_drop = g_malloc(c_str), *cr_drop = g_malloc(c_str);
    uint32_t m = k100d_sdram_size - 1u;

    for (int d = 0; d < 5; d++)
        k100d_b2y_unpack_row(&p, in_addr, in_stride, in_w, d - 2, out_w, win + (size_t)d * bw);
    for (unsigned y = 0; y < out_h; y++) {
        if (y > 0) {
            memmove(win, win + bw, (size_t)4u * bw * sizeof(uint16_t));
            k100d_b2y_unpack_row(&p, in_addr, in_stride, in_w, (int)y + 2, out_w, win + (size_t)4u * bw);
        }
        uint32_t yo = (out_y + y * out_w) & m;
        uint32_t cy = (p.chroma_mode == 2) ? (y >> 1) : y;
        uint32_t cbo = (out_cb + cy * c_str) & m;
        uint32_t cro = (out_cr + cy * c_str) & m;
        bool emit_c = (p.chroma_mode != 2) || ((y & 1u) == 0);
        uint8_t *py = (yo + out_w <= k100d_sdram_size) ? k100d_host_sdram + yo : NULL;
        uint8_t *pcb = (emit_c && cbo + c_str <= k100d_sdram_size) ? k100d_host_sdram + cbo : cb_drop;
        uint8_t *pcr = (emit_c && cro + c_str <= k100d_sdram_size) ? k100d_host_sdram + cro : cr_drop;
        if (py) prime_b2y_develop_row(&p, win, bw, 0, 0, y & 1u, out_w, py, pcb, pcr, rcb, rcr);
    }
    g_free(win); g_free(rcb); g_free(rcr); g_free(cb_drop); g_free(cr_drop);
    if (getenv("FRN_CAP_LOG"))
        fprintf(stderr, "[k100d-cap] B2Y develop %ux%u (in=%u fmt=%u wb=%x/%x/%x/%x) 0x%08x -> Y=0x%08x Cb=0x%08x Cr=0x%08x\n",
                out_w, out_h, in_w, p.chroma_mode, p.gain[0], p.gain[1], p.gain[2], p.gain[3],
                in_addr, out_y, out_cb, out_cr);
}

static void k100d_cap_poll(void)
{
    if (!ccd_vd_armed && !raw_dma_pend && !b2y_pend) return;   /* polled on every interrupt check: idle is the common case */
    int64_t now = frn_clock_ns();
    bool changed = false;
    if (ccd_vd_armed && now >= ccd_vd_due_ns) {
        if (ccd_dma_active) {
            k100d_ccd_fill_field(ccd_dma_active_addr);
            dc_ist |= 0x1800u;      /* in-flight field RAW DMA (0x1000) + stat DMA (0x0800) complete */
        }
        ccd_sro_ist |= 0x0010u;     /* CCD SRO VD (0x50000006 bit 4 -> 0x9001) */
        changed = true;
        ccd_tg_vd_irq = true;       /* same physical TG VD pulse drives External IRQ 0 (vec 16) */
        ccd_dma_active = (ccd_dma_ctrl & 0x4000u) != 0;
        ccd_dma_active_addr = ccd_dma_addr;
        if (ccd_dma_active) {
            ccd_vd_due_ns = now + 500000000LL;
            ccd_tg_vd_next_ns = ccd_vd_due_ns;
        } else {
            ccd_vd_armed = false;
            ccd_tg_vd_next_ns = now + 33000000LL;
        }
        ccd_tg_vd_next_tick = frn_clock_tick_of_ns(ccd_tg_vd_next_ns);
    }
    if (raw_dma_pend && now >= raw_dma_due_ns) {
        raw_dma_pend = false;
        k100d_raw_dma_exec();
        dc_ist |= 0x0002u;      /* 0x500601c0 2D RAW DMA complete */
        changed = true;
    }
    if (b2y_pend && now >= b2y_due_ns) {
        b2y_pend = false;
        k100d_b2y_exec();
        b2y_ist |= 0x8000u;
        dc_ist |= 0x00c0u;      /* B2Y DMA complete (0x0080 | 0x0040) */
        changed = true;
    }
    if (changed) k100d_soc_sum_update();
    else k100d_poll_flags_update();
}
static inline uint16_t k100d_irq_summary(void)
{
    if (unlikely(k100d_jpg_pend_cmd)) k100d_jpg_poll();   /* a deferred codec completion must not wait for the next register read */
    if (unlikely(ccd_vd_armed || raw_dma_pend || b2y_pend)) k100d_cap_poll();
    return k100d_soc_sum;
}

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
static inline void k100d_poll_flags_update(void)
{
    k100d_poll_flags = (k100d_soc_sum != 0) |
                       ((k100d_jpg_pend_cmd != 0) << 1) |
                       ((ccd_vd_armed != 0) << 2) |
                       ((raw_dma_pend != 0) << 3) |
                       ((b2y_pend != 0) << 4) |
                       ((ccd_tg_vd_irq || ccd_tg_vd_next_ns != 0) << 5);
    lk_enir_mask = (uint8_t)(0x01u | (lk_attn ? 0x40u : 0u) | (lk_ack_irq ? 0x20u : 0u));
}
static uint8_t lk_rx, lk_tx, lk_p3, lk_p4;
static bool lk_rdrf, lk_tx_full;
static struct { uint16_t csr, rlr; bool run; int64_t end_ns; } k100d_tmr[4];   /* 0x6c000060 + 6 * channel */
static struct { uint16_t csr, rlr; bool run; int64_t end_ns; } k100d_oc_tmr;   /* on-chip 0x58 TMRLR / 0x5e TMCSR (SD delay 0x101e4b66) */
static unsigned k100d_sd_led_cnt;
static uint8_t k100d_p9_prev;

/*
 * SDHCI host controller at 0x72000000 (standard big-endian SDHCI, backed by hw/frn/k10d_sd.c / FRN_SD):
 *   +0x00..+0x0f SDMA/blksz/blkcnt/arg/mode/cmd, +0x10..+0x1f R1/R2 responses, +0x20 32-bit buffer port,
 *   +0x24 present state (bits 16-19 card insert/stable/CD/WP, bit 11 buf-read-en, bit 10 buf-write-en),
 *   +0x2c clock (+0x2d bit 1 stable), +0x2f sw reset, +0x30/+0x32 normal/error int status (W1C),
 *   +0x40/+0x42 capabilities (24 MHz base clock, 3.3/3.0/1.8V).
 * The K100D SD driver polls +0x30/+0x24 directly (no SDHCI IRQ) and moves 512 B blocks with on-chip
 * FR60 DMAC ch 4 (0x220 DMACA4 / 0x224 DMACB4 / 0x1020 DMASA4 / 0x1024 DMADA4).
 */
static uint8_t sdhc[0x100];
static uint16_t sdhc_norm_st, sdhc_err_st;
static uint32_t sdhc_wr_words_left;

static uint64_t k100d_sdhc_read(void *opaque, hwaddr off, unsigned size)
{
    if (off == 0x20 && size == 4) {
        uint32_t dv;
        if (k10d_sd_data_read32(&dv)) {
            if (!k10d_sd_read_ready()) sdhc_norm_st |= 0x0002u;
            return dv;
        }
    }
    if (off <= 0x27 && off + size > 0x24) {
        sdhc[0x24] = 0x01;
        sdhc[0x25] = k10d_sd_present() ? (k10d_sd_write_protected() ? 0x07u : 0x0fu) : 0x00u;
        sdhc[0x26] = (k10d_sd_read_ready() ? 0x08u : 0u) | (k10d_sd_write_ready() ? 0x04u : 0u);
        sdhc[0x27] = 0x00;
    }
    if (off <= 0x31 && off + size > 0x30) {
        uint16_t st = (sdhc_norm_st & 0x01ffu) | (k10d_sd_read_ready() ? 0x0020u : 0u) |
                      (k10d_sd_write_ready() ? 0x0010u : 0u) | ((sdhc_err_st & 0x01ffu) ? 0x8000u : 0u);
        sdhc[0x30] = st >> 8;
        sdhc[0x31] = st & 0xff;
    }
    if (off <= 0x33 && off + size > 0x32) {
        uint16_t es = sdhc_err_st & 0x01ffu;
        sdhc[0x32] = es >> 8;
        sdhc[0x33] = es & 0xff;
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | sdhc[(off + i) & 0xff];
    return v;
}

static void k100d_sdhc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off == 0x20 && size == 4 && k10d_sd_data_write32((uint32_t)val)) {
        if (sdhc_wr_words_left > 0 && --sdhc_wr_words_left == 0) {
            if (k10d_sd_write_ready()) {
                uint8_t r[16];
                k10d_sd_command(0x0c00u, 0, r, 0);   /* SDHCI Auto-CMD12 / block-count end */
            }
            sdhc[0x06] = sdhc[0x07] = 0;
            sdhc_norm_st |= 0x0002u;
        } else if (!k10d_sd_write_ready()) {
            sdhc_norm_st |= 0x0002u;
        }
        return;
    }
    if (off == 0x30 && size == 2) {
        sdhc_norm_st &= ~(uint16_t)(val & 0x81ffu);
        sdhc[0x30] = sdhc_norm_st >> 8;
        sdhc[0x31] = sdhc_norm_st & 0xff;
        return;
    }
    if (off == 0x32 && size == 2) {
        sdhc_err_st &= ~(uint16_t)(val & 0x01ffu);
        sdhc[0x32] = sdhc_err_st >> 8;
        sdhc[0x33] = sdhc_err_st & 0xff;
        return;
    }
    for (unsigned i = 0; i < size; i++) sdhc[(off + size - 1 - i) & 0xff] = (val >> (8 * i)) & 0xff;
    if (off <= 0x2f && off + size > 0x2f) {
        uint8_t rst = sdhc[0x2f];
        if (rst & 0x01u) { sdhc_norm_st = 0; sdhc_err_st = 0; memset(&sdhc[0x34], 0, 8); }
        if (rst & 0x02u) sdhc_err_st &= ~0x000fu;
        if (rst & 0x04u) sdhc_err_st &= ~0x0070u;
        sdhc[0x2f] = 0;
    }
    sdhc[0x2d] |= 0x02;   /* internal clock stable */
    if (off <= 0x0e && off + size > 0x0e) {
        uint16_t cmd = ((uint16_t)sdhc[0x0e] << 8) | sdhc[0x0f];
        uint32_t arg = ((uint32_t)sdhc[0x08] << 24) | ((uint32_t)sdhc[0x09] << 16) |
                       ((uint32_t)sdhc[0x0a] << 8) | sdhc[0x0b];
        uint32_t blksz = (((uint32_t)sdhc[0x04] << 8) | sdhc[0x05]) & 0xfffu;
        k10d_sd_dbg_regs[0] = ((uint32_t)sdhc[0] << 24) | ((uint32_t)sdhc[1] << 16) |
                              ((uint32_t)sdhc[2] << 8) | sdhc[3];
        k10d_sd_dbg_regs[1] = ((uint32_t)sdhc[0x0c] << 8) | sdhc[0x0d];
        k10d_sd_dbg_regs[2] = ((uint32_t)sdhc[0x06] << 8) | sdhc[0x07];
        int sd_r = k10d_sd_command(cmd, arg, &sdhc[0x10], blksz);
        sdhc_wr_words_left = 0;
        if (sd_r <= 0) {
            sdhc_err_st |= 0x0001u;   /* CMD_TIMEOUT (no card or dead card) */
        } else {
            uint8_t cidx = (uint8_t)(cmd >> 8);
            if (cidx == 24) sdhc_wr_words_left = blksz / 4u;
            else if (cidx == 25) {
                uint32_t cnt = ((uint32_t)sdhc[0x06] << 8) | sdhc[0x07];
                sdhc_wr_words_left = (cnt ? cnt : 1u) * (blksz / 4u);
            }
            sdhc_norm_st |= 0x0001u;  /* Command Complete */
            if ((cmd & 0x03u) == 0x03u || ((cmd & 0x20u) && !k10d_sd_read_ready() && !k10d_sd_write_ready()))
                sdhc_norm_st |= 0x0002u;  /* Transfer Complete (R1b busy done or zero-pending data) */
        }
    }
}

static const MemoryRegionOps k100d_sdhc_ops = {
    .read = k100d_sdhc_read,
    .write = k100d_sdhc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static void k100d_link_lines(void)
{
    if (!frn_mcu_env) return;
    k10d_companion_link_main_write((uint8_t)((((lk_p3 >> 4) & 1u) << 6) | (((lk_p3 >> 3) & 1u) << 5) |
                                             (((lk_p3 >> 5) & 1u) << 7)));
}

/* board interrupt sources: 0 = SoC interrupt summary (vec 18), 1 = companion busy PA6 (vec 22 / dev 0xb6),
 * 2 = companion ack PA7 (vec 21 / dev 0xb5), 3 = USB HDC (vec 19 / ext IRQ3), 4 = CCD TG VD (vec 16 / ext IRQ0) */
static uint16_t k100d_usb_imask = 0xffffu;
static const uint8_t k100d_irq_vec[5] = { 18, 22, 21, 19, 16 };
static const char *const k100d_irq_name[5] = { "soc-summary", "companion-busy", "companion-ack", "usb", "ccd-tg-vd" };
static uint32_t __attribute__((noinline)) k100d_irq_poll_slow(CPUFRNState *env)
{
    k100d_display_frames();   /* (the JPEG codec's deferred completion is polled in k100d_irq_summary below) */
    bool lk_chg = false;
    if (!lk_attn && frn_mcu_env && k10d_companion_link_irq31()) { lk_attn = 1; lk_chg = true; }
    if (!lk_ack_irq && frn_mcu_env && k10d_companion_link_irq30()) { lk_ack_irq = 1; lk_chg = true; }
    uint8_t enir = k100d_host_low[0x41];   /* ENIR, in the on-chip RAM block: read directly, not through the MMU */
    uint16_t sum = k100d_irq_summary();
    /* Free-running CCD Timing Generator VD pulse (~30 Hz / 33 ms field period) while TG VD IRQ is enabled
     * (ENIR bit 0 -> vec 16 -> 0x101035a6 -> 0x115 -> 0x9040 -> 0x1012b2c2 sets wait flag r8+0xe338 bit 0
     * and increments VD counter r8+0x4ea28). Synchronized with ccd_vd_due_ns during active CCD DMA readout. */
    if (enir & 0x01u) {
        if (!ccd_vd_armed && unlikely(!ccd_tg_vd_next_tick || frn_clock_ticks() >= ccd_tg_vd_next_tick)) {
            int64_t now = frn_clock_ns();
            if (!ccd_tg_vd_next_ns) {
                ccd_tg_vd_next_ns = now + 33000000LL;
                ccd_tg_vd_next_tick = frn_clock_tick_of_ns(ccd_tg_vd_next_ns);
                lk_chg = true;
            } else if (now >= ccd_tg_vd_next_ns) {
                ccd_tg_vd_irq = true;
                ccd_tg_vd_next_ns = now + 33000000LL;
                ccd_tg_vd_next_tick = frn_clock_tick_of_ns(ccd_tg_vd_next_ns);
                lk_chg = true;
            }
        }
    } else if (ccd_tg_vd_irq || ccd_tg_vd_next_ns) {
        ccd_tg_vd_irq = false;
        ccd_tg_vd_next_ns = 0;
        ccd_tg_vd_next_tick = 0;
        lk_chg = true;
    }
    if (lk_chg) k100d_poll_flags_update();
    return (sum ? 1u : 0) |
           ((lk_attn && (enir & 0x40u)) ? 2u : 0) |
           ((lk_ack_irq && (enir & 0x20u)) ? 4u : 0) |
           (((enir & 0x08u) && !(k100d_usb_imask & 1u) && k10d_usb_active && k100d_usb_irq()) ? 8u : 0) |
           ((ccd_tg_vd_irq && (enir & 0x01u)) ? 16u : 0);
}
static uint32_t k100d_irq_poll(CPUFRNState *env, int lean)
{
    /* Leaf fast path (no stack frame / callee-saved spills): when no cached IRQ/deferred work is active,
     * no display frame deadline is due, no latched companion line is unmasked in ENIR (nor TG VD enabled),
     * no new companion edge arrived, and USB is inactive, the result is 0 with zero side effects. */
    if (unlikely(k100d_poll_flags ||
                 frn_clock_ticks() >= dc_next_frame_tick ||
                 (k100d_host_low[0x41] & lk_enir_mask) ||
                 (!lk_attn && k10d_lk_irq31) ||
                 (!lk_ack_irq && k10d_lk_irq30) ||
                 k10d_usb_active)) {
        return k100d_irq_poll_slow(env);
    }
    return 0;
}
static void k100d_irq_taken(CPUFRNState *env, int src)
{
    if (src == 1) lk_attn = 0;
    if (src == 2) lk_ack_irq = 0;
    if (src == 4) ccd_tg_vd_irq = false;
    k100d_poll_flags_update();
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
    if (a >= 0x50030000u && a + (uint32_t)size <= 0x50030500u) {
        uint32_t r = 0, off = a - 0x50030000u;
        for (int i = 0; i < size; i++) r = (r << 8) | k100d_jpg_core[off + i];
        *v = r;
        return true;
    }
    if (a >= 0x50060100u && a + (uint32_t)size <= 0x50060130u) {
        uint32_t r = 0, off = a - 0x50060100u;
        for (int i = 0; i < size; i++) r = (r << 8) | k100d_jpg_dma[off + i];
        *v = r;
        return true;
    }
    if (a == 0x50000006u && size == 2) { *v = (ccd_sro_cfg & 0xf800u) | (ccd_sro_ist & 0x07ffu); return true; }
    if (a == 0x50000008u && size == 2) { *v = ccd_sro_ien; return true; }
    if (a == 0x50010000u && size == 2) { *v = b2y_ctrl; return true; }
    if (a == 0x50010008u && size == 2) { *v = b2y_ist; return true; }
    if (a == 0x5001000au && size == 2) { *v = b2y_ien; return true; }
    if (a == 0x50060040u && size == 2) { *v = ccd_dma_ctrl; return true; }
    if (a == 0x500600c0u && size == 2) { *v = b2y_dma_ctrl; return true; }
    if (a == 0x500601c0u && size == 2) { *v = raw_dma_ctrl; return true; }
    if (a == 0x50020000u && size == 2) { *v = k100d_reg(0x50020000u, 2) & ~0x0008u; return true; }
    if (a == 0x50060080u && size == 2) { *v = dc_out; return true; }
    if (a == 0x70000103u && size == 1 && frn_mcu_env) {                    /* port 3: bit 0 = PA7 ack, bit 1 = PA6 busy */
        *v = (cpu_ldub_data(e, a) & ~0x03u) | (k10d_companion_link_lines(0) & 0x03u);
        return true;
    }
    if (a == 0x50060010u && size == 2) { *v = dc_ien; return true; }        /* display interrupt enable */
    if (a == 0x50060180u && size == 2) { *v = k100d_reg(a, 2) & ~0x4000u; return true; }   /* fill: done at once */
    if (a == 0x50060012u && size == 2) { *v = dc_ist; return true; }        /* display interrupt status */
    if (a == 0x70000012u && size == 2) { *v = k100d_irq_summary(); return true; }   /* SoC interrupt summary */
    if (a == 0x70000014u && size == 2) { *v = k100d_usb_imask; return true; }       /* USB/ext IRQ mask (active-low) */
    if (a == 0x70000016u && size == 2) { *v = k100d_usb_irq() ? 1u : 0u; return true; } /* USB IRQ pending (bit 0) */
    if (size == 1 && a == 0x60u) {           /* serial ch0 (dev 0xcc, AFE/TG init 0x101468dc): instant ready */
        *v = (cpu_ldub_data(e, a) & 0x07u) | 0x18u;
        return true;
    }
    if (size == 1 && a == 0x40u) {           /* FR60 EIRR (0x40): pending external IRQ flags (write-0-to-clear) */
        if (!lk_attn && frn_mcu_env && k10d_companion_link_irq31()) { lk_attn = 1; k100d_poll_flags_update(); }
        if (!lk_ack_irq && frn_mcu_env && k10d_companion_link_irq30()) { lk_ack_irq = 1; k100d_poll_flags_update(); }
        *v = (ccd_tg_vd_irq ? 0x01u : 0u) | (k100d_usb_irq() ? 0x08u : 0u) |
             (lk_ack_irq ? 0x20u : 0u) | (lk_attn ? 0x40u : 0u);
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
    if (size == 2 && a == 0x5eu) {           /* on-chip 16-bit reload timer TMCSR (SD delay 0x101e4b66) */
        if (k100d_oc_tmr.run && frn_clock_ns() >= k100d_oc_tmr.end_ns) {
            k100d_oc_tmr.csr |= 0x0004u;
            if (!(k100d_oc_tmr.csr & 0x0010u)) k100d_oc_tmr.run = false;
        }
        *v = k100d_oc_tmr.csr;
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
    if (a == 0x7000010cu && size == 1) {
        /*
         * Bit 6: USB cable detect, active-low (0 = cable connected).
         * Bit 2: gates debug/MODSET entry at 0x101c3b9e alongside debug_flag_reader_0x08.
         * Polarity from FWDC156B.BIN: 0x101b14ac reads 0x7000010c and stores (~val & 0x44) into cur;
         * 0x101b172c -> 0x101b1686(0x04) -> 0x101b15f6 returns ((cur ^ 0x04) & 0x04) != 0, which
         * simplifies to (0x7000010c & 0x04) != 0. Leaving bit 2 = 0 keeps normal boot.
         */
        uint8_t b = cpu_ldub_data(e, a);
        *v = k100d_usb_connected() ? (b & ~0x40u) : (b | 0x40u);
        return true;
    }
    return false;
}
static void k100d_bus_write(CPUFRNState *e, uint32_t a, int size, uint32_t v, int phase)
{
    if (size == 1 && a == 0x40u && phase == FRN_BUS_AFTER_STORE) {
        /*
         * FR60 EIRR (0x40): writing 0 to bit n clears pending external IRQ n.
         * The firmware clears bit 5 via andb #0xdf, @0x40 (0x1010c6c6/0x1010c722) before enabling ENIR bit 5
         * when entering WAIT HS / Digital Preview (0x101a155a); without this, a stale PA7 pulse latched during
         * capture fires vec 21 -> 0x110 -> 0x8801 -> 0x1013ecb6 and immediately tears down Digital Preview.
         */
        if (!(v & 0x01u)) ccd_tg_vd_irq = false;
        if (!(v & 0x20u)) {
            lk_ack_irq = 0;
            if (frn_mcu_env) (void)k10d_companion_link_irq30();
        }
        if (!(v & 0x40u)) lk_attn = 0;
        k100d_poll_flags_update();
    }
    if (size == 2 && a == 0x58u && phase == FRN_BUS_AFTER_STORE) k100d_oc_tmr.rlr = (uint16_t)v;
    if (size == 2 && a == 0x5eu && phase == FRN_BUS_AFTER_STORE) {
        uint16_t w = (uint16_t)v;
        if (!(w & 0x0004u)) k100d_oc_tmr.csr &= ~0x0004u;
        k100d_oc_tmr.csr = (k100d_oc_tmr.csr & 0x0004u) | (w & ~0x0005u);
        if ((w & 0x0003u) == 0x0003u) {
            k100d_oc_tmr.csr &= ~0x0004u;
            k100d_oc_tmr.run = true;
            k100d_oc_tmr.end_ns = frn_clock_ns() + ((int64_t)k100d_oc_tmr.rlr + 1) * 1000LL;
        } else if (!(w & 0x0002u)) {
            k100d_oc_tmr.run = false;
        } else if (k100d_oc_tmr.run && (k100d_oc_tmr.csr & 0x0010u) && !(w & 0x0004u)) {
            k100d_oc_tmr.end_ns = frn_clock_ns() + ((int64_t)k100d_oc_tmr.rlr + 1) * 1000LL;
        }
    }
    if (size == 2 && a == 0x70000014u && phase == FRN_BUS_AFTER_STORE) k100d_usb_imask = (uint16_t)v;
    if (size == 4 && a >= 0x200u && a < 0x240u && (a & 7u) == 0 &&
        phase == FRN_BUS_BEFORE_STORE && (v & 0x80000000u)) {
        /* FR60 on-chip DMAC channels 0..7 (sw-trig 0xa0000000: ch0 AWB, ch4 SD; hw-trig 0x80000000: ch2/ch3 USB) */
        uint32_t ch = (a - 0x200u) >> 3;
        uint32_t dmacb = cpu_ldl_be_data(e, 0x204u + ch * 8u);
        uint32_t src = cpu_ldl_be_data(e, 0x1000u + ch * 8u), dst = cpu_ldl_be_data(e, 0x1004u + ch * 8u);
        bool sw_trig = (v & 0x20000000u) != 0;
        bool usb_out = k10d_usb_active && ch == 2u && src == 0x730000c4u;
        bool usb_in  = k10d_usb_active && ch == 3u && dst == 0x73000088u;
        if (usb_out) {
            k100d_usb_dma_out_arm(dst);
            cpu_stl_be_data(e, 0x204u + ch * 8u, (dmacb & ~0x00070000u) | 0x00030000u);
        } else if (sw_trig || usb_in) {
            uint32_t tc = v & 0xffffu; if (!tc) tc = 0x10000u;
            uint32_t bc = (v >> 16) & 0xfu; if (!bc) bc = 1u;
            uint32_t cnt = tc * bc;
            uint32_t tw = (dmacb >> 26) & 3u;
            uint32_t step = (tw == 2u) ? 4u : (tw == 1u) ? 2u : 1u;
            bool sfix = !(dmacb & 0x0400u);   /* bit 10 = source increment enable (0x18000400 SD wr, 0x18000404 memcpy) */
            bool dfix = !(dmacb & 0x0004u);   /* bit 2  = dest increment enable   (0x18000004 SD rd, 0x18000404 memcpy) */
            for (uint32_t i = 0; i < cnt; i++) {
                uint32_t sa = sfix ? src : src + i * step;
                uint32_t da = dfix ? dst : dst + i * step;
                if (step == 4u) frn_hw_st32(e, da, frn_hw_ld32(e, sa));
                else if (step == 2u) cpu_stw_be_data(e, da, cpu_lduw_be_data(e, sa));
                else cpu_stb_data(e, da, cpu_ldub_data(e, sa));
            }
            cpu_stl_be_data(e, 0x204u + ch * 8u, (dmacb & ~0x00070000u) | 0x00030000u);
        }
    }
    if (size == 1 && a == 0x70000109u && phase == FRN_BUS_AFTER_STORE) {
        if ((v & 0x20u) && !(k100d_p9_prev & 0x20u)) k100d_sd_led_cnt++;
        k100d_p9_prev = (uint8_t)v;
    }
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
    /* each store once: 32-bit stores reach bus_write only before the store, 8/16-bit ones after it (board.h) */
    if (a >= 0x50060000u && a < 0x50070000u && phase == (size == 4 ? FRN_BUS_BEFORE_STORE : FRN_BUS_AFTER_STORE) &&
        getenv("FRN_LCD_LOG"))
        fprintf(stderr, "[disp] reg +0x%03x <- 0x%0*x (size %d)\n", a - 0x50060000u, size * 2, v, size);
    if (size == 2 && a == 0x50000006u && phase == FRN_BUS_AFTER_STORE) {
        ccd_sro_cfg = (uint16_t)(v & 0xf800u);
        ccd_sro_ist &= (uint16_t)~(v & 0x07ffu);
        k100d_soc_sum_update();
    }
    if (size == 2 && a == 0x50000008u && phase == FRN_BUS_AFTER_STORE) {
        ccd_sro_ien = (uint16_t)v;
        k100d_soc_sum_update();
    }
    if (size == 2 && a == 0x50010000u && phase == FRN_BUS_AFTER_STORE) {
        /* bits 7:6: 01 = start (reads 11 while active), 00 = stop (reads 00), 11 = config latch strobe (self-clears) */
        if ((v & 0x00c0u) == 0x0040u) b2y_ctrl = (uint16_t)(v | 0x00c0u);
        else b2y_ctrl = (uint16_t)(v & ~0x00c0u);
    }
    if (size == 2 && a == 0x50010008u && phase == FRN_BUS_AFTER_STORE) {
        b2y_ist &= ~(uint16_t)v;
        k100d_soc_sum_update();
    }
    if (size == 2 && a == 0x5001000au && phase == FRN_BUS_AFTER_STORE) {
        b2y_ien = (uint16_t)v;
        k100d_soc_sum_update();
    }
    if (size == 4 && a == 0x50060048u && phase == FRN_BUS_BEFORE_STORE) {
        ccd_dma_addr = v;
        if (ccd_dma_active && (ccd_dma_ctrl & 0x4000u)) {
            ccd_vd_due_ns = frn_clock_ns() + 20000000LL;
        }
    }
    if (size == 2 && a == 0x50060040u && phase == FRN_BUS_AFTER_STORE) {
        ccd_dma_ctrl = (uint16_t)((v & ~0xa000u) | ((v & 0x4000u) << 1) | ((v & 0x1000u) << 1));
        if ((v & 0x4000u) && !ccd_vd_armed) {
            ccd_vd_armed = true;
            ccd_dma_active = false;
            ccd_vd_due_ns = frn_clock_ns() + 20000000LL;
            k100d_poll_flags_update();
            if (getenv("FRN_CAP_LOG"))
                fprintf(stderr, "[k100d-cap] CCD DMA arm addr=0x%08x t=%lld ms\n",
                        ccd_dma_addr, (long long)(frn_clock_ns() / 1000000LL));
        } else if (!(v & 0x4000u) && ccd_dma_active) {
            ccd_vd_due_ns = frn_clock_ns() + 20000000LL;
        }
    }
    if (size == 2 && a == 0x500600c0u && phase == FRN_BUS_AFTER_STORE) {
        uint16_t prev = b2y_dma_ctrl;
        b2y_dma_ctrl = (uint16_t)((v & ~0x8000u) | ((v & 0x4000u) << 1));
        if ((v & 0x4000u) && !(prev & 0x4000u)) {
            b2y_pend = true;
            b2y_due_ns = frn_clock_ns() + 200000LL;
            k100d_poll_flags_update();
        } else if (!(v & 0x4000u)) {
            b2y_pend = false;
            k100d_poll_flags_update();
        }
    }
    if (size == 2 && a == 0x500601c0u && phase == FRN_BUS_AFTER_STORE) {
        uint16_t prev = raw_dma_ctrl;
        raw_dma_ctrl = (uint16_t)((v & ~0x8000u) | ((v & 0x4000u) << 1));
        if ((v & 0x4000u) && !(prev & 0x4000u)) {
            raw_dma_pend = true;
            raw_dma_due_ns = frn_clock_ns() + 100000LL;
            k100d_poll_flags_update();
        } else if (!(v & 0x4000u)) {
            raw_dma_pend = false;
            k100d_poll_flags_update();
        }
    }
    if (size == 2 && a == 0x50060180u && phase == FRN_BUS_AFTER_STORE && (v & 0x4000u)) k100d_fill(v);
    if (size == 2 && a == 0x50020000u && phase == FRN_BUS_AFTER_STORE && (v & 0x0008u)) k100d_resize();
    if (a >= 0x50060100u && a + (uint32_t)size <= 0x50060130u &&
        phase == (size == 4 ? FRN_BUS_BEFORE_STORE : FRN_BUS_AFTER_STORE)) {
        uint32_t off = a - 0x50060100u;
        if (size == 2 && (off == 0x00u || off == 0x20u)) {
            uint16_t w = (uint16_t)v;
            w = (w & 0x4000u) ? (uint16_t)(w | 0x8000u) : (uint16_t)(w & ~0x8000u);
            k100d_jpg_dma[off] = w >> 8;
            k100d_jpg_dma[off + 1] = w & 0xff;
        } else {
            for (int i = 0; i < size; i++)
                k100d_jpg_dma[off + size - 1 - i] = (uint8_t)(v >> (8 * i));
        }
    }
    if (a >= 0x50030000u && a + (uint32_t)size <= 0x50030500u &&
        phase == (size == 4 ? FRN_BUS_BEFORE_STORE : FRN_BUS_AFTER_STORE)) {
        uint32_t off = a - 0x50030000u;
        if (size == 2 && off == 0x400u) {
            uint16_t w = (uint16_t)(v & ~0x2800u);   /* reset bit13 self-clears, busy bit11 idle */
            w = (w & 0x4000u) ? (uint16_t)(w | 0x8000u) : (uint16_t)(w & ~0x8000u);
            k100d_jpg_core[0x400] = w >> 8;
            k100d_jpg_core[0x401] = w & 0xff;
        } else if (size == 2 && off == 0x402u) {
            k100d_jpg_core[0x402] = (uint8_t)(v >> 8);
            k100d_jpg_core[0x403] &= (uint8_t)~(v & 0xffu);   /* low byte W1C */
            k100d_soc_sum_update();
        } else if (size == 1 && off == 0x00fu) {
            k100d_jpg_core[0x00f] &= (uint8_t)v;              /* W0C */
        } else {
            for (int i = 0; i < size; i++)
                k100d_jpg_core[off + size - 1 - i] = (uint8_t)(v >> (8 * i));
            if (off <= 0x403u && off + (uint32_t)size > 0x402u) k100d_soc_sum_update();
            if (size == 1 && off == 0x001u) {
                k100d_jpg_core[0x001] = 0;   /* command strobe bits self-clear */
                if (v & 0x80u) {
                    k100d_jpg_core[0x00b] = k100d_jpg_core[0x00c] = k100d_jpg_core[0x00d] = 0;
                    k100d_jpg_pend_cmd = 0;
                } else if ((v & 0x02u) && (k100d_jpg_core[0x000] & 0x08u)) {
                    k100d_jpg_pend_cmd = 2;
                    k100d_jpg_due_ns = frn_clock_ns() + 100000LL;
                } else if ((v & 0x01u) && (k100d_jpg_core[0x000] & 0x08u)) {
                    k100d_jpg_pend_cmd = 1;
                    k100d_jpg_due_ns = frn_clock_ns() + 100000LL;
                } else if ((v & 0x01u) && !(k100d_jpg_core[0x000] & 0x08u)) {
                    k100d_jpg_pend_cmd = 3;
                    k100d_jpg_due_ns = frn_clock_ns() + 100000LL;
                }
                k100d_poll_flags_update();
            }
        }
    }
    if (size == 2 && a == 0x50060010u && phase == FRN_BUS_AFTER_STORE) {
        if (getenv("FRN_LCD_LOG") && v != dc_ien) fprintf(stderr, "[disp] interrupt enable 0x%04x\n", v & 0xffff);
        uint16_t prev = dc_ien;
        dc_ien = v;
        if (!(dc_ien & 0x400)) { dc_next_frame = 0; dc_next_frame_tick = INT64_MAX; }
        else if (!(prev & 0x400)) { dc_next_frame_tick = 0; }
        k100d_soc_sum_update();
    }
    if (size == 2 && a == 0x50060012u && phase == FRN_BUS_AFTER_STORE) {
        dc_ist &= ~v;   /* write 1 to clear */
        k100d_soc_sum_update();
    }
    if (size == 2 && a == 0x50060080u && phase == FRN_BUS_AFTER_STORE) {                              /* display output */
        dc_out = (uint16_t)((v & ~0xa000u) | ((v & 0x4000u) << 1) | ((v & 0x1000u) << 1));
        if (getenv("FRN_LCD_LOG")) fprintf(stderr, "[disp] output control 0x%04x -> status 0x%04x\n", v & 0xffff, dc_out);
    }
    if (size == 2 && a == 0x50060088u && phase == FRN_BUS_AFTER_STORE) {
        if (getenv("FRN_LCD_LOG") && (uint16_t)v != dc_ywarn)
            fprintf(stderr, "[disp] ywarn 0x%04x (hi=%u lo=%u)\n", v & 0xffff, (v >> 8) & 0xff, v & 0xff);
        if ((v & 0xffu) != 0) {
            static bool lo_warned;
            if (!lo_warned) {
                lo_warned = true;
                fprintf(stderr, "[disp] 0x50060088 shadow threshold lo=%u set (appearance not modelled)\n", v & 0xff);
            }
        }
        dc_ywarn = (uint16_t)v;
    }
    if (size == 2 && a == 0x5006008au && phase == FRN_BUS_AFTER_STORE) {
        if (getenv("FRN_LCD_LOG") && (uint16_t)v != dc_yblink)
            fprintf(stderr, "[disp] yblink 0x%04x\n", v & 0xffff);
        dc_yblink = (uint16_t)v;
    }
}

/*
 * K100D rear buttons / switches -> companion MCU inputs (via k10d_companion_post_key_record, 9-byte "A" 0x41
 * switch-report layout). Verified from FWDC156B.BIN SWITCH_TEST (0x101c26fc..0x101c2ae0) and companion 0x41
 * TX builder (0x000ee998) + hardware scanner (0x000e4124..0x000e428c):
 *   byte 0 (0x3c030 = Port 1):   0x01 SWS, 0x02 SWR, 0x04 MAIN, 0x08 4WOK (OK!)
 *   byte 2 (0x3c000 = ASIC 0):   0x01 AEL, 0x02 PRV, 0x04 IS, 0x08 CARDDOOR, 0x10 INFO, 0x20 DISP, 0x40 ERASE, 0x80 MENU
 *   byte 3 (0x3c001 = ASIC 1):   0x01 4WR, 0x02 4WL, 0x04 4WD, 0x08 4WU, 0x10 POPUP, 0x20 FLPOP, 0x40 DISPOP, 0x80 XVAVSET
 *   byte 4 (0x3c005 = ASIC 5lo): 0x0f 4-bit MODE dial
 *   byte 6 (0x3c003hi | flags):  0x10 ACDET, 0x20 AFMD, 0x80 FUNC
 *   byte 7 (0x3c070 <- UDC ch0): signed e-dial delta (k10d_companion_dial(0, +/-1))
 *
 * Interactive / FRN_INPUT key bindings (k100d_key):
 *   Momentary buttons: ok/ret/kp_enter (OK), s/sws (half-press), spc/swr (full-press), e/ael (AE-L),
 *     w/prv (Preview lever, spring-return), i/info (INFO), d/v/disp (Playback), backspace/delete/erase (Delete),
 *     m/esc/menu (MENU), up/down/left/right (4-way pad), z/xv/av (Av / +/-), f/fn/func (Fn), popup (POPUP).
 *   Dials & flash head: comma/dot (rear e-dial CCW/CW), pgup/pgdn (mode dial), u/flpop (pop up / close flash),
 *     flclose (close flash), p (power off).
 *   Latching body switches (toggle and hold position on press, as on the body):
 *     x / is / sr:        Shake Reduction slide switch (byte 2 bit 2, active-low 0=ON, boot OFF; VF SR icon LSEG(15,6))
 *     a / af / afmd / mf: Focus mode slide switch (byte 6 bit 5, 1=AF / 0=MF, boot MF; top LCD MF LSEG(6,3) / AF.C LSEG(10,3))
 *     c / carddoor:       SD card door switch (byte 2 bit 3, 1=open / 0=closed, boot closed)
 */
static uint8_t k100d_keyrec[9] = { 0xff, 0xff, 0xf7, 0xff, 0xff, 0xff, 0xdf, 0xff, 0xff };

static void k100d_keyrec_init(void)
{
    static bool done;
    if (done) return;
    done = true;
    for (const char *e = getenv("FRN_KEYREC_INIT"); e && *e; ) {
        char *x; long b = strtol(e, &x, 0);
        if (*x != ':') break;
        long v = strtol(x + 1, &x, 0);
        if (b >= 0 && b < 9) k100d_keyrec[b] = (uint8_t)v;
        e = (*x == ',') ? x + 1 : x;
    }
}

static bool k100d_key(const char *name, bool down)
{
    unsigned b, m, v;
    if (sscanf(name, "rec%u_%x_%x", &b, &m, &v) == 3 && b < 9) {
        if (down) {
            k100d_keyrec_init();
            k100d_keyrec[b] = (uint8_t)((k100d_keyrec[b] & ~m) | (v & m));
            k10d_companion_post_key_record(k100d_keyrec);
        }
        return true;
    }
    if (!strcmp(name, "comma")) { if (down) k10d_companion_dial(0, -1); return true; }
    if (!strcmp(name, "dot"))   { if (down) k10d_companion_dial(0, +1); return true; }
    if (!strcmp(name, "pgup") || !strcmp(name, "pgdn")) {
        if (down) {
            k100d_keyrec_init();
            int code = (k100d_keyrec[4] + (!strcmp(name, "pgup") ? 1 : 15)) & 0x0f;
            k100d_keyrec[4] = (uint8_t)((k100d_keyrec[4] & ~0x0f) | code);
            k10d_companion_post_key_record(k100d_keyrec);
        }
        return true;
    }
    if (!strcmp(name, "p")) {
        if (down) {
            static const uint8_t off[9] = { 0 };
            k10d_companion_post_key_record(off);
        }
        return true;
    }
    /* Latching physical body switches: toggle bit on press and hold position until toggled again. */
    if (!strcmp(name, "x") || !strcmp(name, "is") || !strcmp(name, "sr")) {
        if (down) {
            k100d_keyrec_init();
            k100d_keyrec[2] ^= 0x04u;
            k10d_companion_post_key_record(k100d_keyrec);
        }
        return true;
    }
    if (!strcmp(name, "a") || !strcmp(name, "af") || !strcmp(name, "afmd") || !strcmp(name, "mf")) {
        if (down) {
            k100d_keyrec_init();
            k100d_keyrec[6] ^= 0x20u;
            k10d_companion_post_key_record(k100d_keyrec);
        }
        return true;
    }
    if (!strcmp(name, "c") || !strcmp(name, "carddoor")) {
        if (down) {
            k100d_keyrec_init();
            k100d_keyrec[2] ^= 0x08u;
            k10d_companion_post_key_record(k100d_keyrec);
        }
        return true;
    }
    if (!strcmp(name, "flclose")) {
        if (down) k100d_flash_set_up(false);
        return true;
    }
    if (!strcmp(name, "u") || !strcmp(name, "flpop")) {
        /* Interactive flash button: when closed, press the real POPUP button (ASIC 1 bit 4 -> solenoid
         * pops flash up); when already popped up, push the flash head back down. */
        static bool u_closing;
        if (down && k100d_flash_is_up()) {
            u_closing = true;
            k100d_flash_set_up(false);
            return true;
        }
        if (!down && u_closing) {
            u_closing = false;
            return true;
        }
        name = "popup";
    }
    int byte = -1; uint8_t bit = 0;
    if (!strcmp(name, "ok") || !strcmp(name, "ret") || !strcmp(name, "kp_enter")) { byte = 0; bit = 0x08; }
    else if (!strcmp(name, "s") || !strcmp(name, "sws"))                          { byte = 0; bit = 0x01; }
    else if (!strcmp(name, "spc") || !strcmp(name, "swr"))                        { byte = 0; bit = 0x02; }
    else if (!strcmp(name, "e") || !strcmp(name, "ael"))                          { byte = 2; bit = 0x01; }
    else if (!strcmp(name, "w") || !strcmp(name, "prv"))                          { byte = 2; bit = 0x02; }
    else if (!strcmp(name, "i") || !strcmp(name, "info"))                         { byte = 2; bit = 0x10; }
    else if (!strcmp(name, "d") || !strcmp(name, "v") || !strcmp(name, "disp"))   { byte = 2; bit = 0x20; }
    else if (!strcmp(name, "backspace") || !strcmp(name, "delete") || !strcmp(name, "erase")) { byte = 2; bit = 0x40; }
    else if (!strcmp(name, "m") || !strcmp(name, "esc") || !strcmp(name, "menu")) { byte = 2; bit = 0x80; }
    else if (!strcmp(name, "right"))                                              { byte = 3; bit = 0x01; }
    else if (!strcmp(name, "left"))                                               { byte = 3; bit = 0x02; }
    else if (!strcmp(name, "down"))                                               { byte = 3; bit = 0x04; }
    else if (!strcmp(name, "up"))                                                 { byte = 3; bit = 0x08; }
    else if (!strcmp(name, "popup"))                                              { byte = 3; bit = 0x10; }
    else if (!strcmp(name, "z") || !strcmp(name, "xv") || !strcmp(name, "av"))    { byte = 3; bit = 0x80; }
    else if (!strcmp(name, "f") || !strcmp(name, "fn") || !strcmp(name, "func"))  { byte = 6; bit = 0x80; }
    else return false;

    k100d_keyrec_init();
    uint8_t nb = down ? (uint8_t)(k100d_keyrec[byte] & ~bit) : (uint8_t)(k100d_keyrec[byte] | bit);
    if (nb == k100d_keyrec[byte]) return true;
    k100d_keyrec[byte] = nb;
    k10d_companion_post_key_record(k100d_keyrec);
    return true;
}
static unsigned k100d_led_ons(void) { return k100d_sd_led_cnt; }

/*
 * Rear display. The display controller at 0x50060000 scans out two 320x240 layers, both planar YCbCr 4:2:0
 * (BT.601, chroma at half resolution, 0x80-centred), from SDRAM at 0x80000000 | register:
 *   background: base at +0x08c (Y; Cb at + 0x12c00, Cr at + 0x17700);
 *   overlay:    base at +0x090 (Y; Cb at + 0x12c00, Cr at + 0x17700), and a 4-bit alpha plane at +0x094 (two
 *               pixels per byte, high nibble first; 0 = transparent, 15 = opaque) blended over the background.
 * Output control +0x080 (setters at 0x1015220e..0x101523c0): bit 15 display on; bit 13 overlay on; bit 9 blanks the
 * background to the solid colour at +0x084 (Y, low byte) / +0x086 (Cb << 8 | Cr); bits 1-0 select the background
 * resolution (0 = 320x240, Cb +0x12c00 / Cr +0x17700; 2 = 640x480 playback, Cb +0x4b000 / Cr +0x5dc00). The
 * firmware shows its first screen over a blanked background and unblanks it once painted.
 * The registers are read on every refresh, so the firmware's buffer flips show up as they happen.
 */
#define K100D_W 320
#define K100D_H 240
static QemuConsole *k100d_con;


static const uint8_t *k100d_plane(uint32_t reg_value)
{
    return k100d_host_sdram + (reg_value & (k100d_sdram_size - 1));
}

static void k100d_yuv(int y, int cb, int cr, int *rgb)
{
    cb -= 128; cr -= 128;
    int v[3] = { y + ((91881 * cr) >> 16), y - ((22554 * cb + 46802 * cr) >> 16), y + ((116130 * cb) >> 16) };
    for (int i = 0; i < 3; i++) rgb[i] = v[i] < 0 ? 0 : v[i] > 255 ? 255 : v[i];
}

/* the composed screen as 0x00RRGGBB words, stride in bytes */
static void k100d_compose(uint8_t *dst, int stride)
{
    unsigned out = k100d_reg(0x50060080, 2), fill_cbcr = k100d_reg(0x50060086, 2);
    bool on = out & 0x8000, bg_blank = out & 0x0200, ov_on = out & 0x2000;
    bool bg_vga = (out & 0x0003) == 2;   /* bits 1-0: 0 = 320x240 bg, 2 = 640x480 bg (playback) */
    const unsigned bscale = bg_vga ? 2 : 1, ls = K100D_W * bscale;
    uint32_t bb = k100d_reg(0x5006008c, 4);
    uint32_t bcb_off = bg_vga ? 0x4b000 : 0x12c00, bcr_off = bg_vga ? 0x5dc00 : 0x17700;
    const uint8_t *by = k100d_plane(bb), *bcb = k100d_plane(bb + bcb_off), *bcr = k100d_plane(bb + bcr_off);
    uint32_t ob = k100d_reg(0x50060090, 4);
    const uint8_t *oy = k100d_plane(ob), *ocb = k100d_plane(ob + 0x12c00), *ocr = k100d_plane(ob + 0x17700);
    const uint8_t *oa = k100d_plane(k100d_reg(0x50060094, 4));
    int fill[3];
    k100d_yuv(k100d_reg(0x50060084, 2) & 0xff, fill_cbcr >> 8, fill_cbcr & 0xff, fill);
    /* 0x50060088 (YWARNINGLEVEL, 0x1015236a): hi byte = highlight threshold (0xff off, 0xfe Bright Portion -> Y > hi
     * blinks; the K100D manual documents only blinking, not the colour, and no warning-colour register exists in
     * +0x80..+0x9f, so red #ff0000 is a visible placeholder until checked on a real camera or hardware fill is found).
     * Low byte = shadow threshold (0x00 off; the K100D menu only offers Bright Portion and the shadow warning's
     * hardware colour is not known, so lo > 0 is kept in dc_ywarn and logged once without inventing a colour).
     * 0x5006008a (0x101523d6, stock 0x0f0f): blink half-period; treating the count as ~30 Hz fields (~0.5 s on/off)
     * is an assumption on top of our assumed 60 Hz frame tick (K100D_FRAME_NS). */
    unsigned warn_hi = dc_ywarn >> 8;
    unsigned hi_f = (dc_yblink >> 8) ? (dc_yblink >> 8) : 15u;
    bool hi_on = warn_hi < 0xffu && (((frn_clock_ns() / ((int64_t)hi_f * 33333333LL)) & 1LL) == 0);
    for (int y = 0; y < K100D_H; y++) {
        uint32_t *row = (uint32_t *)(dst + y * stride);
        unsigned by_y = y * bscale;
        for (int x = 0; x < K100D_W; x++) {
            unsigned by_x = x * bscale;
            unsigned c = (by_y / 2) * (ls / 2) + by_x / 2, co = (y / 2) * (K100D_W / 2) + x / 2;
            int b[3], o[3];
            if (!on) { row[x] = 0; continue; }
            if (bg_blank) {
                memcpy(b, fill, sizeof b);
            } else {
                uint8_t yv = by[by_y * ls + by_x];
                if (hi_on && yv > warn_hi) { b[0] = 255; b[1] = 0; b[2] = 0; }
                else k100d_yuv(yv, bcb[c], bcr[c], b);
            }
            k100d_yuv(oy[y * K100D_W + x], ocb[co], ocr[co], o);
            unsigned a = ov_on ? oa[(y * K100D_W + x) / 2] : 0;
            a = (x & 1) ? (a & 15) : (a >> 4);
            for (int i = 0; i < 3; i++) b[i] = (o[i] * (int)a + b[i] * (15 - (int)a)) / 15;
            row[x] = (uint32_t)b[0] << 16 | b[1] << 8 | b[2];
        }
    }
}

/*
 * Top LCD and viewfinder LCD strip, drawn under the rear screen on the live window only (FRN_FRAMES stays 320x240).
 * Both panels are driven by the same 16 bytes of display memory sent by the companion on UART 0 (k10d_lcd_ram;
 * companion RAM 0x3c4a0..0x3c4af -> driver addresses 0x70..0x7f via 0xdf522/0xfc704). The K100D's glass differs
 * from the K10D's; every digit and icon bit below is solved directly from the K100D companion ROM (FWDC156B.BIN
 * offset 0x400000, base 0xc0000):
 *   Top LCD (9 digits):
 *     shutter speed, 4 digits (0xc691e, tables 0xfa7e4..0xfa8b2; leading digit on 2/6/10/14; dec 1.2, seconds " 13.4,
 *       Tv arrow 2.2; trailing digit's e bit 5.4 is also lit for 3 -- kept as e);
 *     aperture, F (1.6) + 2 digits (0xc655e, tables 0xfa8c0..0xfa91b; dec 0.0, Av arrow 1.0);
 *     shots remaining / EV comp, 3 digits (0xc709c / 0xc6c84): hundreds 3/7/11/15 b4-5 (0xfaa1c..3d; seg g 7.4 doubles
 *       as EV minus sign), tens 3/7/11/15 b6-7 (0xfa9f0..aa11), ones 2/6/10/14 b0-1 (0xfa9c4..e5), EV dec 14.0, +/- 0.4;
 *     icons: 7 scene modes (6.5, 10.5, 14.5, 10.4, 14.4, 6.4, 2.4; 0xc62da), flash (7.0/11.0/3.1/7.1; 0xc633a),
 *       drive/bracket (11.1/15.2/11.2/7.2/3.2; 0xc63b6), metering (3.3/7.3; 0xc6414), AF area (11.3/15.3; 0xc6f9a),
 *       MF (6.3) / AF.C (10.3; 0xc6ee6), ISO warning (2.5; 0xc6e2c), battery outline + 2 bars (6.2/10.2/14.2; 0xc786c).
 *   Viewfinder LCD strip (dark green backlit glass, lit while the meter is active):
 *     3-digit counter / EV comp / M-mode meter deviation (0xc71d8 / 0xc739a / 0xc74d0 / 0xc7592): hundreds 0/4/8/12
 *       b2-3 (0xfa990..b7; seg g 8.3 doubles as EV minus), tens b4-5 (0xfa95c..83), ones b6-7 (0xfa928..4f), dec 0.6;
 *     icons: VF flash ready (14.3; 0xc64de), +/- (0.4), AE-L * (0.2; 0xc6e10), AF-confirm hexagon (2.3; 0xdf4f0 /
 *       0xcda52), Shake Reduction SR (15.6; 0xc6f70), bracketing/EV indicator (15.1; 0xc6f80);
 *     11-point SAFOX VIII AF-point LED diamond (k100d_af_leds, companion ASIC regs 8/9/10 via 0xfc784 / 0xe2482 /
 *       0xe24fc / 0xe6f36; drawn red like the K10D panel in k10d_display.c).
 * Every byte/bit is also shown in the raw 16x8 grid on the right (one column per byte 0x70..0x7f, bit 7 at the top).
 */
#define K100D_PANEL_H 100
#define LSEG(b, bit) ((b) << 3 | (bit))
static const uint8_t k100d_top_digits[9][7] = {    /* a b c d e f g */
    { LSEG(14,7), LSEG(10,7), LSEG(6,7),  LSEG(2,7),  LSEG(6,6),  LSEG(14,6), LSEG(10,6) },   /* shutter 1 */
    { LSEG(13,1), LSEG(9,1),  LSEG(5,1),  LSEG(1,1),  LSEG(5,0),  LSEG(13,0), LSEG(9,0) },    /* shutter 2 */
    { LSEG(13,3), LSEG(9,3),  LSEG(5,3),  LSEG(1,3),  LSEG(5,2),  LSEG(13,2), LSEG(9,2) },    /* shutter 3 */
    { LSEG(13,5), LSEG(9,5),  LSEG(1,5),  LSEG(1,4),  LSEG(5,4),  LSEG(9,4),  LSEG(5,5) },    /* shutter 4 */
    { LSEG(13,6), LSEG(13,7), LSEG(5,7),  LSEG(1,7),  LSEG(5,6),  LSEG(9,6),  LSEG(9,7) },    /* aperture 1 */
    { LSEG(12,0), LSEG(12,1), LSEG(4,1),  LSEG(0,1),  LSEG(4,0),  LSEG(8,0),  LSEG(8,1) },    /* aperture 2 */
    { LSEG(3,5),  LSEG(7,5),  LSEG(11,5), LSEG(15,5), LSEG(11,4), LSEG(3,4),  LSEG(7,4) },    /* shots left, hundreds */
    { LSEG(3,7),  LSEG(7,7),  LSEG(11,7), LSEG(15,7), LSEG(11,6), LSEG(3,6),  LSEG(7,6) },    /* shots left, tens */
    { LSEG(2,1),  LSEG(6,1),  LSEG(10,1), LSEG(14,1), LSEG(10,0), LSEG(2,0),  LSEG(6,0) },    /* shots left, ones */
};
static const uint8_t k100d_vf_digits[3][7] = {     /* a b c d e f g */
    { LSEG(12,2), LSEG(12,3), LSEG(4,3),  LSEG(0,3),  LSEG(4,2),  LSEG(8,2),  LSEG(8,3) },    /* VF hundreds / EV sign */
    { LSEG(12,4), LSEG(12,5), LSEG(4,5),  LSEG(0,5),  LSEG(4,4),  LSEG(8,4),  LSEG(8,5) },    /* VF tens / EV units */
    { LSEG(12,6), LSEG(12,7), LSEG(4,7),  LSEG(0,7),  LSEG(4,6),  LSEG(8,6),  LSEG(8,7) },    /* VF ones / EV tenths */
};
#define K100D_LCD_ON  0x1a1a1a
#define K100D_LCD_OFF 0xb6bea8
#define K100D_LCD_BG  0xc4ccb4
#define K100D_VF_ON   0x48ff58
#define K100D_VF_OFF  0x162916
#define K100D_VF_BG   0x0c180c
static int k100d_lcd_bit(int s) { return (k10d_lcd_ram(s >> 3) >> (s & 7)) & 1; }
static void k100d_rect(uint8_t *dst, int stride, int x0, int y0, int w, int h, uint32_t c)
{
    for (int y = y0; y < y0 + h; y++)
        for (int x = x0; x < x0 + w; x++) ((uint32_t *)(dst + (size_t)y * stride))[x] = c;
}
static void k100d_lcd_digit(uint8_t *dst, int stride, int x, int y, int w, int h, int t,
                            const uint8_t *seg, uint32_t on_c, uint32_t off_c)
{
    const int r[7][4] = { { t, 0, w - 2 * t, t }, { w - t, t, t, h / 2 - t }, { w - t, h / 2 + 1, t, h / 2 - t - 1 },
                          { t, h - t, w - 2 * t, t }, { 0, h / 2 + 1, t, h / 2 - t - 1 }, { 0, t, t, h / 2 - t },
                          { t, h / 2 - 1, w - 2 * t, t } };
    for (int i = 0; i < 7; i++)
        k100d_rect(dst, stride, x + r[i][0], y + r[i][1], r[i][2], r[i][3],
                   k100d_lcd_bit(seg[i]) ? on_c : off_c);
}
static void k100d_lcd_glyph(uint8_t *dst, int stride, int x, int y, int sc, const char *bits, uint32_t c)
{
    for (int i = 0; i < 15; i++)
        if (bits[i] == '1') k100d_rect(dst, stride, x + (i % 3) * sc, y + (i / 3) * sc, sc, sc, c);
}
static void k100d_draw_plusminus(uint8_t *dst, int stride, int x, int y, uint32_t c)
{
    k100d_rect(dst, stride, x + 2, y, 2, 6, c);
    k100d_rect(dst, stride, x, y + 2, 6, 2, c);
    k100d_rect(dst, stride, x, y + 8, 6, 2, c);
}
static void k100d_draw_panel(uint8_t *dst, int stride)
{
    const int y0 = K100D_H;
    static const int dx[9] = { 10, 24, 38, 52, 88, 102, 146, 160, 174 };
    static const uint8_t top_icons[] = {
        LSEG(6,5), LSEG(10,5), LSEG(14,5), LSEG(10,4), LSEG(14,4), LSEG(6,4), LSEG(2,4), /* 7 scene modes */
        LSEG(7,0), LSEG(11,0), LSEG(3,1),  LSEG(7,1),                                    /* flash */
        LSEG(11,1), LSEG(15,2), LSEG(11,2), LSEG(7,2), LSEG(3,2),                        /* bracket / drive */
        LSEG(3,3), LSEG(7,3),  LSEG(11,3), LSEG(15,3),                                   /* metering, AF area */
        LSEG(6,3), LSEG(10,3), LSEG(2,5),                                                /* MF, AF.C, ISO */
    };
    k100d_rect(dst, stride, 0, y0, K100D_W, K100D_PANEL_H, 0x101010);

    /* Top LCD glass */
    k100d_rect(dst, stride, 4, y0 + 4, 212, 62, K100D_LCD_BG);
    for (unsigned i = 0; i < ARRAY_SIZE(top_icons); i++) {
        int gx = (i >= 7) * 3 + (i >= 11) * 3 + (i >= 16) * 3 + (i >= 20) * 3;
        k100d_rect(dst, stride, 8 + (int)i * 7 + gx, y0 + 7, 5, 5,
                   k100d_lcd_bit(top_icons[i]) ? K100D_LCD_ON : K100D_LCD_OFF);
    }
    /* Battery outline (6.2) + 2 bars (10.2, 14.2) */
    k100d_rect(dst, stride, 194, y0 + 7, 16, 8, k100d_lcd_bit(LSEG(6,2)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_rect(dst, stride, 210, y0 + 9, 2, 4, k100d_lcd_bit(LSEG(6,2)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_rect(dst, stride, 196, y0 + 9, 12, 4, K100D_LCD_BG);
    k100d_rect(dst, stride, 197, y0 + 9, 4, 4, k100d_lcd_bit(LSEG(10,2)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_rect(dst, stride, 203, y0 + 9, 4, 4, k100d_lcd_bit(LSEG(14,2)) ? K100D_LCD_ON : K100D_LCD_OFF);

    /* Tv / Av dial arrows */
    k100d_rect(dst, stride, 32, y0 + 18, 10, 3, k100d_lcd_bit(LSEG(2,2)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_rect(dst, stride, 96, y0 + 18, 10, 3, k100d_lcd_bit(LSEG(1,0)) ? K100D_LCD_ON : K100D_LCD_OFF);

    /* 9 Top-LCD digits: shutter (4), aperture (2), shots remaining / EV comp (3) */
    for (int d = 0; d < 9; d++)
        k100d_lcd_digit(dst, stride, dx[d], y0 + 25, 11, 22, 2, k100d_top_digits[d], K100D_LCD_ON, K100D_LCD_OFF);
    k100d_rect(dst, stride, 35, y0 + 45, 2, 2, k100d_lcd_bit(LSEG(1,2)) ? K100D_LCD_ON : K100D_LCD_OFF);  /* shutter '.' */
    k100d_rect(dst, stride, 65, y0 + 25, 2, 5, k100d_lcd_bit(LSEG(13,4)) ? K100D_LCD_ON : K100D_LCD_OFF); /* shutter '"' */
    k100d_rect(dst, stride, 68, y0 + 25, 2, 5, k100d_lcd_bit(LSEG(13,4)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_lcd_glyph(dst, stride, 79, y0 + 37, 2, "111100110100100",
                    k100d_lcd_bit(LSEG(1,6)) ? K100D_LCD_ON : K100D_LCD_OFF);                             /* 'F' */
    k100d_rect(dst, stride, 99, y0 + 45, 2, 2, k100d_lcd_bit(LSEG(0,0)) ? K100D_LCD_ON : K100D_LCD_OFF);  /* aperture '.' */
    k100d_draw_plusminus(dst, stride, 134, y0 + 31, k100d_lcd_bit(LSEG(0,4)) ? K100D_LCD_ON : K100D_LCD_OFF);
    k100d_rect(dst, stride, 171, y0 + 45, 2, 2, k100d_lcd_bit(LSEG(14,0)) ? K100D_LCD_ON : K100D_LCD_OFF);/* EV '.' */

    /* Compact MF / AF.C / ISO text indicators along bottom of top LCD */
    {
        uint32_t mf_c  = k100d_lcd_bit(LSEG(6,3))  ? K100D_LCD_ON : K100D_LCD_OFF;
        uint32_t afc_c = k100d_lcd_bit(LSEG(10,3)) ? K100D_LCD_ON : K100D_LCD_OFF;
        uint32_t iso_c = k100d_lcd_bit(LSEG(2,5))  ? K100D_LCD_ON : K100D_LCD_OFF;
        k100d_lcd_glyph(dst, stride, 12, y0 + 53, 1, "101111101101101", mf_c);
        k100d_lcd_glyph(dst, stride, 16, y0 + 53, 1, "111100110100100", mf_c);
        k100d_lcd_glyph(dst, stride, 24, y0 + 53, 1, "010101111101101", afc_c);
        k100d_lcd_glyph(dst, stride, 28, y0 + 53, 1, "111100110100100", afc_c);
        k100d_rect(dst, stride, 32, y0 + 57, 1, 1, afc_c);
        k100d_lcd_glyph(dst, stride, 34, y0 + 53, 1, "011100100100011", afc_c);
        k100d_lcd_glyph(dst, stride, 44, y0 + 53, 1, "111010010010111", iso_c);
        k100d_lcd_glyph(dst, stride, 48, y0 + 53, 1, "111100111001111", iso_c);
        k100d_lcd_glyph(dst, stride, 52, y0 + 53, 1, "111101101101111", iso_c);
    }

    /* Raw 16x8 LCD RAM grid (bytes 0x70..0x7f, bit 7 at top) */
    k100d_rect(dst, stride, 220, y0 + 4, 96, 62, K100D_LCD_BG);
    for (int b = 0; b < 16; b++)
        for (int bit = 0; bit < 8; bit++)
            k100d_rect(dst, stride, 225 + b * 5 + (b / 4) * 2, y0 + 10 + (7 - bit) * 6, 4, 5,
                       k100d_lcd_bit(LSEG(b, bit)) ? K100D_LCD_ON : K100D_LCD_OFF);

    /* Viewfinder LCD strip (dark backlit green glass) */
    const int vy = y0 + 70;
    k100d_rect(dst, stride, 4, vy, 312, 26, K100D_VF_BG);
    /* VF flash ready (14.3) */
    k100d_lcd_glyph(dst, stride, 16, vy + 8, 2, "011010111010100",
                    k100d_lcd_bit(LSEG(14,3)) ? K100D_VF_ON : K100D_VF_OFF);
    /* 11-point SAFOX VIII AF-point LED diamond (3 top, 5 middle, 3 bottom; k100d_af_leds) */
    {
        static const int8_t afx[11] = { 1, 2, 3,   0, 1, 2, 3, 4,   1, 2, 3 };
        static const int8_t afy[11] = { 0, 0, 0,   1, 1, 1, 1, 1,   2, 2, 2 };
        uint16_t af = k100d_af_leds();
        for (int i = 0; i < 11; i++)
            k100d_rect(dst, stride, 42 + afx[i] * 12, vy + 4 + afy[i] * 7, 4, 4,
                       (af & (1u << i)) ? 0xff2020 : 0x3a1010);
    }
    /* VF +/- (0.4), 3-digit counter / EV comp / M-mode meter (0/4/8/12 b2-7), VF EV '.' (0.6) */
    k100d_draw_plusminus(dst, stride, 114, vy + 8, k100d_lcd_bit(LSEG(0,4)) ? K100D_VF_ON : K100D_VF_OFF);
    for (int d = 0; d < 3; d++)
        k100d_lcd_digit(dst, stride, 128 + d * 13, vy + 4, 9, 18, 2, k100d_vf_digits[d], K100D_VF_ON, K100D_VF_OFF);
    k100d_rect(dst, stride, 151, vy + 20, 2, 2, k100d_lcd_bit(LSEG(0,6)) ? K100D_VF_ON : K100D_VF_OFF);
    /* VF AE-L '*' (0.2; 0xc6e10), AF-confirm hexagon (2.3; 0xdf4f0 / 0xcda52), SR (15.6), bracket/EV (15.1) */
    k100d_lcd_glyph(dst, stride, 186, vy + 8, 2, "101010111010101",
                    k100d_lcd_bit(LSEG(0,2)) ? K100D_VF_ON : K100D_VF_OFF);
    k100d_lcd_glyph(dst, stride, 214, vy + 8, 2, "010111111111010",
                    k100d_lcd_bit(LSEG(2,3)) ? K100D_VF_ON : K100D_VF_OFF);
    k100d_lcd_glyph(dst, stride, 242, vy + 8, 2, "111100111001111",
                    k100d_lcd_bit(LSEG(15,6)) ? K100D_VF_ON : K100D_VF_OFF);
    k100d_lcd_glyph(dst, stride, 250, vy + 8, 2, "110101110101101",
                    k100d_lcd_bit(LSEG(15,6)) ? K100D_VF_ON : K100D_VF_OFF);
    k100d_rect(dst, stride, 286, vy + 9, 8, 8, k100d_lcd_bit(LSEG(15,1)) ? K100D_VF_ON : K100D_VF_OFF);
}

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
/* Browser build: in the browser SDL's keyboard events do not reach the input handler, so the page
 * (contrib/k10d-web/index.html) calls k100d_web_key() from the browser main thread, as for the K10D
 * (k10d_web_key in k10d_display.c). It only pushes into this ring; the display refresh, which runs in QEMU's
 * main loop under the BQL, applies the presses through k100d_key like the live window and FRN_INPUT do.
 * Key ids index k100d_web_keys; the page uses the same order. */
static const char *const k100d_web_keys[] = {
    "up", "down", "left", "right", "ok",       /* 0-4: 4-way pad, OK */
    "comma", "dot", "pgup", "pgdn",             /* 5-8: e-dial -/+, mode dial */
    "m", "s", "spc", "e", "w", "i", "d", "delete", "z", "f",   /* 9-18: MENU, shutter half/full, AE-L, preview,
                                                                *       INFO, playback, delete, Av, Fn */
    "u", "x", "a", "c",                         /* 19-22: flash, SR, AF/MF, card door */
};
static uint16_t k100d_web_ring[64];
static unsigned k100d_web_w, k100d_web_r;

int k100d_web_key(int id, int down);   /* exported to the page */
EMSCRIPTEN_KEEPALIVE int k100d_web_key(int id, int down)
{
    if (id < 0 || id >= (int)ARRAY_SIZE(k100d_web_keys)) return 0;
    unsigned w = __atomic_load_n(&k100d_web_w, __ATOMIC_RELAXED);
    if (w - __atomic_load_n(&k100d_web_r, __ATOMIC_ACQUIRE) >= ARRAY_SIZE(k100d_web_ring)) return 0;
    k100d_web_ring[w % ARRAY_SIZE(k100d_web_ring)] = (uint16_t)(id << 1 | !!down);
    __atomic_store_n(&k100d_web_w, w + 1, __ATOMIC_RELEASE);
    return 1;
}

static void k100d_web_key_drain(void)
{
    unsigned r = k100d_web_r;
    while (r != __atomic_load_n(&k100d_web_w, __ATOMIC_ACQUIRE)) {
        uint16_t e = k100d_web_ring[r % ARRAY_SIZE(k100d_web_ring)];
        k100d_key(k100d_web_keys[e >> 1], e & 1);
        __atomic_store_n(&k100d_web_r, ++r, __ATOMIC_RELEASE);
    }
}
#endif

static bool k100d_display_update(void *opaque)
{
#ifdef __EMSCRIPTEN__
    k100d_web_key_drain();
#endif
    /* Compose into a private frame and hand the window only the rows that changed: most refreshes change nothing,
     * and then the display front end (SDL) neither copies nor redraws, so the refresh holds the main lock briefly. */
    static uint32_t frame[K100D_W * (K100D_H + K100D_PANEL_H)];
    k100d_compose((uint8_t *)frame, K100D_W * 4);
    k100d_draw_panel((uint8_t *)frame, K100D_W * 4);
    DisplaySurface *s = qemu_console_surface(k100d_con);
    uint8_t *dst = surface_data(s);
    int stride = surface_stride(s), y0 = -1, y1 = -1;
    for (int y = 0; y < K100D_H + K100D_PANEL_H; y++) {
        uint32_t *row = (uint32_t *)(dst + (size_t)y * stride);
        if (memcmp(row, frame + y * K100D_W, K100D_W * 4)) {
            memcpy(row, frame + y * K100D_W, K100D_W * 4);
            if (y0 < 0) y0 = y;
            y1 = y;
        }
    }
    if (y0 >= 0) qemu_console_update(k100d_con, 0, y0, K100D_W, y1 - y0 + 1);
    return true;
}

static const GraphicHwOps k100d_display_ops = { .gfx_update = k100d_display_update };

/* keys typed in the window: by their QEMU key names, the same names FRN_INPUT uses (k100d_key above) */
static void k100d_key_event(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    int q = qemu_input_linux_to_qcode(evt->key.key);
    if (q > 0 && q < Q_KEY_CODE__MAX) k100d_key(QKeyCode_str(q), evt->key.down);
}

static const QemuInputHandler k100d_key_handler = {
    .name = "K100D rear buttons",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = k100d_key_event,
};

/* FRN_FRAMES=<dir>: as on the K10D, every screen the firmware shows, in guest time: a frame is saved when the
 * composed screen differs from the last saved one and has not changed since the previous check (or, at the end
 * of the run, as it is). <dir>/frame_NNNN.ppm and a line "NNNN <icount> <hash> out=<output control> bg=<background Y>
 * ov=<overlay> alpha=<alpha plane>" (SDRAM addresses) in <dir>/frames.txt. */
static int k100d_frames_save(long ic, uint64_t *hash_out, bool final)
{
    static int on = -1, n;
    static char dir[512];
    static FILE *idx;
    static uint64_t prev_h, saved_h;
    static uint32_t px[K100D_W * K100D_H];
    if (on < 0) {
        const char *d = getenv("FRN_FRAMES");
        on = d && d[0];
        if (on) {
            snprintf(dir, sizeof dir, "%s", d);
            g_mkdir_with_parents(dir, 0755);
            char p[600]; snprintf(p, sizeof p, "%s/frames.txt", dir);
            if (!(idx = fopen(p, "w"))) { perror("FRN_FRAMES"); on = 0; }
        }
    }
    if (!on) return -1;
    k100d_compose((uint8_t *)px, K100D_W * 4);
    uint64_t h = frn_hash_bytes((const uint8_t *)px, sizeof px);
    bool stable = h == prev_h;
    prev_h = h;
    if ((!stable && !final) || (n && h == saved_h)) return -1;
    saved_h = h;
    char p[600]; snprintf(p, sizeof p, "%s/frame_%04d.ppm", dir, n);
    FILE *f = fopen(p, "wb");
    if (f) {
        fprintf(f, "P6\n%d %d\n255\n", K100D_W, K100D_H);
        for (int i = 0; i < K100D_W * K100D_H; i++) {
            uint8_t rgb[3] = { px[i] >> 16, px[i] >> 8, px[i] };
            fwrite(rgb, 1, 3, f);
        }
        fclose(f);
    }
    fprintf(idx, "%04d %ld %016" PRIx64 " out=%04x bg=%08x ov=%08x alpha=%08x\n", n, ic, h, k100d_reg(0x50060080, 2),
            0x80000000u | k100d_reg(0x5006008c, 4), 0x80000000u | k100d_reg(0x50060090, 4),
            0x80000000u | k100d_reg(0x50060094, 4));
    fflush(idx);
    if (hash_out) *hash_out = h;
    return n++;
}
static int k100d_frames(long ic, uint64_t *hash) { return k100d_frames_save(ic, hash, false); }
static int k100d_frames_end(long ic, uint64_t *hash) { return k100d_frames_save(ic, hash, true); }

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
    .no_uart61_echo = true,   /* serial channel 0 streams AFE/TG set-up tables (driver 0x101468dc), not text */
    /* Default to FRN_CLOCK=insns (explicit FRN_CLOCK still wins): the call clock's 1-per-64 rate for non-idle
     * code is a heuristic, not silicon; K100D's call-free hardware-timer busy-waits (0x1010d136..0x1010d182 on
     * 0x6c000060..77 and 0x101e4b66 on 0x58/0x5e) run at ~1 insn/cycle on the real 33 MHz FR. The K100D was
     * effectively on 1 clk/insn all along (unregistered taskvar 0 = always idle), and FRN_CLOCK=insns keeps that
     * timing while dropping the spurious companion-CPU +53 additions (companion reading its port 0 as taskvar). */
    .default_insn_clock = true,
    .main_powered = k100d_main_powered,
    .name = "k100d",
    .tick = k100d_tick,
    .tick_lean = k100d_tick,
    .irq_vec = k100d_irq_vec,
    .irq_name = k100d_irq_name,
    .n_irq = 5,
    .irq_poll = k100d_irq_poll,
    .irq_taken = k100d_irq_taken,
    .bus_read = k100d_bus_read,
    .bus_write = k100d_bus_write,
    .run_others = frn_mcu_run,   /* the companion CPU, when attached (FRN_COMPANION=1) */
    .key = k100d_key,
    .led_ons = k100d_led_ons,
    .frames_tick = k100d_frames,
    .frames_final = k100d_frames_end,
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
    MemoryRegion *sram = g_new(MemoryRegion, 1);
    memory_region_init_ram(sram, NULL, "k100d.sram", 0x10000u, &error_fatal);   /* 64 KiB on-chip scratch SRAM at 0x7fff0000 (AWB 0x7fffe000) */
    memory_region_add_subregion(sysmem, 0x7fff0000u, sram);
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
    sdhc[0x2d] = 0x02; sdhc[0x40] = 0x18; sdhc[0x42] = 0x07;   /* internal clock stable, 24 MHz, 3.3/3.0/1.8V */
    MemoryRegion *sd_mr = g_new(MemoryRegion, 1);
    memory_region_init_io(sd_mr, NULL, &k100d_sdhc_ops, NULL, "k100d.sdhc", 0x100);
    memory_region_add_subregion(sysmem, 0x72000000u, sd_mr);
    /* the rear TFT panel's CSIO channel (same layout, baud 0x88 and panel register 0x11 as the K10D's at
     * 0x5c004000); its chip-select GPIO and interrupt line are not identified yet: always selected, no IRQ */
    frn_lcd_panel_init(sysmem, 0x6c000100, 0, 0, NULL);
    k100d_con = qemu_graphic_console_create(NULL, 0, &k100d_display_ops, NULL);
    qemu_console_resize(k100d_con, K100D_W, K100D_H + K100D_PANEL_H);
    qemu_input_handler_activate(qemu_input_handler_register(NULL, &k100d_key_handler));
    k100d_host_low = memory_region_get_ram_ptr(low);
    k100d_host_rom = memory_region_get_ram_ptr(rom);
    k100d_host_sdram = memory_region_get_ram_ptr(sdram);
    k10d_sound_init();
    k100d_usb_init(sysmem, k100d_host_sdram, k100d_sdram_size);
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
        k10d_companion_set_k100d_mode(true);
        body_k10d_inputs = *k10d_body_ops();
        body_k10d_inputs.uart[2].xfer = k100d_af_uart_xfer;   /* K100D SAFOX VIII AF module is on UART 2 (0x70, 0xd0910) */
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
        { K100D_SDRAM_BASE, K100D_SDRAM_WIN, k100d_sdram_size, k100d_host_sdram, NULL, 0, k100d_host_sdram },
        { K100D_ROM_BASE, K100D_ROM_SIZE, K100D_ROM_SIZE, k100d_host_rom, NULL, 0, NULL },
    };
    frn_set_windows(env, win, ARRAY_SIZE(win));
    /* Stock v1.02 REALOS/FR30 has no 16-bit task-ID global: 0x800101f0 is the 32-bit current-TCB pointer
     * (user tasks 1..31 at 0x8001032c..0x80010854, idle task tid=0 prio=33 @ 0x10011cb0 at 0x80010880),
     * so its low halfword 0x800101f2 is unique per task and 0x0880 when idle (0 pre-RTOS). */
    frn_set_rtos_taskvar(0x800101f2u, 0x0880u);
    env->onchip_host = k100d_host_low;
    env->onchip_size = K100D_LOW_SIZE;
    env->pc = getenv("FRN_ENTRY") ? (uint32_t)strtoul(getenv("FRN_ENTRY"), NULL, 16) : K100D_ENTRY;
}

static void k100d_machine_init(MachineClass *mc)
{
    mc->desc = "Pentax K100D (previous-generation Fujitsu Milbeaut, FR) -- bring-up";
    mc->init = k100d_init;
    mc->default_cpu_type = TYPE_FRN_CPU;
}

DEFINE_MACHINE("k100d", k100d_machine_init)
