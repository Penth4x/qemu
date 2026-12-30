/*
 * K10D image-processor block (0x40060000), operation engine only — behaviour model.
 *
 * What the firmware does with it (keypad_gpio_driver unit; the unit label predates this
 * analysis: the Nikon Hacker emulator calls the same Milbeaut block at 0x40060000 the
 * "main image processor component", and the K10D code below is not a key scanner):
 *  - parameters (0x104fe398 via 0x10459082..0x10459216):
 *      +0x80 control: operation/mode in the low bits, bit 14 = start (0x10459008)
 *      +0x82 two 5-bit fields, +0x84/+0x88 32-bit words,
 *      +0x8c/+0x8e strides (& 0x1ff0), +0x90 (& 0x1fff), +0x92 (& 0xfff),
 *      +0x94/+0x98 30-bit addresses = base + y*stride + x (source/destination rectangles),
 *      +0x9c bit 15 option
 *  - completion: interrupt status 0x40060032 (bits 0x04/0x08/0x20; the ISR path reads it
 *    and writes the same bits back to clear: 0x104520f0 / 0x10452100), enable mask
 *    0x40060030 (0x104520e0). Interrupt source 0x13 = vector 35 (ICR19, 0x453; raw handler
 *    0x1049113e) -> dispatcher 0x104f94a0 case 0x13 -> 0x104fa928 -> event 0x80000002 with
 *    the status bits -> 0x104fe330: bit 0x20 -> event 0x400001 (operation done).
 *  - 0x104fe398 enables bit 0x20 for event 0x80000002 just before starting the operation.
 * Three engines share the status register: A ctrl +0x80 -> bit 0x20 (0x104fe398),
 * B ctrl +0x100 (+0x104/+0x108 addresses, +0x10c/+0x112 strides) -> bit 0x04 (0x104fe72c),
 * C ctrl +0xc0 (+0xc2..+0xfe) -> bit 0x08 (0x104fe976).
 * Model: a start (bit 14 written) completes after FRN_IMG_LATENCY instructions (default
 * 20000): status |= the engine's bit, its bit 14 cleared. Vector 35 is requested while (status & enable &
 * 0x2c) != 0. Status is write-1-to-clear. The operation itself is not performed (its
 * semantics are not established), except engine A's rectangle fill (mode 0x700). Registers 0x40060000-0x400601ff are kept in a register
 * file (unwritten halfwords read 0xffff as before). FRN_IMG_LOG=1 logs each start with its parameters.
 * FRN_IMG_MODEL=0 disables (registers stay plain RAM, as before).
 */
#include "qemu/osdep.h"
#include "k10d_imgproc.h"
#include "k10d_capture.h"
#include "prime/prime_kernels.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

#define IMG_BASE   0x40060000u
#define IMG_IEN    0x40060030u
#define IMG_STAT   0x40060032u

int k10d_img_on = -1;       /* -1 = not yet read from FRN_IMG_MODEL (k10d_img_enabled) */
static int log_on;
uint16_t k10d_img_stat;    /* exported for k10d_img_irq_fast (k10d_imgproc.h) */
#define img_stat k10d_img_stat
static long latency = 20000;
/* UNCONDITIONAL (d361): the RESCON start gate arms only on +0x1000 bit14 AND +0x0000 bit3, PROVEN
 * against stock font_expand_plane (converts 288x145/144x145 x4 planes) AND Slice #17/18. The former
 * FRN_FORGIVING opt-out (start on bit14 alone) is retired -- no permitting what the hardware cannot. */
static int rc_strict(void)
{
    return 1;
}
/* Three operation engines: start = bit 14 of their control register; completion bit in
 * the shared status register (0x104fe398 / 0x104fe72c / 0x104fe976 enable these bits for
 * event 0x80000002 before starting; 0x104fe330 maps them to events 0x400001/2/3). */
static const struct { uint32_t ctrl; uint16_t bit; char name; } eng[3] = {
    { 0x40060080u, 0x20, 'A' }, { 0x40060100u, 0x04, 'B' }, { 0x400600c0u, 0x08, 'C' },
};
long k10d_img_countdown[3] = { -1, -1, -1 };   /* exported: k10d_img_tick_fast (k10d_imgproc.h) */
static FILE *out;
static void (*st8)(uint32_t, uint8_t);
void k10d_img_set_store(void (*f)(uint32_t, uint8_t)) { st8 = f; }
static uint8_t (*ld8)(uint32_t);
void k10d_img_set_load(uint8_t (*f)(uint32_t)) { ld8 = f; }
/* Register file for 0x40060000-0x400601ff: the emulator's unbacked I/O space reads 0xffff
 * and drops writes, which broke the firmware's read-modify-write of these registers.
 * Halfwords never written keep reading the old default (0xffff). */
static uint16_t regs[0x100]; static uint8_t written[0x100];
static uint32_t r16(uint32_t a) { unsigned i = (a - IMG_BASE) >> 1; return written[i] ? regs[i] : 0xffff; }
static uint32_t r32(uint32_t a) { return (r16(a) << 16) | r16(a + 2); }

/* Resolution converter units at 0x40020000 and 0x400F0000 (Nikon Hacker emulator:
 * Expeed4002IoListener / FrResolutionConverter cover the same two bases). K10D layout,
 * from the firmware: status 0x....1ffe bit 0x8000 and 0x....000e bit 8 (read 0x10452742 /
 * 0x104527a4, cleared by writing the bits back 0x10452780 / 0x104527e2), enables
 * 0x....1ffc and 0x....0010; unit 0 -> event 0x80000011 (irq source 0x17, vector 39),
 * unit 1 -> 0x80000012 (source 0x18, vector 40) -> 0x10504fd4 -> events 0x300001/2.
 * Start: bit 14 of +0x1000 (boot writes 0x406c after the parameters and the enables
 * +0x1ffc = 0x8000, +0x0010 = 0x0008). Model: completion after the same latency sets
 * status +0x1ffe bit 0x8000 (Nikon's FrResolutionConverter also signals with 0x8000);
 * vector 39/40 while (+0x1ffe & +0x1ffc & 0x8000) | (+0x000e & +0x0010 & 8). Status
 * registers are write-1-to-clear. Writes logged under FRN_IMG_LOG. */
#define RC_N 2
static const uint32_t rc_base[RC_N] = { 0x40020000u, 0x400f0000u };
static uint16_t rc_regs[RC_N][0x1000]; static uint8_t rc_written[RC_N][0x1000];
uint16_t k10d_rc_st_hi[RC_N], k10d_rc_st_lo[RC_N];   /* exported: k10d_rc_irq_fast (k10d_imgproc.h) */
_Static_assert(RC_N == K10D_RC_N, "k10d_imgproc.h K10D_RC_N must match RC_N");
long k10d_rc_countdown[RC_N] = { -1, -1 };       /* exported: k10d_img_tick_fast */
static uint16_t rc_get(int u, unsigned off) { unsigned i = off >> 1; return rc_written[u][i] ? rc_regs[u][i] : 0; }
static int rc_unit(uint32_t a);
static uint8_t rc_lut[RC_N][0x400];   /* lookup tables: table j at +0x400 + j*0x100 */
static uint32_t rc_get32(int u, unsigned off) { return ((uint32_t)rc_get(u, off) << 16) | rc_get(u, off + 2); }

/* Byte stores into a converter (the firmware uploads its four 256-byte lookup tables
 * byte by byte at +0x400..+0x7ff, 0x10505268). */
int k10d_img_write8(uint32_t a, uint32_t v)
{
    if (!k10d_img_enabled()) return 0;
    int u = rc_unit(a);
    if (u < 0) return 0;
    unsigned off = a - rc_base[u];
    if (off >= 0x400 && off < 0x800) rc_lut[u][off - 0x400] = (uint8_t)v;
    return 0;
}

/* The converter operation, performed when it completes. Four channels k = 0..3:
 *   in_k  = +0x100c + 8k (32-bit address), out_k = +0x1008 + 8k
 *   rows  = +0x0006, bytes per row = +0x0008, out/in strides = +0x1030 / +0x1032
 *   control +0x1000 bit 0x10: interleave instead (out_0[4x + k] = in_k[x])
 *   out_k[x] = LUT_k[ clamp((sum_j M[k][j] * in_j[x]) >> 8) ]  -- matrix FIRST then per-output LUT
 *   (silicon Slice #20 B_ORD=62 = LUT(M*x) order; M = 4x4 signed 10-bit Q8 at +0x0038, 0x100 = 1.0)
 * Derived from the firmware's font expansion (0x1040bada, glyph atlas for the UI text):
 * 2-bit packed font in all four inputs, LUT_k extracting one bit position (0x10599c94..),
 * identity matrix; the CPU then combines the four planes into glyph pixels. Other uses of
 * the unit (modes, scaling) are not established; this models the per-byte LUT + matrix path. */
/* Planes between the bus and the shared kernels (prime/prime_kernels.c): rows x w bytes at stride. The
 * stride can be smaller than the row (an unset stride defaults to w, an interleaved row is 4w): rows then
 * overlap, as they do on the bus, and a buffer must span (rows - 1) * stride + w bytes. */
static size_t rc_span(uint32_t rows, uint32_t w, uint32_t stride)
{
    return rows ? (size_t)(rows - 1u) * stride + w : 0;
}
static void rc_load(uint8_t *dst, uint32_t a, uint32_t rows, uint32_t w, uint32_t stride)
{
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++) dst[(size_t)y * stride + x] = ld8(a + y * stride + x);
}
static void rc_store(uint32_t a, const uint8_t *src, uint32_t rows, uint32_t w, uint32_t stride)
{
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++) st8(a + y * stride + x, src[(size_t)y * stride + x]);
}
static void rc_perform(int u)
{
    if (!ld8 || !st8) return;
    uint32_t rows = rc_get(u, 0x0006), w = rc_get(u, 0x0008);
    uint32_t so = rc_get(u, 0x1030), si = rc_get(u, 0x1032);   /* output / input stride */
    if (!si) si = w;
    if (!so) so = w;
    if (!rows || !w || rows > 0x1000 || w > 0x2000) return;
    int16_t m[4][4];   /* 4x4 weights: signed 10-bit Q8 (0x100 = 1.0), confirmed on silicon A_SIGN=150/250 */
    {
        uint16_t mr[16];
        for (int i = 0; i < 16; i++) mr[i] = rc_get(u, 0x38 + i * 2);
        prime_rc_matrix(mr, m);
    }
    uint32_t in[4], outp[4];
    int in_on[4], out_on[4];
    for (int k = 0; k < 4; k++) {
        /* An address register left at 0 = channel unused (the post-capture review op only
         * sets channel 0). Writing it anyway hit SDRAM 0x80000000 and wiped the IRQ handler
         * table at 0x8001de28 -> endless vec39. */
        in_on[k] = (rc_get32(u, 0x100c + 8 * k) & 0x3fffffffu) != 0;
        out_on[k] = (rc_get32(u, 0x1008 + 8 * k) & 0x3fffffffu) != 0;
        in[k] = 0x80000000u | (rc_get32(u, 0x100c + 8 * k) & 0x3fffffffu);
        outp[k] = 0x80000000u | (rc_get32(u, 0x1008 + 8 * k) & 0x3fffffffu);
    }
    if (k10d_cap_enabled()) {
        uint16_t ctrl = rc_get(u, 0x1000) & 0x00ffu;
        {   /* FRN_SDRAM_PROFILE engine time, Body #1 (Keel, d362): output-pixel bound, 33.3 ns (1
             * channel) / 77.2 ns (4 channels) per output pixel per engine (2-3 channels unmeasured,
             * interpolated); a downscale is also bound by ~7.8 ns per input pixel. */
            int nin = 0, nout = 0;
            for (int k = 0; k < 4; k++) { nin += in_on[k]; nout += out_on[k]; }
            int nch = nin > nout ? nin : nout;
            if (nch < 1) nch = 1;
            double ns = (nch >= 4 ? 77.2 : 33.3 + (77.2 - 33.3) * (nch - 1) / 3.0) * rows * w;
            if (ctrl == 0x0002u) {
                uint32_t bvr = rc_get(u, 0x000a) ?: 0x0100u, bhr = rc_get(u, 0x000c) ?: 0x0100u;
                double in_px = (double)((rows * bvr) >> 8) * ((w * bhr) >> 8);
                if (7.8 * in_px > ns) ns = 7.8 * in_px;
            }
            k10d_dma_account(u ? K10D_DMA_RC1 : K10D_DMA_RC0, ns);
            uint32_t in_rows = rows;
            if (ctrl == 0x0002u) in_rows = ((rows * (rc_get(u, 0x000a) ?: 0x0100u)) >> 8) + 2u;
            for (int k = 0; k < 4; k++) {
                if (in_on[k]) k10d_dma_touch(in[k], in_rows * si, 0, u ? "RESCON1 read" : "RESCON0 read");
                if (out_on[k]) k10d_dma_touch(outp[k], rows * so, 1, u ? "RESCON1 write" : "RESCON0 write");
            }
        }
        if (ctrl == 0x0002u) {
            /* 2D resize (+000a = V-ratio, +000c = H-ratio, 8.8 fixed; +0002 = V, +0004 = H subpixel
             * start, 8.8). Real Milbeaut M-4 does BILINEAR interpolation on upscale (not nearest-box);
             * for downscale the area-average box is kept (anti-aliasing). Source pos = start + out*ratio. */
            uint32_t vr = rc_get(u, 0x000a) ?: 0x0100u;
            uint32_t hr = rc_get(u, 0x000c) ?: 0x0100u;
            uint32_t sv0 = rc_get(u, 0x0002), sh0 = rc_get(u, 0x0004);
            uint32_t need = prime_rc_resize_in_rows(rows, vr, sv0);
            uint8_t *ib = g_malloc(rc_span(need, si, si)), *ob = g_malloc(rc_span(rows, w, so));
            for (int k = 0; k < 4; k++) {
                if (!in_on[k] || !out_on[k]) continue;
                rc_load(ib, in[k], need, si, si);
                prime_rc_resize(ib, ob, w, rows, si, so, vr, hr, sv0, sh0);
                rc_store(outp[k], ob, rows, w, so);
            }
            g_free(ib); g_free(ob);
            if (log_on && out) {
                fprintf(out, "[rc%d] scaled %ux%u (vr=0x%x hr=0x%x)\n", u, w, rows, vr, hr);
            }
            return;
        }
        if (ctrl == 0x0004u) {
            /* 3x3 spatial convolution filter (+0038..+004c, / 256, in-place safe) */
            int16_t k3[9] = {
                (int16_t)rc_get(u, 0x38), (int16_t)rc_get(u, 0x3a), (int16_t)rc_get(u, 0x3c),
                (int16_t)rc_get(u, 0x40), (int16_t)rc_get(u, 0x42), (int16_t)rc_get(u, 0x44),
                (int16_t)rc_get(u, 0x48), (int16_t)rc_get(u, 0x4a), (int16_t)rc_get(u, 0x4c),
            };
            uint8_t *tmp = g_malloc((size_t)w * rows);
            uint8_t *ib = g_malloc(rc_span(rows, w, si)), *ob = g_malloc(rc_span(rows, w, so));
            for (int ch = 0; ch < 4; ch++) {
                if (!in_on[ch] || !out_on[ch]) continue;
                rc_load(ib, in[ch], rows, w, si);
                prime_rc_conv3x3(ib, ob, w, rows, si, so, k3, tmp);
                rc_store(outp[ch], ob, rows, w, so);
            }
            g_free(tmp); g_free(ib); g_free(ob);
            if (log_on && out) {
                fprintf(out, "[rc%d] filtered 3x3 %ux%u\n", u, w, rows);
            }
            return;
        }
    }
    if (rc_get(u, 0x1000) & 0x10) {
        /* interleave: out0[4x + k] = in_k[x] (the font's second pass packs the four expanded
         * pixel planes into one 8-bit-per-pixel row; output stride = 4 x input). */
        if (!out_on[0]) return;
        uint8_t *ib[4] = { 0 }, *ob = g_malloc(rc_span(rows, 4 * w, so));
        for (int k = 0; k < 4; k++)
            if (in_on[k]) { ib[k] = g_malloc(rc_span(rows, w, si)); rc_load(ib[k], in[k], rows, w, si); }
        prime_rc_interleave((const uint8_t *const *)ib, ob, w, rows, si, so);
        rc_store(outp[0], ob, rows, 4 * w, so);
        for (int k = 0; k < 4; k++) g_free(ib[k]);
        g_free(ob);
        if (log_on && out) fprintf(out, "[rc%d] interleaved %ux%u x 4 planes\n", u, w, rows);
        return;
    }
    {
        uint8_t *ib[4] = { 0 }, *ob[4] = { 0 };
        for (int k = 0; k < 4; k++) {
            if (in_on[k]) { ib[k] = g_malloc(rc_span(rows, w, si)); rc_load(ib[k], in[k], rows, w, si); }
            if (out_on[k]) ob[k] = g_malloc(rc_span(rows, w, so));
        }
        prime_rc_mat_lut((const uint8_t *const *)ib, ob, w, rows, si, so, m, rc_lut[u]);
        for (int k = 0; k < 4; k++) {
            if (ob[k]) rc_store(outp[k], ob[k], rows, w, so);
            g_free(ib[k]); g_free(ob[k]);
        }
    }
    if (log_on && out) fprintf(out, "[rc%d] converted %ux%u bytes x 4 planes\n", u, w, rows);
}
static int rc_unit(uint32_t a) { for (int u = 0; u < RC_N; u++) if (a - rc_base[u] < 0x2000) return u; return -1; }

int k10d_img_enabled_init(void)
{
    if (k10d_img_on < 0) {
        const char *s = getenv("FRN_IMG_MODEL"); k10d_img_on = !(s && s[0] == '0');
        log_on = getenv("FRN_IMG_LOG") != NULL;
        const char *l = getenv("FRN_IMG_LATENCY"); if (l) latency = strtol(l, NULL, 0);
    }
    return k10d_img_on;
}

int k10d_img_read16(uint32_t a, uint32_t *v)
{
    if (!k10d_img_enabled()) return 0;
    int u = rc_unit(a);
    if (u >= 0) {
        unsigned off = a - rc_base[u], i = off >> 1;
        if (off == 0x1ffe) { *v = k10d_rc_st_hi[u]; return 1; }
        if (off == 0x000e) { *v = k10d_rc_st_lo[u]; return 1; }
        if (!rc_written[u][i]) return 0;
        *v = rc_regs[u][i]; return 1; }
    if (a < IMG_BASE || a >= IMG_BASE + 0x200) return 0;
    if (a == IMG_STAT) { *v = img_stat; return 1; }
    unsigned i = (a - IMG_BASE) >> 1;
    if (!written[i]) return 0;
    *v = regs[i];
    return 1;
}
int k10d_img_read32(uint32_t a, uint32_t *v)
{
    if (!k10d_img_enabled()) return 0;
    int u = rc_unit(a);
    if (u >= 0) { unsigned i = (a - rc_base[u]) >> 1;
        if (!rc_written[u][i] && !rc_written[u][i + 1]) return 0;
        *v = ((uint32_t)(rc_written[u][i] ? rc_regs[u][i] : 0xffff) << 16) | (rc_written[u][i + 1] ? rc_regs[u][i + 1] : 0xffff);
        return 1; }
    if (a < IMG_BASE || a >= IMG_BASE + 0x200) return 0;
    unsigned i = (a - IMG_BASE) >> 1;
    if (!written[i] && !written[i + 1]) return 0;
    *v = r32(a);
    return 1;
}

/* Called after the store has been made to RAM. ram16 reads the stored halfword. */
int k10d_img_write16(uint32_t a, uint32_t v, FILE *log, uint32_t (*ram16)(uint32_t), uint32_t (*ram32)(uint32_t))
{
    if (!k10d_img_enabled()) return 0;
    out = log;
    int u = rc_unit(a);
    if (u >= 0) {
        unsigned off = a - rc_base[u], i = off >> 1;
        if (off == 0x1ffe) { k10d_rc_st_hi[u] &= ~(uint16_t)v; return 1; }
        if (off == 0x000e) { k10d_rc_st_lo[u] &= ~(uint16_t)v; return 1; }
        rc_regs[u][i] = (uint16_t)v; rc_written[u][i] = 1;
        /* RESCON start gate. Forgiving: start on +0x1000 bit14 alone (legacy). Strict (default):
         * mirror real silicon -- arm only when BOTH run bits are set, +0x1000 bit14 (0x4000) AND
         * +0x0000 bit3 (0x0008). Stock arms +0x1000 FIRST then +0x0000 bit3 SECOND (ALL modes:
         * font/resize/3x3, per prime_rescon_sched_arm_ch), so re-check on either write. Slice #17
         * set 0x4000 + 0x8000 (bit15, NOT bit3) -> never arms -> hangs RED like silicon; every stock
         * mode + Slice #18 set both -> GREEN. (The additional non-zero V/H-step requirement is held
         * until confirmed the font mode also sets +0x000a/c -- bit3 alone already reproduces #17.) */
        if (off == 0x1000 || off == 0x0000) {
            int armed = rc_strict()
                ? ((rc_get(u, 0x1000) & 0x4000) && (rc_get(u, 0x0000) & 0x0008))
                   /* REVERTED d361: a bit15 (core-enable) requirement was a MISDIAGNOSIS -- stock
                    * font_expand_plane arms with +0x0000=0x000f (bit3, bit15 CLEAR) and completes on
                    * silicon; stock's boot does set_run(0) (+0x0000<-0x00ef) and NEVER set_run(1), so
                    * bit15 is never set. Requiring it DEADLOCKED stock font rendering. The real arm
                    * condition is bit14 + bit3 only. (Slice #19's silicon ok=0 was plane_sel +0x1004
                    * =0x3210 vs stock 0x0123 and +0x1034/36=16 vs 0, NOT bit15.) */
                : (off == 0x1000 && (v & 0x4000));
            if (armed) k10d_rc_countdown[u] = latency;
        }
        if (log_on) fprintf(out, "[rc%d] +%04x <- %04x\n", u, off, v & 0xffff);
        return 0;
    }
    if (a == IMG_STAT) { img_stat &= ~(uint16_t)v; return 1; }          /* write-1-to-clear */
    if (a >= IMG_BASE && a < IMG_BASE + 0x200) {
        unsigned i = (a - IMG_BASE) >> 1; regs[i] = (uint16_t)v; written[i] = 1;
    }
    for (int k = 0; k < 3; k++) {
        if (a != eng[k].ctrl || !(v & 0x4000)) continue;
        k10d_img_countdown[k] = latency;
        /* Engine A, mode 0x700 = rectangle fill with the low byte of the control word:
         * destination +0x98, destination stride +0x8e, width +0x90, height +0x92 (bytes /
         * rows). The firmware clears each display back buffer this way before a redraw
         * (Y = 0x00, Cb/Cr = 0x80, alpha plane = 0x00). */
        /* Engine A, mode 0x000 = bit extract: each source row is read as 32-bit big-endian
         * words; the bits selected by the mask +0x84 are packed densely (MSB first) into the
         * destination (source +0x94 / stride +0x8c, destination +0x98 / stride +0x8e,
         * destination bytes per row +0x90, rows +0x92). The font loader 0x1040bf20 uses it
         * with masks 0xaaaaaaaa / 0x55555555 to split 2-bit pixels into high/low bit planes. */
        if (k == 0 && (v & 0x0f00) == 0x0000 && st8 && ld8) {
            uint32_t src = 0x80000000u | (r32(IMG_BASE + 0x94) & 0x3fffffffu);
            uint32_t dst = 0x80000000u | (r32(IMG_BASE + 0x98) & 0x3fffffffu);
            uint32_t sstr = r16(IMG_BASE + 0x8c) & 0x1ff0, dstr = r16(IMG_BASE + 0x8e) & 0x1ff0;
            uint32_t w = r16(IMG_BASE + 0x90) & 0x1fff, h = r16(IMG_BASE + 0x92) & 0xfff, mask = r32(IMG_BASE + 0x84);
            if (mask && w && h && sstr && dstr && w <= dstr)
                for (uint32_t y = 0; y < h; y++) {
                    uint32_t sp = src + y * sstr, acc = 0, nb = 0, dx = 0;
                    while (dx < w) {
                        uint32_t word = (uint32_t)ld8(sp) << 24 | ld8(sp + 1) << 16 | ld8(sp + 2) << 8 | ld8(sp + 3);
                        sp += 4;
                        for (int b = 31; b >= 0 && dx < w; b--) {
                            if (!(mask >> b & 1)) continue;
                            acc = (acc << 1) | (word >> b & 1);
                            if (++nb == 8) { st8(dst + y * dstr + dx++, (uint8_t)acc); acc = 0; nb = 0; }
                        }
                    }
                }
            if (log_on) fprintf(out, "[img] A bit-extract mask %08x %ux%u\n", mask, w, h);
        }
        if (k10d_cap_enabled() && k == 0 && (v & 0x0f00) == 0x0600 && st8 && ld8) {
            /* Engine A, mode 0x600 = rectangle copy (src -> dst, used for LCD quick-review & playback) */
            uint32_t src = 0x80000000u | (r32(IMG_BASE + 0x94) & 0x3fffffffu);
            uint32_t dst = 0x80000000u | (r32(IMG_BASE + 0x98) & 0x3fffffffu);
            uint32_t sstr = r16(IMG_BASE + 0x8c) & 0x1ff0, dstr = r16(IMG_BASE + 0x8e) & 0x1ff0;
            uint32_t w = r16(IMG_BASE + 0x90) & 0x1fff, h = r16(IMG_BASE + 0x92) & 0xfff;
            if (w && h && sstr && dstr && w <= sstr && w <= dstr) {
                for (uint32_t y = 0; y < h; y++) {
                    for (uint32_t x = 0; x < w; x++) {
                        st8(dst + y * dstr + x, ld8(src + y * sstr + x));
                    }
                }
            }
            if (log_on) fprintf(out, "[img] A rect-copy %ux%u 0x%08x -> 0x%08x\n", w, h, src, dst);
        }
        if (k == 0 && (v & 0x0f00) == 0x0700 && st8) {
            uint32_t dst = 0x80000000u | (r32(IMG_BASE + 0x98) & 0x3fffffffu);
            uint32_t stride = r16(IMG_BASE + 0x8e) & 0x1ff0, w = r16(IMG_BASE + 0x90) & 0x1fff,
                     h = r16(IMG_BASE + 0x92) & 0xfff;
            if (stride && w && h && w <= stride)
                for (uint32_t y = 0; y < h; y++)
                    for (uint32_t x = 0; x < w; x++) st8(dst + y * stride + x, v & 0xff);
        }
        if (k10d_cap_enabled() && k == 1 && st8 && ld8) {
            /* Engine B (0x40060100..0112): hardware 2D dihedral rotation/mirror (Body #2 d364).
             * imgp_sched_b_start sets addr0 to bottom row for op=1/3 and addr1 to bottom row
             * for op=1/2/4/6; reconstruct top-row pointers before transforming via prime_imgp_b_xform. */
            uint16_t mode = (uint16_t)(v & 0x001fu);
            unsigned op = (mode >> 2) & 7u, sub = mode & 3u;
            uint32_t a0 = 0x80000000u | (r32(IMG_BASE + 0x104) & 0x3ffffff0u);
            uint32_t a1 = 0x80000000u | (r32(IMG_BASE + 0x108) & 0x3ffffff0u);
            uint32_t s0 = r16(IMG_BASE + 0x10c) & 0x1ff0u;
            uint32_t s1 = r16(IMG_BASE + 0x10e) & 0x1ff0u;
            uint32_t w  = r16(IMG_BASE + 0x110) & 0x1ff0u;
            uint32_t h  = r16(IMG_BASE + 0x112) & 0x1ff0u;
            uint32_t ow = (op < 4u) ? h : w;
            uint32_t oh = (op < 4u) ? ((sub == 1u) ? (w >> 1) : w) : h;
            if (w && h && s0 && s1 && ow && oh && w <= s0 && ow <= s1 && w <= 4096u && h <= 4096u) {
                uint32_t src_top = (op == 1u || op == 3u) ? (a0 - (h - 1u) * s0) : a0;
                uint32_t dst_top = (op == 1u || op == 2u || op == 4u || op == 6u) ? (a1 - (oh - 1u) * s1) : a1;
                uint8_t *ib = g_malloc(rc_span(h, w, s0));
                uint8_t *ob = g_malloc(rc_span(oh, ow, s1));
                rc_load(ib, src_top, h, w, s0);
                /* Preload the destination: a transform the kernel does not implement (op 7) writes nothing,
                 * and those bytes must stay as they are in memory, not become uninitialised heap. */
                rc_load(ob, dst_top, oh, ow, s1);
                prime_imgp_b_xform(mode, ib, ob, w, h, s0, s1);
                rc_store(dst_top, ob, oh, ow, s1);
                g_free(ib); g_free(ob);
            }
        }
        if (k10d_cap_enabled() && k == 2 && st8 && ld8) {
            /* Engine C (0x400600C0..00FE): 12-bit BE packed Bayer arithmetic/filter (Body #2 d364). */
            uint16_t mode = (uint16_t)(v & 0x00ffu);
            uint32_t w  = r16(IMG_BASE + 0xc2) & 0x1ff8u;
            uint32_t h  = r16(IMG_BASE + 0xc4) & 0x0ffeu;
            uint32_t s0 = r16(IMG_BASE + 0xc6) & 0x1ff0u;
            uint32_t s1 = r16(IMG_BASE + 0xc8) & 0x1ff0u;
            uint32_t sd = r16(IMG_BASE + 0xca) & 0x1ff0u;
            uint32_t a0 = r32(IMG_BASE + 0xcc) & 0x3ffffff0u;
            uint32_t a1 = r32(IMG_BASE + 0xd0) & 0x3ffffff0u;
            uint32_t ad = r32(IMG_BASE + 0xd4) & 0x3ffffff0u;
            uint16_t d8 = r16(IMG_BASE + 0xd8) & 0x0003u;
            uint16_t da[4] = { r16(IMG_BASE + 0xda), r16(IMG_BASE + 0xdc), r16(IMG_BASE + 0xde), r16(IMG_BASE + 0xe0) };
            uint16_t e2[4] = { r16(IMG_BASE + 0xe2), r16(IMG_BASE + 0xe4), r16(IMG_BASE + 0xe6), r16(IMG_BASE + 0xe8) };
            uint16_t ea = r16(IMG_BASE + 0xea) & 0x0fffu;
            if (!s0) s0 = w;
            if (!s1) s1 = w;
            if (!sd) sd = w;
            if (w && h && a0 && w <= 4096u && h <= 4096u && w <= s0 && w <= sd) {
                uint32_t bw = (w * 3u) >> 1;
                uint32_t sb0 = (s0 * 3u) >> 1, sb1 = (s1 * 3u) >> 1, sbd = (sd * 3u) >> 1;
                uint8_t *ib0 = g_malloc(rc_span(h, bw, sb0));
                uint8_t *ib1 = (a1 && w <= s1) ? g_malloc(rc_span(h, bw, sb1)) : NULL;
                uint8_t *ob  = ad ? g_malloc(rc_span(h, bw, sbd)) : NULL;
                uint16_t *scr = (mode == 2u || mode == 5u || mode == 6u) ? g_malloc((size_t)w * h * 2u) : NULL;
                rc_load(ib0, 0x80000000u | a0, h, bw, sb0);
                if (ib1) rc_load(ib1, 0x80000000u | a1, h, bw, sb1);
                /* Preload the destination: modes the kernel does not implement (0x04, 0x07, 0x80, ...) write
                 * nothing, and those bytes must stay as they are in memory, not become uninitialised heap. */
                if (ob) rc_load(ob, 0x80000000u | ad, h, bw, sbd);
                uint16_t cnt = prime_imgp_c_raw12(mode, d8, ib0, ib1, ob, w, h, s0, s1, sd, da, e2, ea, scr);
                if (mode == 0x03u || mode == 0x83u) {
                    regs[0xf4u >> 1] = cnt; written[0xf4u >> 1] = 1;
                } else if (ob) {
                    rc_store(0x80000000u | ad, ob, h, bw, sbd);
                }
                g_free(ib0); g_free(ib1); g_free(ob); g_free(scr);
            }
        }
        if (log_on && k == 0)
            fprintf(out, "[img] start A ctrl=%04x f82=%04x w84=%08x w88=%08x stride %04x/%04x "
                         "size %04x/%04x addr %08x -> %08x opt=%04x ien=%04x\n",
                    v & 0xffff, r16(IMG_BASE + 0x82), r32(IMG_BASE + 0x84), r32(IMG_BASE + 0x88),
                    r16(IMG_BASE + 0x8c), r16(IMG_BASE + 0x8e), r16(IMG_BASE + 0x90),
                    r16(IMG_BASE + 0x92), r32(IMG_BASE + 0x94), r32(IMG_BASE + 0x98),
                    r16(IMG_BASE + 0x9c), r16(IMG_IEN));
        else if (log_on) {
            fprintf(out, "[img] start %c ctrl=%04x regs:", eng[k].name, v & 0xffff);
            for (uint32_t r = eng[k].ctrl + 2; r < eng[k].ctrl + 0x40; r += 2) fprintf(out, " %04x", r16(r));
            fprintf(out, " ien=%04x\n", r16(IMG_IEN));
        }
        (void)ram16; (void)ram32;
    }
    return 0;   /* the store itself stays (RAM-backed registers) */
}

/* Once per instruction. Returns 1 when the operation completes this instruction
 * (the caller clears bit 14 of the control register). */
int k10d_img_tick(void)
{
    int done = 0;
    for (int k = 0; k < 3; k++) {
        if (k10d_img_countdown[k] < 0 || --k10d_img_countdown[k] > 0) continue;
        k10d_img_countdown[k] = -1;
        img_stat |= eng[k].bit;
        regs[(eng[k].ctrl - IMG_BASE) >> 1] &= ~0x4000;   /* start bit self-clears */
        if (log_on && out) fprintf(out, "[img] operation %c complete: status=%04x\n", eng[k].name, img_stat);
        done = 1;
    }
    for (int u = 0; u < RC_N; u++) {
        if (k10d_rc_countdown[u] < 0 || --k10d_rc_countdown[u] > 0) continue;
        k10d_rc_countdown[u] = -1;
        k10d_rc_st_hi[u] |= 0x8000;
        rc_regs[u][0x1000 >> 1] &= ~0x4000;            /* start bit self-clears */
        rc_perform(u);
        if (log_on && out) fprintf(out, "[rc%d] operation complete\n", u);
        done = 1;
    }
    return done;
}

/* Vector for resolution-converter unit u (39 or 40) while an enabled status bit pends. */
int k10d_rc_irq(int u)
{
    if (!k10d_img_enabled() || u < 0 || u >= RC_N) return 0;
    return ((k10d_rc_st_hi[u] & rc_get(u, 0x1ffc) & 0x8000) | (k10d_rc_st_lo[u] & rc_get(u, 0x0010) & 8)) != 0;
}

/* Level: vector 35 while an enabled status bit is pending. */
int k10d_img_irq(void)
{
    return k10d_img_enabled() && (img_stat & r16(IMG_IEN) & 0x2c) != 0;
}
