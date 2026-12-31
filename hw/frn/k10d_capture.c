/*
 * K10D Milbeaut M-4 Capture, Deinterlace, B2Y Develop, RAW (PEF/DNG) and JPEG Codec Model.
 *
 * Models the K10D Milbeaut M-4 imaging pipeline blocks (opt-in via
 * FRN_CAP_MODEL=1; default single-CPU mode stays byte-for-byte identical):
 *   - 0x40000000..0x4000ffff (vec 36, ICR20 @ 0x454): CCD/AFE 4-ch 2-field readout & OB
 *   - 0x400d0000..0x400dffff (vec 42, ICR26 @ 0x45a): 2-field CCD deinterlace -> 12-bit RAW
 *   - 0x40100000 / 0x40128000 (vec 34, ICR18 @ 0x452): B2Y Bayer->YCbCr 4:2:2 develop
 *   - 0x400a0000..0x400affff (vec 37, ICR21 @ 0x455): Image filter/scale engine
 *   - 0x40030000..0x4003ffff (vec 38, ICR22 @ 0x456): JPEG codec (encode / AnalyzeMarker / decode)
 *   - 0x400e0000..0x400effff (vec 44, ICR28 @ 0x45c): RAW PEF/DNG codec
 *
 * Synthetic sensor input: crisp 10MP (3936x2624) 12-bit RGGB SMPTE color bars + greyscale
 * ramp + border frame, or a user-supplied raw frame via FRN_SRAW=<file> (16-bit LE or
 * 12-bit big-endian packed).
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include <setjmp.h>
#ifdef CONFIG_VNC_JPEG
#include <jpeglib.h>
#endif
#include "k10d_capture.h"
#include "prime/prime_kernels.h"
#include "hw/frn/frn_env.h"

/* Direct SDRAM backing pointer from hw/frn/k10d.c (256 MiB at 0x80000000) */
extern uint8_t *k10d_host_sdram;
#define CAP_SDRAM_SIZE 0x10000000u

int k10d_cap_on = -1;      /* -1 = not yet read from FRN_CAP_MODEL (k10d_cap_enabled) */
static int cap_log = 0;
static uint8_t (*cap_ld8)(uint32_t);
static void (*cap_st8)(uint32_t, uint8_t);

/* Optional external sensor-raw frame (FRN_SRAW) */
static uint8_t *sraw_buf = NULL;
static size_t sraw_len = 0;
static int sraw_loaded = 0;
static int sraw_shift = 0; /* per-file right-shift for 14-bit (2) / 16-bit (4) u16 LE inputs */

/* Sparse 64 KiB register banks for Milbeaut M-4 capture/develop/codec blocks */
#define CAP_BANK_SIZE 0x10000u
static uint8_t bank_4000[CAP_BANK_SIZE], wr_4000[CAP_BANK_SIZE];
static uint8_t bank_4003[CAP_BANK_SIZE], wr_4003[CAP_BANK_SIZE];
static uint8_t bank_4009[CAP_BANK_SIZE], wr_4009[CAP_BANK_SIZE];
static uint8_t bank_400a[CAP_BANK_SIZE], wr_400a[CAP_BANK_SIZE];
static uint8_t bank_400d[CAP_BANK_SIZE], wr_400d[CAP_BANK_SIZE];
static uint8_t bank_400e[CAP_BANK_SIZE], wr_400e[CAP_BANK_SIZE];
static uint8_t bank_4010[CAP_BANK_SIZE], wr_4010[CAP_BANK_SIZE];
static uint8_t bank_4012[CAP_BANK_SIZE], wr_4012[CAP_BANK_SIZE];

/* Active countdowns (in main-CPU instructions) */
static int ccd_cd[4] = { -1, -1, -1, -1 }; /* 0x4000c200/c300/c400/c500 (vec 36) */
static int ob_cd[2]  = { -1, -1 };         /* 0x40004006 / 0x40008006 (vec 36) */
static int deint_cd  = -1;                 /* 0x400d0000 CCD deinterlace (vec 42) */
static int b2y_cd    = -1;                 /* 0x4010/0x40128 B2Y develop (vec 34) */
static int flt_cd    = -1;                 /* 0x400a0000 filter/scale (vec 37) */
static int raw_cd    = -1;                 /* 0x400e0000 RAW codec (vec 44) */
static int jpg_cd    = -1;                 /* 0x40030000 JPEG codec (vec 38) */
static int cap_seen_ccd = 0;
static uint32_t deint_pass0_dst = 0;

static uint8_t *cap_sdram_ptr(uint32_t addr, uint32_t len)
{
    if (!k10d_host_sdram) return NULL;
    /*
     * Real Milbeaut M-4 PRIME DMA registers hold 30-bit physical SDRAM offsets
     * (0x00000000..0x0fffffff), NOT unmasked FR30 CPU virtual addresses
     * (0x80000000..0x8fffffff). Every stock DMA address setter masks with
     * 0x3ffffff0 (or 0x3fffffff for 0x40128104):
     *   - img_engine_400d_set_reg_0024/0028 (0x1044d192, 0x1044d1b6)
     *   - prime_sensor_fe_set_reg_8104/8204/8208/820c (0x1044d734..0x1044d96e)
     *   - prime_jpeg_dma_1045302c/3050/3074/30cc (0x1045302c..0x104530cc)
     *   - prime_isp_sub_27a8_driver 0x4009000c/0010 (0x3ffffff0)
     * Reject any out-of-range / unmasked address (>= 256 MiB SDRAM).
     */
    if (addr >= CAP_SDRAM_SIZE || len > CAP_SDRAM_SIZE - addr) {
        if (cap_log) {
            fprintf(stderr,
                    "[cap] STRICT: DMA addr 0x%08x (len %u) outside 256 MiB physical SDRAM\n",
                    addr, len);
        }
        return NULL;
    }
    return k10d_host_sdram + addr;
}

static uint8_t *cap_bank(uint32_t a, uint32_t *off, uint8_t **wr_out)
{
    uint32_t hi = a & 0xffff0000u;
    *off = a & 0xffffu;
    switch (hi) {
    case 0x40000000u: if (wr_out) *wr_out = wr_4000; return bank_4000;
    case 0x40030000u: if (wr_out) *wr_out = wr_4003; return bank_4003;
    case 0x40090000u: if (wr_out) *wr_out = wr_4009; return bank_4009;
    case 0x400a0000u: if (wr_out) *wr_out = wr_400a; return bank_400a;
    case 0x400d0000u: if (wr_out) *wr_out = wr_400d; return bank_400d;
    case 0x400e0000u: if (wr_out) *wr_out = wr_400e; return bank_400e;
    case 0x40100000u: if (wr_out) *wr_out = wr_4010; return bank_4010;
    case 0x40120000u: if (wr_out) *wr_out = wr_4012; return bank_4012;
    default: return NULL;
    }
}

static int cap_is_status_reg(uint32_t a)
{
    return (a == 0x4000c212u || a == 0x4000c312u || a == 0x4000c412u || a == 0x4000c512u ||
            a == 0x40004006u || a == 0x40008006u || a == 0x40000006u ||
            a == 0x4003000fu || a == 0x40030402u || a == 0x40030ff6u ||
            a == 0x40030007u || a == 0x40030008u || a == 0x40030009u || a == 0x4003000au ||
            a == 0x4003000bu || a == 0x4003000cu || a == 0x4003000du ||
            a == 0x40090002u || a == 0x40090004u || a == 0x40090006u ||
            a == 0x40090034u || a == 0x40090036u ||
            a == 0x400a0032u || a == 0x400d0006u || a == 0x400e0016u ||
            a == 0x40128004u);
}

static inline uint16_t b_rd16(const uint8_t *b, uint32_t o)
{
    return (uint16_t)(((uint16_t)b[o] << 8) | b[o + 1]);
}
static inline uint32_t b_rd32(const uint8_t *b, uint32_t o)
{
    return ((uint32_t)b[o] << 24) | ((uint32_t)b[o + 1] << 16) |
           ((uint32_t)b[o + 2] << 8) | b[o + 3];
}
static inline void b_wr16(uint8_t *b, uint32_t o, uint16_t v)
{
    b[o] = (uint8_t)(v >> 8);
    b[o + 1] = (uint8_t)(v & 0xffu);
}
static inline int sxt(uint32_t v, int bits)
{
    uint32_t sign = 1u << (bits - 1);
    uint32_t mask = (1u << bits) - 1u;
    v &= mask;
    return (v & sign) ? (int)(v | ~mask) : (int)v;
}

static void cap_load_sraw_once(void)
{
    if (sraw_loaded) return;
    sraw_loaded = 1;
    const char *p = getenv("FRN_SRAW");
    if (!p || !*p) return;
    FILE *f = fopen(p, "rb");
    if (!f) {
        fprintf(stderr, "[cap] FRN_SRAW open failed: %s\n", p);
        return;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz > 0 && sz <= 64 * 1024 * 1024) {
        sraw_buf = g_malloc((size_t)sz);
        if (fread(sraw_buf, 1, (size_t)sz, f) == (size_t)sz) {
            sraw_len = (size_t)sz;
            uint16_t max_u16 = 0;
            for (size_t i = 0; i + 1u < sraw_len; i += 2u) {
                uint16_t v = (uint16_t)(sraw_buf[i] | ((uint16_t)sraw_buf[i + 1u] << 8));
                if (v > max_u16) max_u16 = v;
            }
            sraw_shift = (max_u16 > 16383u) ? 4 : (max_u16 > 4095u) ? 2 : 0;
            fprintf(stderr, "[cap] loaded FRN_SRAW %s (%zu bytes, u16_shift=%d)\n", p, sraw_len, sraw_shift);
        } else {
            g_free(sraw_buf);
            sraw_buf = NULL;
        }
    }
    fclose(f);
}

/* ---- Synthetic 12-bit RGGB Bayer test chart (SMPTE bars + ramp + frame) ---- */
uint16_t frn_synth_bayer(uint32_t x, uint32_t y, uint32_t w, uint32_t h)
{
    /* Active 3872x2592 crop sits around x=[32..3904), y=[16..2608) */
    static const uint16_t bars[7][3] = {
        /* Linear 12-bit RGB (pre-compensated for K10D daylight WB R=1.64, G=1.0, B=1.125) */
        { 1800, 2950, 2620 }, /* White */
        { 1800, 2950,  160 }, /* Yellow */
        {  140, 2950, 2620 }, /* Cyan */
        {  140, 2950,  160 }, /* Green */
        { 1800,  160, 2620 }, /* Magenta */
        { 1800,  160,  160 }, /* Red */
        {  140,  160, 2620 }, /* Blue */
    };
    uint32_t r, g, b;
    /* Crisp white border around active frame */
    if (x < 64 || x >= w - 64 || y < 48 || y >= h - 48) {
        r = 1400; g = 2300; b = 2040;
    } else if (y < (h * 3u) / 4u) {
        uint32_t bar = ((x - 64) * 7u) / (w - 128);
        if (bar > 6) bar = 6;
        r = bars[bar][0];
        g = bars[bar][1];
        b = bars[bar][2];
        /* Subtle center cross-hair in neutral white for visual framing verification */
        int dx = (int)x - (int)(w / 2);
        int dy = (int)y - (int)(h / 2);
        if ((dx >= -4 && dx <= 4 && dy >= -140 && dy <= 140) ||
            (dy >= -4 && dy <= 4 && dx >= -140 && dx <= 140)) {
            r = 1800; g = 2950; b = 2620;
        }
    } else {
        /* Bottom 25%: smooth horizontal greyscale ramp */
        uint32_t t = ((x - 64) * 2800u) / (w - 128);
        r = (t * 156u) >> 8;
        g = t;
        b = (t * 227u) >> 8;
    }
    /* RGGB CFA: even y -> R, G; odd y -> G, B */
    uint32_t v;
    if ((y & 1u) == 0) {
        v = (x & 1u) == 0 ? r : g;
    } else {
        v = (x & 1u) == 0 ? g : b;
    }
    return (uint16_t)(v > 4095u ? 4095u : v);
}

/*
 * Shared FRN_SRAW / synthetic Bayer row provider (12-bit unpacked u16 per pixel).
 * Accepts the K10D FRN_SRAW contract (16-bit LE or 12-bit BE packed) at either native (w x h)
 * or K10D 10MP (3936 x 2624, resampled preserving RGGB Bayer phase so the same raw files feed
 * both -M k10d and -M k100d); falls back to frn_synth_bayer() when FRN_SRAW is unset.
 */
void frn_sraw_row_u16(uint32_t y, uint32_t w, uint32_t h, uint16_t *out)
{
    cap_load_sraw_once();
    size_t u16_len = (size_t)w * h * 2u;
    size_t p12_str = (size_t)((w * 3u) / 2u);
    size_t p12_len = p12_str * h;
    const uint32_t kw = 3936u, kh = 2624u;
    size_t k_u16 = (size_t)kw * kh * 2u;
    size_t k_p12_str = (size_t)((kw * 3u) / 2u);
    size_t k_p12 = k_p12_str * kh;

    if (sraw_buf && sraw_len == u16_len) {
        const uint8_t *src = sraw_buf + (size_t)y * w * 2u;
        for (uint32_t x = 0; x < w; x++) {
            uint16_t p = (uint16_t)(src[x * 2u] | ((uint16_t)src[x * 2u + 1u] << 8));
            out[x] = (uint16_t)(p >> sraw_shift);
        }
        return;
    }
    if (sraw_buf && sraw_len == p12_len) {
        const uint8_t *src = sraw_buf + (size_t)y * p12_str;
        for (uint32_t x = 0; x + 1u < w; x += 2u) {
            uint32_t o = (x >> 1) * 3u;
            out[x]      = (uint16_t)(((uint16_t)src[o] << 4) | (src[o + 1u] >> 4));
            out[x + 1u] = (uint16_t)(((uint16_t)(src[o + 1u] & 0x0fu) << 8) | src[o + 2u]);
        }
        return;
    }
    if (sraw_buf && (sraw_len == k_u16 || sraw_len == k_p12)) {
        /* K10D 3936x2624 raw carries OB/clamp columns at x>=3896 and dark OB rows at y>=2616;
         * resample from the active 3896x2616 region only, preserving RGGB Bayer phase. */
        const uint32_t kaw = 3896u, kah = 2616u;
        uint32_t sy = ((y * kah / h) & ~1u) | (y & 1u);
        if (sy >= kah) sy -= 2u;
        if (sraw_len == k_u16) {
            const uint8_t *src = sraw_buf + (size_t)sy * kw * 2u;
            for (uint32_t x = 0; x < w; x++) {
                uint32_t sx = ((x * kaw / w) & ~1u) | (x & 1u);
                if (sx >= kaw) sx -= 2u;
                uint16_t p = (uint16_t)(src[sx * 2u] | ((uint16_t)src[sx * 2u + 1u] << 8));
                out[x] = (uint16_t)(p >> sraw_shift);
            }
        } else {
            const uint8_t *src = sraw_buf + (size_t)sy * k_p12_str;
            for (uint32_t x = 0; x < w; x++) {
                uint32_t sx = ((x * kaw / w) & ~1u) | (x & 1u);
                if (sx >= kaw) sx -= 2u;
                uint32_t o = (sx >> 1) * 3u;
                out[x] = (sx & 1u) == 0
                    ? (uint16_t)(((uint16_t)src[o] << 4) | (src[o + 1u] >> 4))
                    : (uint16_t)(((uint16_t)(src[o + 1u] & 0x0fu) << 8) | src[o + 2u]);
            }
        }
        return;
    }
    if (sraw_buf) {
        static int warned;
        if (!warned++) {
            fprintf(stderr, "[cap] FRN_SRAW size %zu does not match %ux%u (u16=%zu, p12=%zu) or 3936x2624\n",
                    sraw_len, w, h, u16_len, p12_len);
        }
    }
    for (uint32_t x = 0; x < w; x++) {
        out[x] = frn_synth_bayer(x, y, w, h);
    }
}

/* ---- 0x400d0000: 2-field CCD deinterlace -> 12-bit big-endian packed RAW ---- */
static void cap_deint_exec(void)
{
    cap_load_sraw_once();
    uint32_t w = b_rd16(bank_400d, 0x0020u);       /* 0x0f60 = 3936 */
    uint32_t h_half = b_rd16(bank_400d, 0x0010u);  /* 0x0520 = 1312 */
    uint32_t dst0 = b_rd32(bank_400d, 0x0024u);
    uint32_t dst1 = b_rd32(bank_400d, 0x0028u);
    if (!w || !h_half || w > 8192 || h_half > 4096) return;
    uint32_t stride = (w * 3u) / 2u;               /* 5904 bytes/line */
    uint32_t step = (dst1 > dst0) ? (dst1 - dst0) : (stride * 2u);
    uint32_t h_full = h_half * 2u;
    uint32_t parity = 0;
    if (deint_pass0_dst && dst0 == deint_pass0_dst + stride) {
        parity = 1;
    } else {
        deint_pass0_dst = dst0;
    }
    int use_u16_sraw = (sraw_buf && sraw_len == (size_t)w * h_full * 2u);
    int use_p12_sraw = (sraw_buf && sraw_len == (size_t)stride * h_full);

    for (uint32_t r = 0; r < h_half; r++) {
        uint32_t y = r * 2u + parity;
        uint8_t *row = cap_sdram_ptr(dst0 + r * step, stride);
        if (!row) break;
        if (use_p12_sraw) {
            memcpy(row, sraw_buf + (size_t)y * stride, stride);
        } else if (use_u16_sraw) {
            const uint8_t *src = sraw_buf + (size_t)y * w * 2u;
            for (uint32_t x = 0; x + 1 < w; x += 2) {
                uint16_t p0 = (uint16_t)(src[x * 2] | (src[x * 2 + 1] << 8)) >> sraw_shift;
                uint16_t p1 = (uint16_t)(src[x * 2 + 2] | (src[x * 2 + 3] << 8)) >> sraw_shift;
                uint32_t o = (x >> 1) * 3u;
                row[o]     = (uint8_t)(p0 >> 4);
                row[o + 1] = (uint8_t)(((p0 & 0xfu) << 4) | (p1 >> 8));
                row[o + 2] = (uint8_t)(p1 & 0xffu);
            }
        } else {
            for (uint32_t x = 0; x + 1 < w; x += 2) {
                uint16_t p0 = frn_synth_bayer(x, y, w, h_full);
                uint16_t p1 = frn_synth_bayer(x + 1, y, w, h_full);
                uint32_t o = (x >> 1) * 3u;
                row[o]     = (uint8_t)(p0 >> 4);
                row[o + 1] = (uint8_t)(((p0 & 0xfu) << 4) | (p1 >> 8));
                row[o + 2] = (uint8_t)(p1 & 0xffu);
            }
        }
    }
    if (cap_log) {
        fprintf(stderr, "[cap] 0x400d deint pass %u -> 0x%08x (%ux%u, stride=%u, step=%u)\n",
                parity, dst0, w, h_half, stride, step);
    }
}

/* ---- 0x40100000 / 0x40128000: B2Y Bayer -> Planar YCbCr 4:2:2 Develop ----
 * The pixel arithmetic (demosaic, CCM, tone, gamma, YCbCr, 4:2:2) is prime_b2y_* in prime/prime_kernels.c,
 * shared with Film Lab. This model does the register geometry, DMA, timing and the capture-path checks. */
static void cap_b2y_exec(void)
{
    uint32_t in_addr  = b_rd32(bank_4012, 0x8104u);
    uint32_t in_str   = b_rd16(bank_4012, 0x810au); /* 0x1710 = 5904 bytes */
    uint32_t y_start  = b_rd16(bank_4012, 0x810eu); /* 0x0010 = 16 */
    uint32_t y_end    = b_rd16(bank_4012, 0x8110u); /* 0x0a30 = 2608 */
    uint32_t out_w    = b_rd16(bank_4012, 0x8210u); /* 0x0f20 = 3872 */
    uint32_t out_y    = b_rd32(bank_4012, 0x8204u);
    uint32_t out_cb   = b_rd32(bank_4012, 0x8208u);
    uint32_t out_cr   = b_rd32(bank_4012, 0x820cu);
    if (!in_str || !out_w || y_end <= y_start || out_w > 8192) return;
    uint32_t out_h = y_end - y_start;
    if (out_h > 8192) return;
    uint32_t in_w = (in_str * 2u) / 3u;             /* 3936 pixels */
    /* Raw origin: Body #1 maps output (x, y) to raw (x + 8, y + 8) from the input address, a fixed
     * demosaic border (d362, measured by correlating B2Y crops with the source DNG). Changing out_w
     * (0x40128210) or the vertical start 0x4012810e does not move it; 0x4012810e / 0x40128110 only
     * give the line count. Centring ((in_w - out_w) / 2 = 32) and y_start = 16 shifted every frame. */
    const uint32_t x_start = 8u, y_org = 8u;

    PrimeB2y p;
    prime_b2y_from_regs(&p, bank_4010, wr_4010, b_rd16(bank_4012, 0x8108u));
    int wb_r = p.gain[0], wb_gr = p.gain[1], wb_gb = p.gain[2], wb_b = p.gain[3];
    /* Output chroma format (stock prime_sensor_fe_set_reg_8202_2 + live Body #2 d364):
     * 0x40128202[1:0] encodes FE DMA chroma packing: 0 = 4:2:0 (0x40100E00=0x8101),
     * 1 = 4:2:2 (0x8122), 2 = 4:4:4 (0x0122). Map both into one authoritative chroma_mode
     * (0=4:2:2, 1=4:4:4, 2=4:2:0) and flag any disagreement between B2Y (0x0E00) and FE (0x8202),
     * which on silicon causes alternating green/magenta chroma striping. */
    if (wr_4012[0x8202u]) {
        uint16_t r8202 = b_rd16(bank_4012, 0x8202u) & 3u;
        int fe_mode = (r8202 == 0u) ? 2 : (r8202 == 2u) ? 1 : 0;
        if (!wr_4010[0x0e00u]) {
            p.chroma_mode = fe_mode;
        } else if (fe_mode != p.chroma_mode) {
            static int cl = 0;
            if (!cl++) {
                static const char *const cn[3] = { "4:2:2", "4:4:4", "4:2:0" };
                fprintf(stderr, "[STRICT B2Y-CHROMA] 0x40128202=%u (%s) disagrees with "
                    "0x40100E00=0x%04x (%s) -> silicon produces alternating green/magenta striping.\n",
                    r8202, cn[fe_mode], b_rd16(bank_4010, 0x0e00u), cn[p.chroma_mode]);
            }
        }
    }
    /* Output chroma stride: 4:4:4 (chroma_mode==1, 0x40128202==2) uses out_w; 4:2:2 & 4:2:0 use out_w/2 */
    uint32_t c_str = (p.chroma_mode == 1) ? out_w : (out_w >> 1);
    /* When hardware downscaler (0x40100D00 bit 15) is active, input strip width comes from
     * 0x4012810C (full 1024px strips + 64px last-strip blocks, per stock ae_spi_transfer.c:293)
     * while 0x40128210 holds the post-downscale DMA stride (e.g. 640 for 3840x2400 -> 640x480). */
    int ds_active = p.ds_en && (p.ds_hdiv > 1 || p.ds_vdiv > 1);
    uint32_t r810c = b_rd16(bank_4012, 0x810cu);
    uint32_t dev_w = out_w;
    if (ds_active && r810c != 0u) {
        uint32_t n_full = (r810c >> 12) & 7u;
        uint32_t last_blk = (r810c >> 6) & 0x3fu;
        uint32_t cand = n_full * 1024u + (last_blk ? last_blk * 64u : 1024u);
        if (cand > dev_w && cand <= in_w && cand <= 8192u) dev_w = cand;
    }
    uint32_t dst_h = ds_active ? prime_b2y_ds_out_dim(out_h, p.ds_vdiv, p.ds_vtap) : out_h;
    if (ds_active && (p.ds_hm == 0 || p.ds_vm == 0)) {
        static int dsl = 0;
        if (!dsl++) fprintf(stderr, "[STRICT B2Y-DS] 0x40100D00=0x%04x active with 0 non-zero emit "
            "slots (hm=%d vm=%d) -> downscaler emits nothing (stock 0x8001331c writes [0, 0x80]).\n",
            b_rd16(bank_4010, 0x0d00u), p.ds_hm, p.ds_vm);
    }
    if (!dst_h) dst_h = 1u;
    k10d_dma_account(K10D_DMA_B2Y, 16.0 * dev_w * out_h);   /* Body #1: 16.0 ns per developed pixel */
    k10d_dma_touch(in_addr + 6u * in_str, (out_h + 4u) * in_str, 0, "B2Y raw read");   /* rows y_org-2.. */
    k10d_dma_touch(out_y,  out_w * dst_h, 1, "B2Y Y write");
    uint32_t dst_c_rows = (p.chroma_mode == 2) ? ((dst_h + 1u) >> 1) : dst_h;
    k10d_dma_touch(out_cb, c_str * dst_c_rows, 1, "B2Y Cb write");
    k10d_dma_touch(out_cr, c_str * dst_c_rows, 1, "B2Y Cr write");
    if (p.ynr_nondef_cfg) {
        static int yl = 0;
        if (!yl++) fprintf(stderr, "[STRICT B2Y-YNR] 0x40100700 thr=%d with non-default 0x40100702=0x%04x "
            "0x40100704=0x%04x -> silicon bypasses YNR (requires 0x0100 / 0x0040).\n",
            p.ynr_thr, b_rd16(bank_4010, 0x0702u), b_rd16(bank_4010, 0x0704u));
    }

    /* Capture-path silicon faithfulness (d361, Slice #19 trashed the 10MP shot). The firmware MUST
     * program the CCD front-end digital gain, the CCD DMA ring/guard bases, and the B2Y CCM-enable;
     * qemu-frn used to produce a valid image despite Slice #19 leaving them 0. Model each faithfully
     * (no permitting what the hardware cannot) + log, so Slice #19 goes RED and Slice #20 GREEN. */
    /* CCD front-end gain (0x400040d4) and DMA base (0x4000c268) belong to the live CCD-readout stage,
     * NOT B2Y -- an offline RAW .PEF re-develop runs B2Y without ever touching them (reset-default 0).
     * So gate these on the register having been WRITTEN this capture (a live Task 7 shutter press
     * programs them): Slice #19 writes 0x0000 -> RED, Slice #20 writes 0x0100 -> GREEN, offline develop
     * never writes them -> clean (no black-hole). */
    if (wr_4000[0x40d4u]) {
        uint16_t fe_gain = b_rd16(bank_4000, 0x40d4u);   /* 0x400040d4 CCD FE ch0 digital gain (0x100 = 1.0x) */
        if (fe_gain == 0) {
            static int gl = 0;
            if (!gl++) fprintf(stderr, "[STRICT CCD-GAIN] 0x400040d4..da / 400080d4..da = 0 -> every CCD "
                "pixel scaled by 0 (black); stock writes 0x0100 (unity).\n");
        }
        for (int i = 0; i < 4; i++) p.gain[i] = p.gain[i] * fe_gain / 256;   /* front-end gain: 0 -> black, like silicon */
    }
    if (wr_4000[0xc268u] && b_rd32(bank_4000, 0xc268u) == 0) {
        static int bl = 0;
        if (!bl++) fprintf(stderr, "[STRICT CCD-DMA-BASE] 0x4000c268.. CCD DMA ring/guard base = 0 -> "
            "sensor readout DMAs to 0x00000000 (corruption); stock writes g_ccd_buf_raw.\n");
    }
    if (!p.ccm_on) {   /* 0x40100400 bit8 = CCM enable; the develop then uses an identity matrix */
        static int ml = 0;
        if (!ml++) fprintf(stderr, "[STRICT B2Y-CCM] 0x40100400 bit8 (CCM enable) = 0 -> color matrix "
            "not applied (raw/wrong color); stock writes 0x0100.\n");
    }

    /* Unpack (dev_w + 4) x (out_h + 4) 12-bit Bayer window with WB applied (2-pixel border for the
     * 5x5 silicon demosaic) */
    uint32_t bw = dev_w + 4u;
    uint32_t bh = out_h + 4u;
    uint16_t *bayer = g_malloc((size_t)bw * bh * sizeof(uint16_t));
    for (uint32_t ry = 0; ry < bh; ry++) {
        uint32_t sy = (y_org + ry >= 2u) ? (y_org + ry - 2u) : 0u;
        const uint8_t *srow = cap_sdram_ptr(in_addr + sy * in_str, in_str);
        uint16_t *drow = bayer + (size_t)ry * bw;
        if (!srow) {
            memset(drow, 0, bw * sizeof(uint16_t));
            continue;
        }
        prime_b2y_unpack_row(&p, srow, in_w, x_start, sy, drow, bw);
    }

    /* 4-strip full-width readout (silicon Slice #49): the B2Y develop runs through a 1024px internal
     * line buffer. Without the strip config (0x4012810c = 0x3340 = 4 strips x 1024, plus 0x40128212 /
     * 0x40128214), real silicon develops ONLY x=0..1023 and leaves x=1024..out_w-1 untouched in SDRAM
     * (the Slice #48 partial-width bug). Model that faithfully + log. */
    if (r810c == 0 && dev_w > 1024u) {
        dev_w = 1024u;
        static int sl = 0;
        if (!sl++) fprintf(stderr, "[STRICT B2Y-STRIP] 0x4012810c unset -> B2Y develops only x=0..1023 "
            "of %u (x>=1024 left untouched); stock writes 0x3340 (4 strips x 1024px).\n", out_w);
    }
    uint32_t c_rows = (p.chroma_mode == 2) ? ((out_h + 1u) >> 1) : out_h;
    uint8_t *dstY  = cap_sdram_ptr(out_y,  out_w * dst_h);
    uint8_t *dstCb = cap_sdram_ptr(out_cb, c_str * dst_c_rows);
    uint8_t *dstCr = cap_sdram_ptr(out_cr, c_str * dst_c_rows);
    if (dstY && dstCb && dstCr) {
        uint32_t c_row_w = (p.chroma_mode == 1) ? dev_w : (dev_w >> 1);
        /* When downscaling, develop full dev_w x out_h into temp planes, downscale, then copy to dst */
        uint8_t *workY  = ds_active ? g_malloc((size_t)dev_w * out_h)     : dstY;
        uint8_t *workCb = ds_active ? g_malloc((size_t)c_row_w * c_rows)  : dstCb;
        uint8_t *workCr = ds_active ? g_malloc((size_t)c_row_w * c_rows)  : dstCr;
        uint32_t wy_str = ds_active ? dev_w   : out_w;
        uint32_t wc_str = ds_active ? c_row_w : c_str;
        uint32_t c_copy = c_row_w < wc_str ? c_row_w : wc_str;
        uint8_t *rcb = g_malloc(dev_w + 1u), *rcr = g_malloc(dev_w + 1u);   /* per-pixel Cb/Cr of a row */
        uint8_t *cb_row = g_malloc(c_row_w + 1u), *cr_row = g_malloc(c_row_w + 1u);
        uint8_t *cb_prev = (p.chroma_mode == 2) ? g_malloc(c_row_w + 1u) : NULL;
        uint8_t *cr_prev = (p.chroma_mode == 2) ? g_malloc(c_row_w + 1u) : NULL;
        if (!p.ynr_en && !p.ee_en) {
            for (uint32_t y = 0; y < out_h; y++) {
                prime_b2y_develop_row(&p, bayer, bw, y, x_start & 1u, y_org & 1u, dev_w,
                                      workY + (size_t)y * wy_str, cb_row, cr_row, rcb, rcr);
                if (p.chroma_mode == 2) {
                    if ((y & 1u) == 0) {
                        memcpy(cb_prev, cb_row, c_copy); memcpy(cr_prev, cr_row, c_copy);
                        if (y + 1u == out_h) {
                            memcpy(workCb + (size_t)(y >> 1) * wc_str, cb_row, c_copy);
                            memcpy(workCr + (size_t)(y >> 1) * wc_str, cr_row, c_copy);
                        }
                    } else {
                        uint8_t *dcb = workCb + (size_t)(y >> 1) * wc_str;
                        uint8_t *dcr = workCr + (size_t)(y >> 1) * wc_str;
                        for (uint32_t cx = 0; cx < c_copy; cx++) {
                            dcb[cx] = (uint8_t)(((int)cb_prev[cx] + (int)cb_row[cx] + 1) >> 1);
                            dcr[cx] = (uint8_t)(((int)cr_prev[cx] + (int)cr_row[cx] + 1) >> 1);
                        }
                    }
                } else {
                    memcpy(workCb + (size_t)y * wc_str, cb_row, c_copy);
                    memcpy(workCr + (size_t)y * wc_str, cr_row, c_copy);
                }
            }
        } else {
            /* Streaming 5-row sliding window in 12-bit linear RGB (pre-B000/gamma, silicon Body #2 d364).
             * When both YNR and EE are enabled, a 5-row YNR ring feeds a 5-row EE ring (~232 KB at 10MP). */
            uint16_t *lin_r[5], *lin_g[5], *lin_b[5];
            uint16_t *ynr_r[5], *ynr_g[5], *ynr_b[5];
            uint16_t *out_r = g_malloc((size_t)dev_w * sizeof(uint16_t));
            uint16_t *out_g = g_malloc((size_t)dev_w * sizeof(uint16_t));
            uint16_t *out_b = g_malloc((size_t)dev_w * sizeof(uint16_t));
            for (int k = 0; k < 5; k++) {
                lin_r[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                lin_g[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                lin_b[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                if (p.ynr_en && p.ee_en) {
                    ynr_r[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                    ynr_g[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                    ynr_b[k] = g_malloc((size_t)dev_w * sizeof(uint16_t));
                } else {
                    ynr_r[k] = ynr_g[k] = ynr_b[k] = NULL;
                }
            }
            int32_t lin_loaded = -1, ynr_loaded = -1;
            for (uint32_t y = 0; y < out_h; y++) {
                int32_t need_lin = (int32_t)y + (p.ynr_en && p.ee_en ? 4 : 2);
                if (need_lin >= (int32_t)out_h) need_lin = (int32_t)out_h - 1;
                while (lin_loaded < need_lin) {
                    lin_loaded++;
                    int slot = lin_loaded % 5;
                    prime_b2y_linear_row(&p, bayer, bw, (uint32_t)lin_loaded, x_start & 1u, y_org & 1u,
                                         dev_w, lin_r[slot], lin_g[slot], lin_b[slot]);
                }
                if (p.ynr_en && p.ee_en) {
                    int32_t need_ynr = (int32_t)y + 2;
                    if (need_ynr >= (int32_t)out_h) need_ynr = (int32_t)out_h - 1;
                    while (ynr_loaded < need_ynr) {
                        ynr_loaded++;
                        const uint16_t *wr[5], *wg[5], *wb[5];
                        for (int dy = -2; dy <= 2; dy++) {
                            int32_t sy = ynr_loaded + dy;
                            if (sy < 0) sy = 0; else if (sy >= (int32_t)out_h) sy = (int32_t)out_h - 1;
                            wr[dy + 2] = lin_r[sy % 5]; wg[dy + 2] = lin_g[sy % 5]; wb[dy + 2] = lin_b[sy % 5];
                        }
                        int yslot = ynr_loaded % 5;
                        prime_b2y_ynr_row(&p, wr, wg, wb, dev_w, ynr_r[yslot], ynr_g[yslot], ynr_b[yslot]);
                    }
                    const uint16_t *er[5], *eg[5], *eb[5];
                    for (int dy = -2; dy <= 2; dy++) {
                        int32_t sy = (int32_t)y + dy;
                        if (sy < 0) sy = 0; else if (sy >= (int32_t)out_h) sy = (int32_t)out_h - 1;
                        er[dy + 2] = ynr_r[sy % 5]; eg[dy + 2] = ynr_g[sy % 5]; eb[dy + 2] = ynr_b[sy % 5];
                    }
                    prime_b2y_ee5x5_row(&p, er, eg, eb, dev_w, out_r, out_g, out_b);
                } else {
                    const uint16_t *wr[5], *wg[5], *wb[5];
                    for (int dy = -2; dy <= 2; dy++) {
                        int32_t sy = (int32_t)y + dy;
                        if (sy < 0) sy = 0; else if (sy >= (int32_t)out_h) sy = (int32_t)out_h - 1;
                        wr[dy + 2] = lin_r[sy % 5]; wg[dy + 2] = lin_g[sy % 5]; wb[dy + 2] = lin_b[sy % 5];
                    }
                    if (p.ynr_en) prime_b2y_ynr_row(&p, wr, wg, wb, dev_w, out_r, out_g, out_b);
                    else          prime_b2y_ee5x5_row(&p, wr, wg, wb, dev_w, out_r, out_g, out_b);
                }
                prime_b2y_finish_row(&p, out_r, out_g, out_b, dev_w, workY + (size_t)y * wy_str,
                                     cb_row, cr_row, rcb, rcr);
                if (p.chroma_mode == 2) {
                    if ((y & 1u) == 0) {
                        memcpy(cb_prev, cb_row, c_copy); memcpy(cr_prev, cr_row, c_copy);
                        if (y + 1u == out_h) {
                            memcpy(workCb + (size_t)(y >> 1) * wc_str, cb_row, c_copy);
                            memcpy(workCr + (size_t)(y >> 1) * wc_str, cr_row, c_copy);
                        }
                    } else {
                        uint8_t *dcb = workCb + (size_t)(y >> 1) * wc_str;
                        uint8_t *dcr = workCr + (size_t)(y >> 1) * wc_str;
                        for (uint32_t cx = 0; cx < c_copy; cx++) {
                            dcb[cx] = (uint8_t)(((int)cb_prev[cx] + (int)cb_row[cx] + 1) >> 1);
                            dcr[cx] = (uint8_t)(((int)cr_prev[cx] + (int)cr_row[cx] + 1) >> 1);
                        }
                    }
                } else {
                    memcpy(workCb + (size_t)y * wc_str, cb_row, c_copy);
                    memcpy(workCr + (size_t)y * wc_str, cr_row, c_copy);
                }
            }
            for (int k = 0; k < 5; k++) {
                g_free(lin_r[k]); g_free(lin_g[k]); g_free(lin_b[k]);
                g_free(ynr_r[k]); g_free(ynr_g[k]); g_free(ynr_b[k]);
            }
            g_free(out_r); g_free(out_g); g_free(out_b);
        }
        g_free(cb_row); g_free(cr_row); g_free(cb_prev); g_free(cr_prev);
        g_free(rcb); g_free(rcr);
        if (ds_active) {
            uint8_t *dtmp = g_malloc((size_t)dev_w * out_h);
            prime_b2y_downscale_plane(&p, workY,  dev_w,   out_h,  wy_str, dtmp);
            prime_b2y_downscale_plane(&p, workCb, c_row_w, c_rows, wc_str, dtmp);
            prime_b2y_downscale_plane(&p, workCr, c_row_w, c_rows, wc_str, dtmp);
            g_free(dtmp);
            uint32_t dw = prime_b2y_ds_out_dim(dev_w, p.ds_hdiv, p.ds_htap);
            uint32_t dh = prime_b2y_ds_out_dim(out_h, p.ds_vdiv, p.ds_vtap);
            if (dw > out_w) dw = out_w;
            if (dh > dst_h) dh = dst_h;
            for (uint32_t y = 0; y < dh; y++) {
                memcpy(dstY + (size_t)y * out_w, workY + (size_t)y * wy_str, dw);
            }
            uint32_t dcw = prime_b2y_ds_out_dim(c_row_w, p.ds_hdiv, p.ds_htap);
            uint32_t dch = prime_b2y_ds_out_dim(c_rows,  p.ds_vdiv, p.ds_vtap);
            if (dcw > c_str) dcw = c_str;
            if (dch > dst_c_rows) dch = dst_c_rows;
            for (uint32_t y = 0; y < dch; y++) {
                memcpy(dstCb + (size_t)y * c_str, workCb + (size_t)y * wc_str, dcw);
                memcpy(dstCr + (size_t)y * c_str, workCr + (size_t)y * wc_str, dcw);
            }
            g_free(workY); g_free(workCb); g_free(workCr);
        }
    }
    g_free(bayer);
    if (cap_log) {
        fprintf(stderr, "[cap] B2Y developed %ux%u (crop +%u,+%u) WB=%x/%x/%x/%x -> Y=0x%08x\n",
                out_w, out_h, x_start, y_org, wb_r, wb_gr, wb_gb, wb_b, out_y);
    }
}

/* ---- 0x40090000: Pentax K10D RAW PEF Lossless Huffman-DPCM Codec (vec 41) ---- */
static void cap_raw_exec(void)
{
    uint32_t w    = b_rd16(bank_4009, 0x0008u) & 0x1fe0u;
    uint32_t h    = b_rd16(bank_4009, 0x000au) & 0x0ffeu;
    uint32_t msa  = b_rd32(bank_4009, 0x000cu);
    uint32_t mda  = b_rd32(bank_4009, 0x0010u);
    uint32_t clmt = b_rd32(bank_4009, 0x0030u) & 0x03ffffc0u;
    uint16_t init = b_rd16(bank_4009, 0x0014u) & 0x03ffu;
    uint16_t ctrl = b_rd16(bank_4009, 0x0002u);
    if (!w || !h || w > 8192 || h > 8192) return;
    if (ctrl & 0x0001u) {
        /* Decode mode (bit 0 = 1): inverse 13-category Pentax Huffman-DPCM -> 12-bit BE packed RAW */
        uint32_t stride = (w * 3u) / 2u;
        if (!clmt || clmt > 32u * 1024u * 1024u) clmt = 16u * 1024u * 1024u;
        const uint8_t *in = cap_sdram_ptr(msa, clmt);
        uint8_t *out = cap_sdram_ptr(mda, stride * h);
        if (!in || !out) return;
        uint32_t hcode[13], hlen[13];
        for (int c = 0; c < 13; c++) {
            uint16_t e = b_rd16(bank_4009, 0x0016u + (uint32_t)c * 2u);
            hlen[c] = e & 0x0fu;
            hcode[c] = (hlen[c] > 0 && hlen[c] <= 12) ? ((uint32_t)(e >> 4) >> (12u - hlen[c])) : 0u;
        }
        uint16_t vp[2][2] = { { init, init }, { init, init } };
        uint16_t hp[2] = { init, init };
        uint64_t acc = 0;
        int nb = 0;
        uint32_t ip = 0;
        for (uint32_t y = 0; y < h; y++) {
            uint8_t *row = out + (size_t)y * stride;
            for (uint32_t x = 0; x < w; x += 2u) {
                uint16_t pair[2] = { 0, 0 };
                for (uint32_t k = 0; k < 2u && (x + k) < w; k++) {
                    uint32_t xx = x + k;
                    while (nb < 24 && ip < clmt) { acc = (acc << 8) | in[ip++]; nb += 8; }
                    int cat = 0;
                    for (int c = 0; c < 13; c++) {
                        uint32_t len = hlen[c];
                        if (len == 0 || (int)len > nb) continue;
                        uint32_t bits = (uint32_t)((acc >> (nb - (int)len)) & ((1ull << len) - 1ull));
                        if (bits == hcode[c]) { cat = c; nb -= (int)len; break; }
                    }
                    int d = 0;
                    if (cat > 0) {
                        while (nb < cat && ip < clmt) { acc = (acc << 8) | in[ip++]; nb += 8; }
                        uint32_t db = (nb >= cat) ? (uint32_t)((acc >> (nb - cat)) & ((1ull << cat) - 1ull)) : 0u;
                        if (nb >= cat) nb -= cat;
                        d = (db & (1u << (cat - 1))) ? (int)db : ((int)db - (1 << cat) + 1);
                    }
                    int pred = (xx < 2u) ? (int)vp[y & 1u][xx] : (int)hp[xx & 1u];
                    int v = pred + d;
                    if (v < 0) v = 0; else if (v > 4095) v = 4095;
                    if (xx < 2u) vp[y & 1u][xx] = (uint16_t)v;
                    hp[xx & 1u] = (uint16_t)v;
                    pair[k] = (uint16_t)v;
                }
                uint32_t bo = (x >> 1) * 3u;
                row[bo]     = (uint8_t)(pair[0] >> 4);
                row[bo + 1] = (uint8_t)(((pair[0] & 0x0fu) << 4) | (pair[1] >> 8));
                row[bo + 2] = (uint8_t)(pair[1] & 0xffu);
            }
        }
        if (cap_log) {
            fprintf(stderr, "[cap] RAW PEF decode %ux%u 0x%08x -> 0x%08x (consumed %u bytes)\n",
                    w, h, msa, mda, ip);
        }
        return;
    }
    uint32_t stride = (w * 3u) / 2u;
    const uint8_t *in = cap_sdram_ptr(msa, stride * h);
    if (!clmt || clmt > 32u * 1024u * 1024u) clmt = 16u * 1024u * 1024u;
    uint8_t *out = cap_sdram_ptr(mda, clmt);
    if (!in || !out) return;

    /* 13-category Huffman table at 0x40090016 + c*2: bits[15:4]=code (MSB aligned in 12b), bits[3:0]=len */
    uint32_t hcode[13], hlen[13];
    for (int c = 0; c < 13; c++) {
        uint16_t e = b_rd16(bank_4009, 0x0016u + (uint32_t)c * 2u);
        hlen[c] = e & 0x0fu;
        hcode[c] = (hlen[c] > 0 && hlen[c] <= 12) ? ((uint32_t)(e >> 4) >> (12u - hlen[c])) : 0u;
    }

    uint16_t vp[2][2] = { { init, init }, { init, init } };
    uint16_t hp[2] = { init, init };
    uint64_t acc = 0;
    int nb = 0;
    uint32_t o = 0;

    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *row = in + (size_t)y * stride;
        for (uint32_t x = 0; x < w && o < clmt; x++) {
            uint32_t bo = (x >> 1) * 3u;
            int v = (x & 1u) == 0
                ? (int)(((uint16_t)row[bo] << 4) | (row[bo + 1] >> 4))
                : (int)(((uint16_t)(row[bo + 1] & 0x0fu) << 8) | row[bo + 2]);
            int pred = (x < 2) ? (int)vp[y & 1u][x] : (int)hp[x & 1u];
            int d = v - pred;
            int c = d ? (32 - __builtin_clz((unsigned)(d < 0 ? -d : d))) : 0;
            if (c > 12) c = 12;
            if (x < 2) vp[y & 1u][x] = (uint16_t)v;
            hp[x & 1u] = (uint16_t)v;
            uint32_t len = hlen[c];
            acc = (acc << len) | hcode[c];
            if (c > 0) {
                uint32_t diff_bits = (uint32_t)(d < 0 ? (d - 1) : d) & ((1u << c) - 1u);
                acc = (acc << c) | diff_bits;
            }
            nb += (int)len + c;
            while (nb >= 8 && o < clmt) {
                nb -= 8;
                out[o++] = (uint8_t)(acc >> nb);
            }
        }
    }
    if (nb > 0 && o < clmt) {
        out[o++] = (uint8_t)(acc << (8 - nb));
    }
    /* Pad to 16-byte alignment with zeros (hardware DMA granularity) */
    uint32_t o_aligned = (o + 15u) & ~15u;
    if (o_aligned <= clmt) {
        memset(out + o, 0, o_aligned - o);
    }
    bank_4009[0x0034u] = (uint8_t)(o >> 24);
    bank_4009[0x0035u] = (uint8_t)(o >> 16);
    bank_4009[0x0036u] = (uint8_t)(o >> 8);
    bank_4009[0x0037u] = (uint8_t)(o & 0xffu);
    wr_4009[0x0034u] = wr_4009[0x0035u] = wr_4009[0x0036u] = wr_4009[0x0037u] = 1;
    if (cap_log) {
        fprintf(stderr, "[cap] RAW PEF encode %ux%u 0x%08x -> 0x%08x %u bytes (lim %u)\n",
                w, h, msa, mda, o, clmt);
    }
}

/* ---- 0x40030000: JPEG Codec (Encode / AnalyzeMarker / Decode) ---- */
#ifdef CONFIG_VNC_JPEG
typedef struct {
    struct jpeg_error_mgr pub;
    sigjmp_buf jb;
} CapJerr;

static void cap_jpg_err(j_common_ptr c)
{
    siglongjmp(((CapJerr *)c->err)->jb, 1);
}

static int jpg_huffman_loaded(const uint8_t *core)
{
    /*
     * Stock initialize_white_balance_tables (0x10500964) loads all 4 standard
     * Annex K Huffman tables into +0x0200..+0x03d1 via
     * prime_jpeg_core_104536e2 (0x104536e2, cases 4..11) on every encode.
     * Verify all 4 bit-length count tables (Luma DC/AC, Chroma DC/AC) are non-zero.
     */
    static const uint32_t offs[4] = { 0x0200u, 0x0220u, 0x0300u, 0x0320u };
    for (int t = 0; t < 4; t++) {
        uint32_t sum = 0;
        for (uint32_t i = 0; i < 16u; i++) {
            sum += core[offs[t] + i];
        }
        if (sum == 0) {
            return 0;
        }
    }
    return 1;
}

static uint8_t *jpg_sdram_ptr(const FrnJpgState *j, uint32_t addr, uint32_t len)
{
    if (!j || !j->sdram || !j->sdram_size) return NULL;
    if (j->sdram_alias) {
        addr &= j->sdram_size - 1u;
    }
    if (addr >= j->sdram_size || len > j->sdram_size - addr) {
        if (cap_log) {
            fprintf(stderr,
                    "[cap] STRICT: DMA addr 0x%08x (len %u) outside %u MiB physical SDRAM\n",
                    addr, len, j->sdram_size >> 20);
        }
        return NULL;
    }
    return j->sdram + addr;
}

/* Returns 0 = OK, 1 = stream size limit overflow (lim > 0 && n > lim -> 0x40030ff6 |= 0x4000),
 * -1 = rejected/error (output byte count stays 0). */
int frn_jpg_encode(const FrnJpgState *j)
{
    /* Clear output byte count first so a rejected/failed encode never leaks stale length */
    j->core[0x000bu] = 0;
    j->core[0x000cu] = 0;
    j->core[0x000du] = 0;
    if (j->core_wr) {
        j->core_wr[0x000bu] = j->core_wr[0x000cu] = j->core_wr[0x000du] = 1;
    }

    if (!jpg_huffman_loaded(j->core)) {
        if (cap_log) {
            fprintf(stderr,
                    "[cap] STRICT: JPEG encode rejected — Huffman tables +0x0200..+0x032f not loaded\n");
        }
        return -1;
    }

    uint32_t dma_w = b_rd16(j->dma, 0x04u);
    uint32_t dma_h = b_rd16(j->dma, 0x06u);
    uint32_t ystr  = b_rd16(j->dma, 0x02u);
    uint32_t cstr  = b_rd16(j->dma, 0x08u);
    uint32_t ew    = b_rd16(j->core, 0x0009u);
    uint32_t eh    = b_rd16(j->core, 0x0007u);
    uint32_t lim   = (uint32_t)b_rd16(j->dma, 0x24u) * 512u;
    uint32_t ya    = b_rd32(j->dma, 0x10u);
    uint32_t cba   = b_rd32(j->dma, 0x14u);
    uint32_t cra   = b_rd32(j->dma, 0x18u);
    uint32_t sa    = b_rd32(j->dma, 0x28u);
    uint8_t  mode  = j->core[0x0000u];
    int      sub   = mode & 7; /* 0=4:4:4, 1=4:2:2, 2=4:2:0 */

    if (!dma_w || !dma_h || dma_w > 16384 || dma_h > 16384) return -1;
    if (!ew || !eh || ew > dma_w || eh > dma_h) {
        ew = dma_w;
        eh = dma_h;
    }
    if (!ystr) ystr = dma_w;
    if (!cstr) cstr = (sub == 0) ? dma_w : (dma_w >> 1);

    const uint8_t *pY  = jpg_sdram_ptr(j, ya,  dma_h * ystr);
    uint32_t ch = (sub == 2) ? ((dma_h + 1u) >> 1) : dma_h;
    const uint8_t *pCb = jpg_sdram_ptr(j, cba, ch * cstr);
    const uint8_t *pCr = jpg_sdram_ptr(j, cra, ch * cstr);
    if (!pY || !pCb || !pCr) return -1;

    struct jpeg_compress_struct c;
    CapJerr jerr;
    unsigned char *out = NULL;
    unsigned long n = 0;
    c.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = cap_jpg_err;
    jpeg_create_compress(&c);
    if (sigsetjmp(jerr.jb, 0)) {
        jpeg_destroy_compress(&c);
        free(out);
        return -1;
    }
    jpeg_mem_dest(&c, &out, &n);
    c.image_width = ew;
    c.image_height = eh;
    c.input_components = 3;
    c.in_color_space = JCS_YCbCr;
    jpeg_set_defaults(&c);

    /* Use firmware quant tables at +0x0100 / +0x0140 if non-zero */
    unsigned int q0[64], q1[64];
    int q_nz = 0;
    for (int i = 0; i < 64; i++) {
        q0[i] = j->core[0x0100u + i];
        q1[i] = j->core[0x0140u + i];
        if (q0[i] || q1[i]) q_nz = 1;
        if (q0[i] == 0) q0[i] = 1;
        if (q1[i] == 0) q1[i] = 1;
    }
    if (q_nz) {
        jpeg_add_quant_table(&c, 0, q0, 100, TRUE);
        jpeg_add_quant_table(&c, 1, q1, 100, TRUE);
    } else {
        jpeg_set_quality(&c, 92, TRUE);
    }
    c.comp_info[0].h_samp_factor = (sub == 0) ? 1 : 2;
    c.comp_info[0].v_samp_factor = (sub == 2) ? 2 : 1;
    c.comp_info[1].h_samp_factor = 1;
    c.comp_info[1].v_samp_factor = 1;
    c.comp_info[2].h_samp_factor = 1;
    c.comp_info[2].v_samp_factor = 1;
    /* Real Body #2 silicon (DA465C14): +0x0005..06 big-endian DRI emits FF DD + FF D0..D7 */
    {
        uint16_t dri = b_rd16(j->core, 0x0005u);
        if (dri > 0) {
            c.restart_interval = dri;
        }
    }

    jpeg_start_compress(&c, TRUE);
    if (!j->sdram_alias) {
        k10d_dma_account(K10D_DMA_JPEG, 16.4 * dma_w * dma_h);   /* Body #1: 16.4 ns per input pixel */
        k10d_dma_touch(ya,  ystr * dma_h, 0, "JPEG Y read");
        k10d_dma_touch(cba, cstr * dma_h, 0, "JPEG Cb read");
        k10d_dma_touch(cra, cstr * dma_h, 0, "JPEG Cr read");
    }
    uint8_t *row = g_malloc((size_t)ew * 3u);
    JSAMPROW rp = row;
    while (c.next_scanline < eh) {
        uint32_t sy = (uint32_t)(((uint64_t)c.next_scanline * dma_h) / eh);
        if (sy >= dma_h) sy = dma_h - 1u;
        uint32_t cy = (sub == 2) ? (sy >> 1) : sy;
        if (cy >= ch) cy = ch - 1u;
        const uint8_t *ry  = pY  + (size_t)sy * ystr;
        const uint8_t *rcb = pCb + (size_t)cy * cstr;
        const uint8_t *rcr = pCr + (size_t)cy * cstr;
        for (uint32_t i = 0; i < ew; i++) {
            uint32_t sx = (uint32_t)(((uint64_t)i * dma_w) / ew);
            if (sx >= dma_w) sx = dma_w - 1u;
            uint32_t cx = (sub == 0) ? sx : (sx >> 1);
            if (cx >= cstr) cx = cstr - 1u;
            row[3 * i]     = ry[sx];
            row[3 * i + 1] = rcb[cx];
            row[3 * i + 2] = rcr[cx];
        }
        jpeg_write_scanlines(&c, &rp, 1);
    }
    g_free(row);
    jpeg_finish_compress(&c);
    jpeg_destroy_compress(&c);

    int overflow = (lim > 0 && n > lim) ? 1 : 0;
    uint32_t wlen = overflow ? lim : (uint32_t)n;
    uint8_t *dst = jpg_sdram_ptr(j, sa, wlen);
    if (dst && wlen > 0) {
        if (!j->sdram_alias) {
            k10d_dma_touch(sa, wlen, 1, "JPEG stream write");
        }
        memcpy(dst, out, wlen);
    }
    /* Report full encoded byte count in 24-bit big-endian +0x000b..+0x000d */
    uint32_t cnt = (n > 0xfffffful) ? 0xffffffu : (uint32_t)n;
    j->core[0x000bu] = (uint8_t)(cnt >> 16);
    j->core[0x000cu] = (uint8_t)(cnt >> 8);
    j->core[0x000du] = (uint8_t)(cnt & 0xffu);
    if (j->core_wr) {
        j->core_wr[0x000bu] = j->core_wr[0x000cu] = j->core_wr[0x000du] = 1;
    }
    if (cap_log) {
        fprintf(stderr, "[cap] JPEG encode %ux%u (from %ux%u) -> 0x%08x %lu bytes (wrote %u, lim %u%s)\n",
                ew, eh, dma_w, dma_h, sa, n, wlen, lim, overflow ? " OVERFLOW" : "");
    }
    free(out);
    return overflow;
}

static int cap_jpg_encode(void)
{
    FrnJpgState j = { k10d_host_sdram, CAP_SDRAM_SIZE, false, bank_4003, wr_4003, bank_4003 + 0x0f00u };
    return frn_jpg_encode(&j);
}

/*
 * AnalyzeMarker (mode bit 3 = 1, en00e bit 3 = 1):
 * Derived from dispatch_apex_mode_events @ 0x105001fe (settings_entry_mgr_264.c:270-366)
 * and configure_sensor_readout_sequence @ 0x10500fe4 (sensor_sync_ctx.c:35-77):
 *   returns  0: valid SOI + SOF0..3 parsed -> 0x4003000f |= 0x08
 *   returns -1: missing SOI or corrupt/missing SOF -> 0x4003000f |= 0x04 (marker error)
 *   returns -2: valid SOI hit stream limit without SOF -> 0x40030ff6 |= 0x4000 (stream limit)
 */

int frn_jpg_analyze(const FrnJpgState *j)
{
    uint32_t sa  = b_rd32(j->dma, 0x28u);
    uint32_t lim = (uint32_t)b_rd16(j->dma, 0x24u) * 512u;
    uint32_t scan = (lim > 0 && lim < 65536u) ? lim : 65536u;
    const uint8_t *p = jpg_sdram_ptr(j, sa, scan);
    if (!p || scan < 4 || p[0] != 0xff || p[1] != 0xd8) {
        if (cap_log) {
            fprintf(stderr, "[cap] JPEG analyze 0x%08x -> ERR (bad/missing SOI)\n", sa);
        }
        return -1;
    }
    uint32_t off = 2;
    for (int i = 0; i < 64; i++) {
        if (off + 4 > scan) {
            if (cap_log) {
                fprintf(stderr, "[cap] JPEG analyze 0x%08x -> STREAM LIMIT (scan=%u)\n", sa, scan);
            }
            return -2;
        }
        if (p[off] != 0xff) {
            if (cap_log) {
                fprintf(stderr, "[cap] JPEG analyze 0x%08x -> ERR (non-marker at +%u)\n", sa, off);
            }
            return -1;
        }
        uint8_t m = p[off + 1];
        if (m == 0xd9 || m == 0xda) {
            if (cap_log) {
                fprintf(stderr, "[cap] JPEG analyze 0x%08x -> ERR (EOI/SOS before SOF)\n", sa);
            }
            return -1;
        }
        uint16_t len = (uint16_t)((p[off + 2] << 8) | p[off + 3]);
        if (len < 2) {
            return -1;
        }
        if (m >= 0xc0 && m <= 0xc3) {
            if (off + 12 > scan) {
                return -2;
            }
            uint16_t h = (uint16_t)((p[off + 5] << 8) | p[off + 6]);
            uint16_t w = (uint16_t)((p[off + 7] << 8) | p[off + 8]);
            uint8_t sf = p[off + 11];
            uint8_t f  = (sf == 0x11) ? 0 : (sf == 0x21) ? 1 : (sf == 0x22) ? 2 : 3;
            b_wr16(j->core, 0x0007u, h);
            b_wr16(j->core, 0x0009u, w);
            j->core[0x0000u] = (uint8_t)((j->core[0x0000u] & ~7u) | f);
            if (j->core_wr) {
                j->core_wr[0x0000u] = j->core_wr[0x0007u] = j->core_wr[0x0008u] =
                    j->core_wr[0x0009u] = j->core_wr[0x000au] = 1;
            }
            if (cap_log) {
                fprintf(stderr, "[cap] JPEG analyze 0x%08x -> %ux%u fmt=%u\n", sa, w, h, f);
            }
            return 0;
        }
        if (off + 2u + len > scan) {
            return -2;
        }
        off += 2u + len;
    }
    return -1;
}

static int cap_jpg_analyze(void)
{
    FrnJpgState j = { k10d_host_sdram, CAP_SDRAM_SIZE, false, bank_4003, wr_4003, bank_4003 + 0x0f00u };
    return frn_jpg_analyze(&j);
}

/*
 * JPEG Decode (mode bit 3 = 1, en00e bit 3 = 0 on K10D; resume bit 1 on K100D):
 * Derived from dispatch_apex_mode_events @ 0x105001fe (settings_entry_mgr_264.c:340-355)
 * and configure_and_start_sensor_readout @ 0x1050133c (sensor_sync_ctx.c:135-190):
 *   returns  0: decode OK -> 0x40030402 |= 0x0080 and 0x4003000f |= 0x40
 *   returns -1: corrupt stream or invalid DMA -> 0x4003000f |= 0x20 (decode error)
 */
int frn_jpg_decode(const FrnJpgState *j)
{
    uint32_t sa    = b_rd32(j->dma, 0x28u);
    uint32_t lim   = (uint32_t)b_rd16(j->dma, 0x24u) * 512u;
    uint32_t dma_w = b_rd16(j->dma, 0x04u);
    uint32_t dma_h = b_rd16(j->dma, 0x06u);
    uint32_t ystr  = b_rd16(j->dma, 0x02u);
    uint32_t cstr  = b_rd16(j->dma, 0x08u);
    uint32_t ya    = b_rd32(j->dma, 0x10u);
    uint32_t cba   = b_rd32(j->dma, 0x14u);
    uint32_t cra   = b_rd32(j->dma, 0x18u);
    int      sub   = j->core[0x0000u] & 7;
    /* 0x40030012 == 2 (K10D) or pixel DMA ctrl 0x01c0 (K100D 0x50060100) selects 4:2:0 planar output */
    int      out420 = (j->core[0x0012u] == 2u) || (sub == 2) ||
                      (j->sdram_alias && (b_rd16(j->dma, 0x00u) & 0x01c0u) != 0) ||
                      (cra > cba && (cra - cba) <= ((dma_h + 1u) >> 1) * cstr + 4096u);
    if (!lim) lim = 8 * 1024 * 1024;
    if (lim > 32 * 1024 * 1024) lim = 32 * 1024 * 1024;
    if (!dma_w || !dma_h || dma_w > 16384 || dma_h > 16384) return -1;
    if (!ystr) ystr = dma_w;
    if (!cstr) cstr = (sub == 0 && !out420) ? dma_w : (dma_w >> 1);

    const uint8_t *in = jpg_sdram_ptr(j, sa, lim);
    if (!in) return -1;
    uint8_t *pY  = jpg_sdram_ptr(j, ya,  dma_h * ystr);
    uint32_t ch  = out420 ? ((dma_h + 1u) >> 1) : dma_h;
    uint8_t *pCb = jpg_sdram_ptr(j, cba, ch * cstr);
    uint8_t *pCr = jpg_sdram_ptr(j, cra, ch * cstr);
    if (!pY || !pCb || !pCr) return -1;

    struct jpeg_decompress_struct d;
    CapJerr jerr;
    d.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = cap_jpg_err;
    jpeg_create_decompress(&d);
    if (sigsetjmp(jerr.jb, 0)) {
        jpeg_destroy_decompress(&d);
        if (cap_log) fprintf(stderr, "[cap] JPEG decode failed at 0x%08x\n", sa);
        return -1;
    }
    jpeg_mem_src(&d, in, lim);
    jpeg_read_header(&d, TRUE);
    d.out_color_space = JCS_YCbCr;
    d.do_fancy_upsampling = FALSE;
    jpeg_start_decompress(&d);

    uint32_t ow = d.output_width, oh = d.output_height;
    /* Real Milbeaut M-4 0x40030000 is a 1:1 HARDWARE decoder -- it decodes at the JPEG SOF size
     * (ow x oh), NOT the programmed 0x40030f04/0f06 (dma_w x dma_h). qemu-frn used to silently
     * SOFTWARE-RESIZE SOF -> programmed, which forgave the d361 playback bug where k10d_prime_decode
     * _jpeg programmed 640x480 for a 3872x2592 JPEG (LOAD false 5311962 3872 2592). The scan loop
     * below now decodes 1:1 UNCONDITIONALLY (programmed < SOF -> crop, as on silicon), so a wrong
     * programmed size produces the same garbage the hardware does -- there is no reason to let the
     * emulator do something the hardware cannot. [STRICT JPEG-DECODE] additionally logs the mismatch
     * as a diagnostic so the cause is obvious in test output. */
    {
        if (dma_w != ow || dma_h != oh) {   /* UNCONDITIONAL (d361): diagnostic for the 1:1-decode mismatch */
            static int jd = 0;
            if (!jd++) fprintf(stderr,
                "[STRICT JPEG-DECODE] 0x40030f04/f06 = %ux%u but JPEG SOF = %ux%u; real M-4 is a 1:1 HW "
                "decoder (decodes at SOF size), so the programmed size must match or the decode is "
                "garbage/fails -- program f04/f06 = SOF w/h (and downsample separately)\n",
                dma_w, dma_h, ow, oh);
        }
    }
    JSAMPARRAY row = d.mem->alloc_sarray((j_common_ptr)&d, JPOOL_IMAGE, ow * 3u, 1);
    while (d.output_scanline < oh) {
        uint32_t sy = d.output_scanline;
        jpeg_read_scanlines(&d, row, 1);
        uint32_t dy = sy;              /* 1:1 like the real HW decoder (no software resize) */
        if (dy >= dma_h) continue;     /* programmed height < SOF -> top crop, as on silicon */
        uint8_t *ry  = pY + (size_t)dy * ystr;
        uint32_t cy  = out420 ? (dy >> 1) : dy;
        int write_c  = (!out420) || ((dy & 1u) == 0);
        uint8_t *rcb = pCb + (size_t)cy * cstr;
        uint8_t *rcr = pCr + (size_t)cy * cstr;
        for (uint32_t dx = 0; dx < dma_w; dx++) {
            uint32_t sx = dx;              /* 1:1 like the real HW decoder; programmed width < SOF -> left crop */
            if (sx >= ow) sx = ow - 1u;
            ry[dx] = row[0][3 * sx];
            if (write_c && ((sub == 0 && !out420) || (dx & 1u) == 0)) {
                uint32_t cx = (sub == 0 && !out420) ? dx : (dx >> 1);
                if (cx < cstr) {
                    rcb[cx] = row[0][3 * sx + 1];
                    rcr[cx] = row[0][3 * sx + 2];
                }
            }
        }
    }
    jpeg_finish_decompress(&d);
    jpeg_destroy_decompress(&d);
    if (cap_log) {
        fprintf(stderr, "[cap] JPEG decode 0x%08x (%ux%u -> %ux%u sub=%d) -> Y=0x%08x\n",
                sa, ow, oh, dma_w, dma_h, sub, ya);
    }
    return 0;
}

static int cap_jpg_decode(void)
{
    FrnJpgState j = { k10d_host_sdram, CAP_SDRAM_SIZE, false, bank_4003, wr_4003, bank_4003 + 0x0f00u };
    return frn_jpg_decode(&j);
}
#else
int frn_jpg_analyze(const FrnJpgState *j) { (void)j; return -1; }
int frn_jpg_encode(const FrnJpgState *j) { (void)j; return -1; }
int frn_jpg_decode(const FrnJpgState *j) { (void)j; return -1; }
#endif /* CONFIG_VNC_JPEG */

int k10d_cap_enabled_init(void)
{
    if (k10d_cap_on < 0) {
        const char *e = getenv("FRN_CAP_MODEL");
        if (e && atoi(e) == 0) {
            k10d_cap_on = 0;
        } else {
            k10d_cap_on = (e && atoi(e) != 0) ? 1 : 0;
        }
        cap_log = getenv("FRN_CAP_LOG") ? 1 : 0;
    }
    return k10d_cap_on;
}

void k10d_cap_set_mem(uint8_t (*ld8)(uint32_t), void (*st8)(uint32_t, uint8_t))
{
    cap_ld8 = ld8;
    cap_st8 = st8;
}

int k10d_cap_read8(uint32_t a, uint32_t *v)
{
    if (!k10d_cap_enabled()) return 0;
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b) return 0;
    /* 0x4010C000..CFFF is a write-broadcast alias for 0x4010D000/E000/F000; reads return D000 (Body #2 d364). */
    if (a >= 0x4010c000u && a <= 0x4010cfffu) off = (off - 0xc000u) + 0xd000u;
    if (!wr[off] && !cap_is_status_reg(a)) return 0;
    *v = b[off];
    return 1;
}

int k10d_cap_read16(uint32_t a, uint32_t *v)
{
    if (!k10d_cap_enabled()) return 0;
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b || off + 1 >= CAP_BANK_SIZE) return 0;
    if (a >= 0x4010c000u && a <= 0x4010cffeu) off = (off - 0xc000u) + 0xd000u;
    if (!wr[off] && !wr[off + 1] && !cap_is_status_reg(a)) return 0;
    *v = b_rd16(b, off);
    /* B2Y register readback bit-widths measured live on silicon (Slice #49 + Body #2 d364): only
     * the implemented bits read back (e.g. write 0xFFFF to 0x40100400 reads 0x0300). */
    if (a >= 0x40100100u && a <= 0x40100126u) *v &= 0x07ffu;       /* OB offsets: 11-bit signed */
    else if (a == 0x40100200u) *v &= 0x00ffu;                      /* Clip/offset ctrl */
    else if (a >= 0x40100202u && a <= 0x40100208u) *v &= 0x0fffu;  /* Channel clip 1 */
    else if (a >= 0x40100214u && a <= 0x4010021au) *v &= 0x0fffu;  /* Pre-demosaic 12-bit clip */
    else if (a == 0x40100300u) *v &= 0x000fu;                      /* Demosaic edge-dir ctrl */
    else if (a == 0x40100400u) *v &= 0x0300u;                      /* CCM enable/ctrl: bits 8-9 */
    else if (a >= 0x40100402u && a <= 0x40100412u) *v &= 0x0fffu;  /* 9 CCM coeffs: 12-bit */
    else if (a >= 0x40100520u && a <= 0x4010053eu) *v &= 0x0fffu;  /* MCAS hue thresholds: 12-bit */
    else if (a == 0x40100542u || a == 0x40100546u ||
             a == 0x4010054au || a == 0x4010054eu) *v &= 0xf000u;  /* MCAS ID low half: bits 15-12 */
    else if (a == 0x40100700u) *v &= 0x70ffu;                      /* YNR ctrl/thr */
    else if (a == 0x40100702u) *v &= 0x03f0u;                      /* YNR center weight */
    else if (a == 0x40100704u) *v &= 0x007cu;                      /* YNR norm */
    else if (a == 0x40100800u) *v &= 0x800fu;                      /* 5x5 EE enable/mode */
    else if (a == 0x4010080eu) *v &= 0x1f1fu;                      /* 5x5 EE coring/gain (Q4) */
    else if (a == 0x40100900u) *v &= 0xc0ffu;                      /* Chroma-edge ctrl */
    else if (a == 0x40100902u || a == 0x40100904u ||
             a == 0x40100906u || a == 0x4010090au) *v &= 0x003fu;  /* Chroma-edge params */
    else if (a == 0x40100908u) *v &= 0x001fu;
    else if (a == 0x4010090cu) *v &= 0x0707u;
    else if (a == 0x40100a00u) *v &= 0x8b00u;                      /* B000/gamma enable */
    else if (a >= 0x40100a02u && a <= 0x40100a06u) *v &= 0x0fffu;  /* Pre-gamma R/G/B 12-bit clip */
    else if (a >= 0x40100b02u && a <= 0x40100b12u) *v &= 0x01ffu;  /* 9 chroma coeffs: 9-bit */
    else if (a == 0x40100d00u) *v &= 0x8077u;                      /* Downscaler ctrl */
    else if (a >= 0x40100d02u && a <= 0x40100d20u) *v &= 0x01feu;  /* Downscaler H/V FIR taps */
    else if (a == 0x40100e00u) *v &= 0xb333u;                      /* Chroma subsampling */
    return 1;
}

int k10d_cap_read32(uint32_t a, uint32_t *v)
{
    if (!k10d_cap_enabled()) return 0;
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b || off + 3 >= CAP_BANK_SIZE) return 0;
    if (!wr[off] && !wr[off + 1] && !wr[off + 2] && !wr[off + 3]) return 0;
    *v = b_rd32(b, off);
    if (a == 0x40100540u || a == 0x40100544u || a == 0x40100548u || a == 0x4010054cu)
        *v &= 0xfffff000u;                                         /* MCAS 5x4-bit IDs (Body #2) */
    return 1;
}

static void cap_log_wr(uint32_t a, uint32_t v, int sz, uint32_t pc, FILE *log)
{
    if (!cap_log) return;
    /* Skip 0x40104000..0x40107fff B2Y gamma/LUT table upload spam */
    if ((a & 0xffffc000u) == 0x40104000u) return;
    static int nlog = 0;
    if (nlog++ < 8000) {
        fprintf(log ? log : stderr, "[cap] W%d 0x%08x <- 0x%0*x (pc=0x%08x)\n",
                sz, a, sz * 2, v, pc);
    }
}

/* FRN_JIT lean tick (k10d_cap_tick_lean): between countdown expiries a tick only decrements, so the lean loop
 * skips those calls and applies the decrements in one step before the call on which the next countdown reaches
 * zero.  The countdowns are armed only by the write handlers below, which settle first; the banks change only
 * when a countdown expires (a normal tick), so every reader sees exactly the per-instruction state.  Unused by
 * the default loop: there cap_lean_skip and cap_lean_owed stay 0 and the settle is a no-op. */
long k10d_cap_lean_skip, k10d_cap_lean_owed;
uint32_t k10d_cap_irq_cached;

/* Recompute one bank's bit in k10d_cap_irq_cached whenever a CPU write or countdown expiry modifies
 * that bank. 0x40100000 (B2Y LUT/ISP registers) has no IRQ bits and returns immediately. */
static void cap_irq_update(uint32_t bank_hi)
{
    uint32_t bit = 0;
    int on = 0;
    switch (bank_hi) {
    case 0x40120000u:
        bit = 0x01u;
        on = (b_rd16(bank_4012, 0x8002u) & b_rd16(bank_4012, 0x8004u) & 0x0301u) != 0;
        break;
    case 0x40000000u:
        bit = 0x02u;
        for (int i = 0; i < 4; i++) {
            uint32_t en = b_rd16(bank_4000, 0xc210u + (uint32_t)i * 0x100u);
            uint32_t st = b_rd16(bank_4000, 0xc212u + (uint32_t)i * 0x100u);
            if ((en & st & 0x9800u) != 0) { on = 1; break; }
        }
        if (!on &&
            ((((b_rd16(bank_4000, 0x4006u) >> 8) & b_rd16(bank_4000, 0x4006u) & 0xfcu) != 0) ||
             (((b_rd16(bank_4000, 0x8006u) >> 8) & b_rd16(bank_4000, 0x8006u) & 0xfcu) != 0))) {
            on = 1;
        }
        break;
    case 0x400a0000u:
        bit = 0x04u;
        on = (b_rd16(bank_400a, 0x0030u) & b_rd16(bank_400a, 0x0032u) & 0x8000u) != 0;
        break;
    case 0x40030000u: {
        bit = 0x08u;
        uint16_t r402 = b_rd16(bank_4003, 0x0402u);
        on = ((b_rd16(bank_4003, 0x0ff4u) & b_rd16(bank_4003, 0x0ff6u) & 0xe000u) != 0) ||
             (((r402 >> 8) & r402 & 0xbcu) != 0) ||
             ((bank_4003[0x000eu] & bank_4003[0x000fu]) != 0);
        break;
    }
    case 0x40090000u:
        bit = 0x10u;
        on = (b_rd16(bank_4009, 0x0004u) & b_rd16(bank_4009, 0x0006u) & 0x8000u) != 0;
        break;
    case 0x400d0000u:
        bit = 0x20u;
        on = (b_rd16(bank_400d, 0x0004u) & b_rd16(bank_400d, 0x0006u) & 0x8000u) != 0;
        break;
    case 0x400e0000u:
        bit = 0x40u;
        on = (b_rd16(bank_400e, 0x0014u) & b_rd16(bank_400e, 0x0016u) & 0x8000u) != 0;
        break;
    default:
        return;
    }
    if (on) k10d_cap_irq_cached |= bit;
    else    k10d_cap_irq_cached &= ~bit;
}

static void cap_lean_settle(void)
{
    if (!k10d_cap_lean_owed) { k10d_cap_lean_skip = 0; return; }
    for (int i = 0; i < 4; i++) if (ccd_cd[i] > 0) ccd_cd[i] -= (int)k10d_cap_lean_owed;
    for (int i = 0; i < 2; i++) if (ob_cd[i] > 0) ob_cd[i] -= (int)k10d_cap_lean_owed;
    if (deint_cd > 0) deint_cd -= (int)k10d_cap_lean_owed;
    if (b2y_cd > 0) b2y_cd -= (int)k10d_cap_lean_owed;
    if (flt_cd > 0) flt_cd -= (int)k10d_cap_lean_owed;
    if (jpg_cd > 0) jpg_cd -= (int)k10d_cap_lean_owed;
    if (raw_cd > 0) raw_cd -= (int)k10d_cap_lean_owed;
    k10d_cap_lean_owed = 0; k10d_cap_lean_skip = 0;
}

int k10d_cap_write8(uint32_t a, uint32_t v, uint32_t pc, FILE *log)
{
    if (!k10d_cap_enabled()) return 0;
    cap_lean_settle();
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b) {
        uint32_t hi = a >> 16;
        if (cap_log && cap_seen_ccd && hi != 0x4004u && hi != 0x4005u && hi != 0x4006u && hi != 0x4007u && hi != 0x4009u) {
            cap_log_wr(a, v & 0xffu, 1, pc, log);
        }
        return 0;
    }
    cap_log_wr(a, v & 0xffu, 1, pc, log);
    wr[off] = 1;
    if (a == 0x4003000fu) {
        /* W0C status byte (clear_mmio_byte_at_4003000f writes 0 to clear) */
        b[off] &= (uint8_t)(v & 0xffu);
        cap_irq_update(0x40030000u);
        return 1;
    }
    b[off] = (uint8_t)v;
    cap_irq_update(a & 0xffff0000u);
    /* 0x4010C000..CFFF write-broadcasts simultaneously to D000 (R), E000 (G), F000 (B) (Body #2 d364). */
    if (a >= 0x4010c000u && a <= 0x4010cfffu) {
        uint32_t idx = off - 0xc000u;
        b[0xd000u + idx] = b[0xe000u + idx] = b[0xf000u + idx] = (uint8_t)v;
        wr[0xd000u + idx] = wr[0xe000u + idx] = wr[0xf000u + idx] = 1;
    }
    /*
     * JPEG core start: 0x40030001 <- 1.
     * Stock encode (configure_sensor_readout_params_10500602 @ 0x10500602),
     * decode (configure_and_start_sensor_readout @ 0x1050133c), and
     * AnalyzeMarker (sensor_sync_ctx.c:58,76) all enable:
     *   1. JPEG IF ready: 0x40030400 & 0xc000 == 0xc000
     *      (prime_jpeg_if_set_bit14 @ 0x104530f0, polled by 0x1045312e)
     *   2. Both JPEG DMA channels: 0x40030f00 & 0x4000 and 0x40030f20 & 0x4000
     *      (prime_jpeg_dma_10452b14 @ 0x10452b14)
     * Without these enables on real silicon the codec DMA cannot move data.
     */
    if (a == 0x40030001u && (v & 0x80u)) {
        /* prime_jpeg_teardown soft reset (bit7): real silicon CLEARS the encoded byte-count
         * registers 0x4003000b..0x4003000d to 0. A Layer-A encode that reads the count AFTER
         * teardown must see 0 (qemu used to return the stale count). Confirmed live Slice #48. */
        bank_4003[0x000bu] = 0; bank_4003[0x000cu] = 0; bank_4003[0x000du] = 0;
    }
    if (a == 0x40030001u && (v & 1u)) {
        uint16_t jif = b_rd16(bank_4003, 0x0400u);
        uint16_t dma0 = b_rd16(bank_4003, 0x0f00u);
        uint16_t dma2 = b_rd16(bank_4003, 0x0f20u);
        if ((jif & 0xc000u) != 0xc000u || !(dma0 & 0x4000u) || !(dma2 & 0x4000u)) {
            if (cap_log) {
                fprintf(log ? log : stderr,
                        "[cap] STRICT: JPEG start ignored (0x40030400=0x%04x "
                        "0x40030f00=0x%04x 0x40030f20=0x%04x pc=0x%08x)\n",
                        jif, dma0, dma2, pc);
            }
            return 1;
        }
        jpg_cd = 15000;
        if (cap_log) {
            fprintf(log ? log : stderr,
                    "[cap] JPEG start mode=0x%02x en402=0x%04x en00e=0x%02x "
                    "dma=%ux%u ystr=%u cstr=%u core=%ux%u lim=%u*512 "
                    "Y=0x%08x Cb=0x%08x Cr=0x%08x strm=0x%08x q0=%02x,%02x\n",
                    bank_4003[0x0000u], b_rd16(bank_4003, 0x0402u), bank_4003[0x000eu],
                    b_rd16(bank_4003, 0x0f04u), b_rd16(bank_4003, 0x0f06u),
                    b_rd16(bank_4003, 0x0f02u), b_rd16(bank_4003, 0x0f08u),
                    b_rd16(bank_4003, 0x0009u), b_rd16(bank_4003, 0x0007u),
                    b_rd16(bank_4003, 0x0f24u),
                    b_rd32(bank_4003, 0x0f10u), b_rd32(bank_4003, 0x0f14u),
                    b_rd32(bank_4003, 0x0f18u), b_rd32(bank_4003, 0x0f28u),
                    bank_4003[0x0100u], bank_4003[0x0140u]);
        }
    }
    return 1;
}

int k10d_cap_write16(uint32_t a, uint32_t v, uint32_t pc, FILE *log)
{
    if (!k10d_cap_enabled()) return 0;
    cap_lean_settle();
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b || off + 1 >= CAP_BANK_SIZE) {
        uint32_t hi = a >> 16;
        if (!b && cap_log && cap_seen_ccd && hi != 0x4004u && hi != 0x4005u && hi != 0x4006u && hi != 0x4007u && hi != 0x4009u) {
            cap_log_wr(a, v & 0xffffu, 2, pc, log);
        }
        return 0;
    }
    uint16_t val = (uint16_t)(v & 0xffffu);
    cap_log_wr(a, val, 2, pc, log);
    wr[off] = wr[off + 1] = 1;

    /* W1C status registers for 0x4000c212..c512 (CCD readout DMA ch0..3) */
    if (a == 0x4000c212u || a == 0x4000c312u || a == 0x4000c412u || a == 0x4000c512u) {
        uint16_t cur = b_rd16(b, off);
        b_wr16(b, off, (uint16_t)(cur & ~val));
        cap_irq_update(0x40000000u);
        return 1;
    }
    /* High-byte enable / low-byte W1C status: 0x40004006, 0x40008006, 0x40000006, 0x40030402 */
    if (a == 0x40004006u || a == 0x40008006u || a == 0x40000006u || a == 0x40030402u) {
        uint16_t cur = b_rd16(b, off);
        uint16_t hi = val & 0xff00u;
        uint16_t lo = (cur & 0x00ffu) & ~(val & 0x00ffu);
        b_wr16(b, off, (uint16_t)(hi | lo));
        cap_irq_update(a & 0xffff0000u);
        return 1;
    }
    /* Pure W1C status registers */
    if (a == 0x40030ff6u || a == 0x40090006u || a == 0x400a0032u || a == 0x400d0006u ||
        a == 0x400e0016u || a == 0x40128004u) {
        uint16_t cur = b_rd16(b, off);
        b_wr16(b, off, (uint16_t)(cur & ~val));
        cap_irq_update(a & 0xffff0000u);
        return 1;
    }

    b_wr16(b, off, val);
    cap_irq_update(a & 0xffff0000u);
    if (a >= 0x4010c000u && a <= 0x4010cffeu) {
        uint32_t idx = off - 0xc000u;
        b_wr16(b, 0xd000u + idx, val); b_wr16(b, 0xe000u + idx, val); b_wr16(b, 0xf000u + idx, val);
        wr[0xd000u + idx] = wr[0xd001u + idx] = 1;
        wr[0xe000u + idx] = wr[0xe001u + idx] = 1;
        wr[0xf000u + idx] = wr[0xf001u + idx] = 1;
    }

    /* JPEG DMA control 0x40030400: bit 15 mirrors bit 14 as ready ACK (0x1045312e polls 0xc000) */
    if (a == 0x40030400u) {
        uint16_t ack = (val & 0x4000u) ? (uint16_t)(val | 0x8000u) : (uint16_t)(val & ~0x8000u);
        b_wr16(b, off, ack);
    }

    /* CCD readout DMA ch0..3 start: 0x4000c240..c540 bit 14 (0x4000) while IRQ enabled */
    if (a == 0x4000c240u || a == 0x4000c340u || a == 0x4000c440u || a == 0x4000c540u) {
        int ch = (int)((a - 0x4000c240u) >> 8);
        if ((val & 0x4000u) && (b_rd16(bank_4000, 0xc210u + (uint32_t)ch * 0x100u) & 0x1000u)) {
            cap_seen_ccd = 1;
            ccd_cd[ch] = 20000;
            if (cap_log) {
                fprintf(log ? log : stderr, "[cap] CCD ch%d start -> dst=0x%08x\n",
                        ch, b_rd32(bank_4000, 0xc248u + (uint32_t)ch * 0x100u));
            }
        }
    }
    /* CCD OB units 0/1 start: 0x40004002 / 0x40008002 bit 0 (0x0001) while IRQ enabled */
    if (a == 0x40004002u && (val & 0x0001u) && (b_rd16(bank_4000, 0x4006u) & 0x1000u)) {
        ob_cd[0] = 15000;
    }
    if (a == 0x40008002u && (val & 0x0001u) && (b_rd16(bank_4000, 0x8006u) & 0x1000u)) {
        ob_cd[1] = 15000;
    }
    /* 0x400d0000 (Deinterlace/Shading/RAW reorder, vec 42): 0x400d0002 = xx01 while 0x400d0004 & 0x8000 */
    if (a == 0x400d0002u && (val & 0x0003u) == 0x0001u && (b_rd16(bank_400d, 0x0004u) & 0x8000u)) {
        /* [STRICT DEINT-RACE] 0x400D deinterlace launched while the 4-channel CCD readout DMA
         * (ccd_cd[0..3], vec 36) is still in flight -> the deinterlace races the live Field-1 DMA,
         * producing the 64-row transposed staircase between the previous and current frame. On real
         * silicon this is the Slice #48 bug: triggering on event 0xD00006 (Field-1 DMA ~31% done)
         * instead of waiting for 0xD00005 (all 8 Field-0+Field-1 DMA transfers complete). */
        int inflight = -1;
        for (int i = 0; i < 4; i++) if (ccd_cd[i] > 0) { inflight = i; break; }
        if (inflight >= 0) {
            static int dr = 0;
            if (!dr++) fprintf(log ? log : stderr, "[STRICT DEINT-RACE] 0x400D deinterlace started "
                "while CCD DMA ch%d still active (ccd_cd=%d) -> Field-1 64-row staircase; must wait for "
                "0xD00005 (all 4 channels done). pc=0x%08x\n", inflight, ccd_cd[inflight], pc);
        }
        deint_cd = 15000;
    }
    /*
     * 0x4010/0x40128 (B2Y Bayer->YCbCr develop, vec 34):
     * Stock ae_spi_transfer.c:415-417 & :676-678 always enable B2Y output DMA
     * (prime_sensor_fe_set_reg_8200 @ 0x1044d882 -> 0x40128200 = 0x4000) and
     * B2Y ISP/LUT core (prime_b2y_lut_set_reg_0000 @ 0x1044e20c -> 0x40100000 = 0x0040)
     * before triggering input DMA (0x40128100 bit 14) with 0x40128002 & 0x0300.
     */
    if (a == 0x40128100u && (val & 0x4000u) && (b_rd16(bank_4012, 0x8002u) & 0x0300u)) {
        uint16_t out_en = b_rd16(bank_4012, 0x8200u);
        uint16_t isp_en = b_rd16(bank_4010, 0x0000u);
        if (!(out_en & 0x4000u) || !(isp_en & 0x0040u)) {
            if (cap_log) {
                fprintf(log ? log : stderr,
                        "[cap] STRICT: B2Y start ignored (0x40128200=0x%04x "
                        "0x40100000=0x%04x pc=0x%08x)\n",
                        out_en, isp_en, pc);
            }
        } else {
            b2y_cd = 15000;
        }
    }
    /* 0x40090000 (RAW PEF lossless Huffman codec, vec 41): 0x40090002 bit 14 while 0x40090004 & 0x8000 */
    if (a == 0x40090002u && (val & 0x4000u) && (b_rd16(bank_4009, 0x0004u) & 0x8000u)) {
        raw_cd = 15000;
    }
    /* 0x400a0000 (Filter/Scale, vec 37): 0x400a0000 bit 14 while 0x400a0030 & 0x8000 */
    if (a == 0x400a0000u && (val & 0x4000u) && (b_rd16(bank_400a, 0x0030u) & 0x8000u)) {
        flt_cd = 15000;
        if (cap_log) {
            fprintf(log ? log : stderr, "[cap] 0x400a start mode=0x%04x\n", b_rd16(bank_400a, 0x0020u));
        }
    }
    return 1;
}

int k10d_cap_write32(uint32_t a, uint32_t v, uint32_t pc, FILE *log)
{
    if (!k10d_cap_enabled()) return 0;
    cap_lean_settle();
    uint32_t off;
    uint8_t *wr = NULL;
    uint8_t *b = cap_bank(a, &off, &wr);
    if (!b || off + 3 >= CAP_BANK_SIZE) {
        uint32_t hi = a >> 16;
        if (!b && cap_log && cap_seen_ccd && hi != 0x4004u && hi != 0x4005u && hi != 0x4006u && hi != 0x4007u && hi != 0x4009u) {
            cap_log_wr(a, v, 4, pc, log);
        }
        return 0;
    }
    cap_log_wr(a, v, 4, pc, log);
    wr[off] = wr[off + 1] = wr[off + 2] = wr[off + 3] = 1;
    b[off]     = (uint8_t)(v >> 24);
    b[off + 1] = (uint8_t)(v >> 16);
    b[off + 2] = (uint8_t)(v >> 8);
    b[off + 3] = (uint8_t)(v & 0xffu);
    cap_irq_update(a & 0xffff0000u);
    if (a >= 0x4010c000u && a <= 0x4010cffcu) {
        uint32_t idx = off - 0xc000u;
        for (uint32_t k = 0; k < 4u; k++) {
            uint8_t by = b[off + k];
            b[0xd000u + idx + k] = b[0xe000u + idx + k] = b[0xf000u + idx + k] = by;
            wr[0xd000u + idx + k] = wr[0xe000u + idx + k] = wr[0xf000u + idx + k] = 1;
        }
    }
    return 1;
}

/* ---- 0x400A0000 8x8 2D-DCT / IDCT engine (silicon Slice #20, DCTPROBE verified) ----
 * mode 0x400a0020 select bits (bank 0x3000 + flag 0x4000 stripped): 0x0800 = forward 8x8
 * 2D-DCT-II of (px-128) -> 12-bit signed, written 16-bit BE; 0x0400 = inverse IDCT of 16-bit
 * BE coeffs -> u8 (+128, clamp). src 0x400a0008 / dst 0x400a0018, strides 0x0002 / 0x0012,
 * dims 0x0004 / 0x0006. The transform and the filter LUTs are prime_dct400a_* (prime/prime_kernels.c). */
static void cap_400a_exec(void)
{
    uint16_t mode = b_rd16(bank_400a, 0x0020u);
    PrimeDctMode dm;
    int op = prime_dct400a_mode(mode, &dm);
    uint32_t src = b_rd32(bank_400a, 0x0008u) & 0x3ffffff0u;
    uint32_t dst = b_rd32(bank_400a, 0x0018u) & 0x3ffffff0u;
    uint32_t ss  = b_rd16(bank_400a, 0x0002u) & 0x1ff0u;
    uint32_t sw  = b_rd16(bank_400a, 0x0004u) & 0x1ff8u;
    uint32_t sh  = b_rd16(bank_400a, 0x0006u) & 0x0ff8u;
    uint32_t ds  = b_rd16(bank_400a, 0x0012u) & 0x1ff0u;
    if (!op || !sw || !sh || !ss || !ds) return;
    /* Body #1 ns per pixel: FDCT 11.3, IDCT 11.5, filter mode 0x0100 8.68 (the other filter modes are
     * unmeasured and billed like 0x0100). */
    k10d_dma_account(K10D_DMA_400A, (dm.fwd ? 11.3 : dm.inv ? 11.5 : 8.68) * sw * sh);
    k10d_dma_touch(0x80000000u | src, sh * ss, 0, "0x400A read");
    k10d_dma_touch(0x80000000u | dst, sh * ds, 1, "0x400A write");
    uint32_t sb = dm.inv ? 16u : 8u, db = dm.fwd ? 16u : 8u;   /* bytes per block row: coefficients are 16-bit */
    unsigned nbx = sw / 8, nby = sh / 8;
    for (unsigned by = 0; by < nby; by++)
        for (unsigned bx = 0; bx < nbx; bx++) {
            const uint8_t *s[8];
            uint8_t out[8][16], *d[8];
            for (int y = 0; y < 8; y++) {
                s[y] = cap_sdram_ptr(src + (by * 8 + y) * ss + bx * sb, sb);
                if (!s[y]) return;
                d[y] = out[y];
            }
            prime_dct400a_block(&dm, bank_400a, s, d);
            for (int y = 0; y < 8; y++) {
                uint8_t *r = cap_sdram_ptr(dst + (by * 8 + y) * ds + bx * db, db);
                if (!r) return;
                memcpy(r, out[y], db);
            }
        }
    if (cap_log) fprintf(stderr, "[cap] 0x400a %s %ux%u blocks mode=0x%04x\n",
                         dm.fwd ? "FDCT" : dm.inv ? "IDCT" : "FILTER", nbx, nby, mode);
}
void k10d_cap_tick(void)
{
    if (!k10d_cap_enabled()) return;
    for (int i = 0; i < 4; i++) {
        if (ccd_cd[i] > 0 && --ccd_cd[i] == 0) {
            ccd_cd[i] = -1;
            uint32_t o = 0xc212u + (uint32_t)i * 0x100u;
            b_wr16(bank_4000, o, (uint16_t)(b_rd16(bank_4000, o) | 0x1000u));
            cap_irq_update(0x40000000u);
        }
    }
    for (int i = 0; i < 2; i++) {
        if (ob_cd[i] > 0 && --ob_cd[i] == 0) {
            ob_cd[i] = -1;
            uint32_t o = (i == 0) ? 0x4006u : 0x8006u;
            b_wr16(bank_4000, o, (uint16_t)(b_rd16(bank_4000, o) | 0x0010u));
            cap_irq_update(0x40000000u);
        }
    }
    if (deint_cd > 0 && --deint_cd == 0) {
        deint_cd = -1;
        cap_deint_exec();
        b_wr16(bank_400d, 0x0006u, (uint16_t)(b_rd16(bank_400d, 0x0006u) | 0x8000u));
        cap_irq_update(0x400d0000u);
    }
    if (b2y_cd > 0 && --b2y_cd == 0) {
        b2y_cd = -1;
        cap_b2y_exec();
        b_wr16(bank_4012, 0x8100u, (uint16_t)(b_rd16(bank_4012, 0x8100u) & ~0x4000u));
        b_wr16(bank_4012, 0x8004u, (uint16_t)(b_rd16(bank_4012, 0x8004u) | 0x0100u));
        cap_irq_update(0x40120000u);
    }
    if (flt_cd > 0 && --flt_cd == 0) {
        flt_cd = -1;
        cap_400a_exec();
        b_wr16(bank_400a, 0x0000u, (uint16_t)(b_rd16(bank_400a, 0x0000u) & ~0x4000u));
        b_wr16(bank_400a, 0x0032u, (uint16_t)(b_rd16(bank_400a, 0x0032u) | 0x8000u));
        cap_irq_update(0x400a0000u);
    }
    if (jpg_cd > 0 && --jpg_cd == 0) {
        jpg_cd = -1;
        uint16_t en402 = b_rd16(bank_4003, 0x0402u);
        uint8_t  en00e = bank_4003[0x000eu];
        uint8_t  mode  = bank_4003[0x0000u];
        if ((mode & 0x08u) && (en00e & 0x08u)) {
            /* AnalyzeMarker (mode bit 3 = decode/analyze, en00e bit 3 = analyze) */
            int rc = 0;
#ifdef CONFIG_VNC_JPEG
            rc = cap_jpg_analyze();
#endif
            if (rc == 0) {
                bank_4003[0x000fu] |= 0x08u;
            } else if (rc == -2) {
                b_wr16(bank_4003, 0x0ff6u, (uint16_t)(b_rd16(bank_4003, 0x0ff6u) | 0x4000u));
            } else {
                bank_4003[0x000fu] |= 0x04u;
            }
        } else if (mode & 0x08u) {
            /* Decode (mode bit 3 = decode) */
            int rc = 0;
#ifdef CONFIG_VNC_JPEG
            rc = cap_jpg_decode();
#endif
            if (rc == 0) {
                b_wr16(bank_4003, 0x0402u, (uint16_t)(en402 | 0x0080u));
                bank_4003[0x000fu] |= 0x40u;
            } else {
                bank_4003[0x000fu] |= 0x20u;
            }
        } else {
            /* Encode (mode bit 3 clear) */
            int rc = 0;
#ifdef CONFIG_VNC_JPEG
            rc = cap_jpg_encode();
#endif
            if (rc >= 0) {
                /* Real Milbeaut M-4: a valid encode (even an oversized one) sets ff6 = 0xC081
                 * (bit15 done + bit14 + bit7 + bit0) AND st402 = 0x8080 (bit15 + bit7), verified on
                 * silicon (5.31 MB 10MP FFD8..FFD9 -> ff6=C081 st402=8080). ff6 bit14 is set on
                 * every valid encode (NOT an overflow flag). When the byte count hits the
                 * 0x40030f24*512 stream limit the hardware additionally sets ff6 bit13 (0x2000) ->
                 * ff6 = 0xE081, confirmed on silicon Slice #20. */
                b_wr16(bank_4003, 0x0ff6u, (uint16_t)(b_rd16(bank_4003, 0x0ff6u) | 0xc081u));
                b_wr16(bank_4003, 0x0402u, (uint16_t)(en402 | 0x8080u));
                if (rc == 1)   /* byte count exceeded the 0x40030f24 stream limit */
                    b_wr16(bank_4003, 0x0ff6u, (uint16_t)(b_rd16(bank_4003, 0x0ff6u) | 0x2000u));
            } else {
                b_wr16(bank_4003, 0x0402u, (uint16_t)(en402 | 0x0080u));   /* rejected: operation-done (bit7) only */
            }
        }
        cap_irq_update(0x40030000u);
    }
    if (raw_cd > 0 && --raw_cd == 0) {
        raw_cd = -1;
        cap_raw_exec();
        b_wr16(bank_4009, 0x0002u, (uint16_t)(b_rd16(bank_4009, 0x0002u) & ~0x4000u));
        b_wr16(bank_4009, 0x0006u, (uint16_t)(b_rd16(bank_4009, 0x0006u) | 0x8000u));
        cap_irq_update(0x40090000u);
    }
    (void)cap_ld8;
    (void)cap_st8;
}

int k10d_cap_irq34(void) { return (k10d_cap_irq_cached & 0x01u) != 0; }
int k10d_cap_irq36(void) { return (k10d_cap_irq_cached & 0x02u) != 0; }
int k10d_cap_irq37(void) { return (k10d_cap_irq_cached & 0x04u) != 0; }
int k10d_cap_irq38(void) { return (k10d_cap_irq_cached & 0x08u) != 0; }
int k10d_cap_irq41(void) { return (k10d_cap_irq_cached & 0x10u) != 0; }
int k10d_cap_irq42(void) { return (k10d_cap_irq_cached & 0x20u) != 0; }
int k10d_cap_irq44(void) { return (k10d_cap_irq_cached & 0x40u) != 0; }
int k10d_cap_irq47(void) { return 0; }

/* FRN_JIT: k10d_cap_tick with the no-op calls between countdown expiries skipped (see cap_lean_settle). */
void k10d_cap_tick_lean(void)
{
    if (k10d_cap_lean_skip > 0) { k10d_cap_lean_skip--; k10d_cap_lean_owed++; return; }
    cap_lean_settle();
    k10d_cap_tick();
    int m = 0;
#define CAP_MIN(x) do { if ((x) > 0 && (m == 0 || (x) < m)) m = (x); } while (0)
    for (int i = 0; i < 4; i++) CAP_MIN(ccd_cd[i]);
    for (int i = 0; i < 2; i++) CAP_MIN(ob_cd[i]);
    CAP_MIN(deint_cd); CAP_MIN(b2y_cd); CAP_MIN(flt_cd); CAP_MIN(jpg_cd); CAP_MIN(raw_cd);
#undef CAP_MIN
    /* the m-th call from now is the one where the smallest countdown reaches zero; the m-1 before it only
     * decrement.  No countdown armed: every call is a no-op until a write handler arms one (and settles). */
    k10d_cap_lean_skip = m ? m - 1 : (1L << 62);
}
