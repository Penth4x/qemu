/*
 * Milbeaut M-4 image engines: pixel arithmetic shared by the qemu-frn models and Film Lab.
 * See prime_kernels.h for the rules (no libc / libm / allocation; identical results on every target).
 * The silicon measurements behind each constant are described where the models use them
 * (hw/frn/k10d_capture.c, hw/frn/k10d_imgproc.c).
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "prime_kernels.h"

/* No fused multiply-add anywhere in this file: the DCT's doubles must round identically on every target
 * (clang honours the STDC pragma; GCC needs its own). */
#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(__GNUC__)
#pragma GCC optimize("fp-contract=off")
#endif

#include "prime_tables.inc"

static inline uint16_t rd16(const uint8_t *b, uint32_t o) { return (uint16_t)(((uint16_t)b[o] << 8) | b[o + 1]); }
static inline int sxt(uint32_t v, int bits)
{
    uint32_t sign = 1u << (bits - 1), mask = (1u << bits) - 1u;
    v &= mask;
    return (v & sign) ? (int)(v | ~mask) : (int)v;
}
static inline int clamp12(int a) { return a < 0 ? 0 : a > 4095 ? 4095 : a; }

const uint8_t *prime_srgb_lut(void) { return prime_srgb_lut_tab; }

/* ---- B2Y ---- */

void prime_b2y_from_regs(PrimeB2y *p, const uint8_t *bank_4010, const uint8_t *wr_4010, uint16_t reg_8108)
{
    int wb_r = rd16(bank_4010, 0x0140u), wb_b = rd16(bank_4010, 0x0142u);
    int wb_gr = rd16(bank_4010, 0x0144u), wb_gb = rd16(bank_4010, 0x0146u);
    p->gain[0] = wb_r ? wb_r : 0x100;
    p->gain[1] = wb_gr ? wb_gr : 0x100;
    p->gain[2] = wb_gb ? wb_gb : 0x100;
    p->gain[3] = wb_b ? wb_b : 0x100;
    p->ccm_on = (rd16(bank_4010, 0x400u) & 0x0100u) != 0;   /* clear: identity matrix, like silicon */
    int cc_nz = 0;
    for (int k = 0; k < 9; k++) {
        p->cc[k] = sxt(rd16(bank_4010, 0x0402u + (uint32_t)k * 2u), 12);
        if (p->cc[k]) cc_nz = 1;
    }
    if (!cc_nz || !p->ccm_on)
        for (int k = 0; k < 9; k++) p->cc[k] = (k % 4 == 0) ? 256 : 0;   /* identity */
    /* RGB -> YCbCr: real silicon (Slice #52/#53, bit-for-bit) uses 0x40100B02..0x40100B12, 9-bit signed
     * (0x0100 = 1.0), gated by 0x40100B00 bit15 -- NOT 12-bit like the CCM. 0x40100500 is a separate matrix
     * the B00-gated path ignores. e.g. Cb_R stored 0x01D5 = -43 at 9 bits (+469 at 12 bits: flat magenta). */
    int yc_nz = 0;
    for (int k = 0; k < 9; k++) {
        p->yc[k] = sxt(rd16(bank_4010, 0x0b02u + (uint32_t)k * 2u), 9);
        if (p->yc[k]) yc_nz = 1;
    }
    if (!yc_nz) {
        static const int bt601[9] = { 77, 150, 29, -43, -85, 128, 128, -107, -21 };
        for (int k = 0; k < 9; k++) p->yc[k] = bt601[k];
    }
    /* Output-stage gates (silicon Slice #52, verified live on IMGP0014.DNG): B00 bit15 clear bypasses the
     * matrix and writes (G, B, R) into (Y, Cb, Cr); A00 bit11 = sRGB gamma; C00 bit11 = Cb/Cr ^ 0x80 on both
     * paths. 0x40128108 bits 2:0 < 4 shift the 12-bit raw left by 2 (+2 EV); 4..7 (stock 7) is unity. The
     * gamma table is the uploaded 4096 bytes at 0x4010C000 when written (stock sRGB and Film Lab curves
     * bit-for-bit), else the computed sRGB fallback. */
    p->ycbcr_en = (rd16(bank_4010, 0x0b00u) & 0x8000u) != 0;
    p->gamma_en = (rd16(bank_4010, 0x0a00u) & 0x0800u) != 0;
    p->cbcr_xor = (rd16(bank_4010, 0x0c00u) & 0x0800u) != 0;
    p->ev_shl2 = (reg_8108 & 0x7u) < 4u;
    p->b000_en = (rd16(bank_4010, 0x0a00u) & 0x8000u) != 0;
    p->gamma_lut = wr_4010[0xc000u] ? &bank_4010[0xc000u] : prime_srgb_lut_tab;
    p->b000_lut = &bank_4010[0xb000u];
}

void prime_b2y_unpack_row(const PrimeB2y *p, const uint8_t *srow, uint32_t in_w, uint32_t x_start,
                          uint32_t sy, uint16_t *drow, uint32_t bw)
{
    /* Window column mirrors the row clamp (a +1 column offset here once swapped R/Gr and B/Gb: green/magenta). */
    for (uint32_t rx = 0; rx < bw; rx++) {
        uint32_t sx = (x_start + rx >= 2u) ? (x_start + rx - 2u) : 0u;
        if (sx >= in_w) sx = in_w - 1u;
        uint32_t o = (sx >> 1) * 3u;
        uint16_t v = (sx & 1u) == 0
            ? (uint16_t)(((uint16_t)srow[o] << 4) | (srow[o + 1] >> 4))
            : (uint16_t)(((uint16_t)(srow[o + 1] & 0x0fu) << 8) | srow[o + 2]);
        if (p->ev_shl2) { uint32_t vv = (uint32_t)v << 2; v = (uint16_t)(vv > 4095u ? 4095u : vv); }
        int site = (int)(((sy & 1u) << 1) | (sx & 1u));
        int gv = (v * p->gain[site]) >> 8;
        drow[rx] = (uint16_t)(gv > 4095 ? 4095 : gv);
    }
}

/* Silicon B2Y green demosaic, measured on Body #1 (d362): fitting the linear-bypass G output against
 * the WB-scaled source DNG with symmetric 5x5 kernels gives 1.5 LSB rms at R/B sites and 2.1 at G
 * sites (bilinear: 2-3.8). Weights x256, rows y-2..y+2. At G sites the native green is NOT passed
 * through: it is low-passed with its diagonal greens (the main reason silicon is less noisy). */
static inline int b2y_g_at_rb(const uint16_t *rm, const uint16_t *r0, const uint16_t *r1,
                              const uint16_t *r2, const uint16_t *rp, uint32_t c)
{
    int a = 44 * r1[c]
          + 58 * (r0[c] + r2[c] + r1[c - 1] + r1[c + 1])
          +  2 * (r0[c - 1] + r0[c + 1] + r2[c - 1] + r2[c + 1])
          -  8 * (rm[c] + rp[c] + r1[c - 2] + r1[c + 2])
          +  1 * (rm[c - 1] + rm[c + 1] + rp[c - 1] + rp[c + 1]
                  + r0[c - 2] + r0[c + 2] + r2[c - 2] + r2[c + 2])
          -  1 * (rm[c - 2] + rm[c + 2] + rp[c - 2] + rp[c + 2]);
    return clamp12(a >> 8);
}
static inline int b2y_g_at_g(const uint16_t *rm, const uint16_t *r0, const uint16_t *r1,
                             const uint16_t *r2, const uint16_t *rp, uint32_t c)
{
    int a = 120 * r1[c]
          +  25 * (r0[c - 1] + r0[c + 1] + r2[c - 1] + r2[c + 1])
          +  17 * (r0[c] + r2[c] + r1[c - 1] + r1[c + 1])
          +   3 * (rm[c] + rp[c] + r1[c - 2] + r1[c + 2])
          -   5 * (rm[c - 1] + rm[c + 1] + rp[c - 1] + rp[c + 1]
                   + r0[c - 2] + r0[c + 2] + r2[c - 2] + r2[c + 2])
          -   1 * (rm[c - 2] + rm[c + 2] + rp[c - 2] + rp[c + 2]);
    return clamp12(a >> 8);
}
/* Silicon B2Y red/blue demosaic, measured on Body #1 (d362) from a full-resolution 4:4:4 linear
 * dump (0x40128202 = 2, 0x40100e00 = 0x0122, WB 1.0): per-phase 5x5 fits give R 1.97, B 1.56 LSB
 * rms. R and B use the same kernels mirrored, pooled and symmetrised (x256, rows y-2..y+2):
 * NATIVE at the channel's own sites, PAIR_H where the same colour sits left/right (its transpose
 * where it sits above/below), DIAG where it sits on the diagonals. */
static const int b2y_k_native[5][5] = {
    {  7, -13,  24, -13,   7 }, { -13,   1,  25,   1, -13 }, {  24,  25, 132,  25,  24 },
    { -13,   1,  25,   1, -13 }, {  7, -13,  24, -13,   7 } };
static const int b2y_k_pair_h[5][5] = {
    { -7,  20, -11,  20,  -7 }, { -9,  -1,  17,  -1,  -9 }, { -9,  88,  74,  88,  -9 },
    { -9,  -1,  17,  -1,  -9 }, { -7,  20, -11,  20,  -7 } };
static const int b2y_k_diag[5][5] = {
    { -5, -12, -10, -12,  -5 }, { -12,  65,  26,  65, -12 }, { -10,  26,  48,  26, -10 },
    { -12,  65,  26,  65, -12 }, { -5, -12, -10, -12,  -5 } };
static inline int b2y_k5(const int k[5][5], int transpose, const uint16_t *rm, const uint16_t *r0,
                         const uint16_t *r1, const uint16_t *r2, const uint16_t *rp, uint32_t c)
{
    const uint16_t *rows[5] = { rm, r0, r1, r2, rp };
    int a = 0;
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            a += (transpose ? k[j][i] : k[i][j]) * rows[i][c + j - 2];
    return clamp12(a >> 8);
}

void prime_b2y_develop_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                           uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                           uint8_t *py, uint8_t *pcb, uint8_t *pcr, uint8_t *rcb, uint8_t *rcr)
{
    const uint16_t *rm = bayer + (uint32_t)y * bw;   /* row y-2 */
    const uint16_t *r0 = rm + bw, *r1 = r0 + bw, *r2 = r1 + bw, *rp = r2 + bw;
    const int *cc = p->cc, *yc = p->yc;
    int ypar = (int)((y + y0_par) & 1u);
    for (uint32_t x = 0; x < dev_w; x++) {
        int xpar = (int)((x + x0_par) & 1u);
        int R, G, B;
        uint32_t c = x + 2u;
        if (ypar == 0) {
            if (xpar == 0) {   /* R site */
                R = b2y_k5(b2y_k_native, 0, rm, r0, r1, r2, rp, c);
                G = b2y_g_at_rb(rm, r0, r1, r2, rp, c);
                B = b2y_k5(b2y_k_diag, 0, rm, r0, r1, r2, rp, c);
            } else {           /* Gr site */
                R = b2y_k5(b2y_k_pair_h, 0, rm, r0, r1, r2, rp, c);
                G = b2y_g_at_g(rm, r0, r1, r2, rp, c);
                B = b2y_k5(b2y_k_pair_h, 1, rm, r0, r1, r2, rp, c);
            }
        } else {
            if (xpar == 0) {   /* Gb site */
                R = b2y_k5(b2y_k_pair_h, 1, rm, r0, r1, r2, rp, c);
                G = b2y_g_at_g(rm, r0, r1, r2, rp, c);
                B = b2y_k5(b2y_k_pair_h, 0, rm, r0, r1, r2, rp, c);
            } else {           /* B site */
                R = b2y_k5(b2y_k_diag, 0, rm, r0, r1, r2, rp, c);
                G = b2y_g_at_rb(rm, r0, r1, r2, rp, c);
                B = b2y_k5(b2y_k_native, 0, rm, r0, r1, r2, rp, c);
            }
        }
        int rr = clamp12((cc[0] * R + cc[1] * G + cc[2] * B) >> 8);
        int gg = clamp12((cc[3] * R + cc[4] * G + cc[5] * B) >> 8);
        int bb = clamp12((cc[6] * R + cc[7] * G + cc[8] * B) >> 8);
        if (p->b000_en) {
            /* 0x4010B000 luma-indexed gain: g = B000[Y_lin]/128, RGB *= g (clamp 4095), before gamma: a 0 ms
             * hardware filmic tone-mapper (silicon s47). Y_lin uses BT.601 luma; the exact coefficients are
             * pending Keel's 1536/2048 threshold fit (a unity table is a no-op either way). */
            int ylin = clamp12((77 * rr + 150 * gg + 29 * bb) >> 8);
            int g = p->b000_lut[ylin];
            rr = (rr * g) >> 7; if (rr > 4095) rr = 4095;
            gg = (gg * g) >> 7; if (gg > 4095) gg = 4095;
            bb = (bb * g) >> 7; if (bb > 4095) bb = 4095;
        }
        /* sRGB gamma 12 -> 8 bit (0x40100A00 bit11). With gamma off, Body #1 outputs the LOW 8 bits
         * of the 12-bit value (it wraps, it does not scale; Keel d362). */
        int sr = p->gamma_en ? p->gamma_lut[rr] : (rr & 0xff);
        int sg = p->gamma_en ? p->gamma_lut[gg] : (gg & 0xff);
        int sb = p->gamma_en ? p->gamma_lut[bb] : (bb & 0xff);
        int Y, Cb, Cr;
        if (p->ycbcr_en) {
            Y = (yc[0] * sr + yc[1] * sg + yc[2] * sb + 128) >> 8;
            int cb = (yc[3] * sr + yc[4] * sg + yc[5] * sb + 128) >> 8;
            int cr = (yc[6] * sr + yc[7] * sg + yc[8] * sb + 128) >> 8;
            cb = cb < -128 ? -128 : cb > 127 ? 127 : cb;
            cr = cr < -128 ? -128 : cr > 127 ? 127 : cr;
            Cb = cb & 0xff;
            Cr = cr & 0xff;
        } else {
            Y = sg; Cb = sb; Cr = sr;
        }
        if (p->cbcr_xor) { Cb ^= 0x80; Cr ^= 0x80; }
        py[x] = (uint8_t)(Y < 0 ? 0 : Y > 255 ? 255 : Y);
        rcb[x] = (uint8_t)Cb;
        rcr[x] = (uint8_t)Cr;
    }
    /* 4:2:2 decimation: Body #1 applies a 6-tap low-pass centred on each pixel pair, [3 8 21 21 8 3] / 64
     * (fitted from 4:2:2 Cb/Cr against the 4:4:4 R/B dump of the same frame, d362), not a plain pair
     * average. Edges clamp. */
    static const int tap[6] = { 3, 8, 21, 21, 8, 3 };
    for (uint32_t cx = 0; cx < dev_w / 2u; cx++) {
        int acb = 32, acr = 32;
        for (int t = 0; t < 6; t++) {
            int xi = (int)(2u * cx) + t - 2;
            if (xi < 0) xi = 0; else if (xi >= (int)dev_w) xi = (int)dev_w - 1;
            acb += tap[t] * rcb[xi];
            acr += tap[t] * rcr[xi];
        }
        pcb[cx] = (uint8_t)(acb >> 6);
        pcr[cx] = (uint8_t)(acr >> 6);
    }
}

/* ---- 0x400A DCT ---- */

#define DCT_A0 0.35355339059327373   /* sqrt(1/8) */
#define DCT_A1 0.5                   /* sqrt(2/8) */

/* lrint() in the default rounding mode (nearest, ties to even) for |x| < 2^51. */
static long dct_round(double x)
{
    const double big = 6755399441055744.0;   /* 1.5 * 2^52 */
    volatile double t = x + big;
    return (long)(t - big);
}

static void dct_fwd8(const int f[64], int F[64])
{
    double G[64];
    for (int y = 0; y < 8; y++)
        for (int u = 0; u < 8; u++) {
            double s = 0;
            for (int x = 0; x < 8; x++) s += f[y * 8 + x] * prime_dct_cos[x][u];
            G[y * 8 + u] = s * (u == 0 ? DCT_A0 : DCT_A1);
        }
    for (int u = 0; u < 8; u++)
        for (int v = 0; v < 8; v++) {
            double s = 0;
            for (int y = 0; y < 8; y++) s += G[y * 8 + u] * prime_dct_cos[y][v];
            long q = dct_round(s * (v == 0 ? DCT_A0 : DCT_A1));
            if (q < -2048) q = -2048; else if (q > 2047) q = 2047;
            F[v * 8 + u] = (int)q;
        }
}
static void dct_inv8(const int F[64], int f[64])
{
    double H[64];
    for (int v = 0; v < 8; v++)
        for (int x = 0; x < 8; x++) {
            double s = 0;
            for (int u = 0; u < 8; u++) s += (u == 0 ? DCT_A0 : DCT_A1) * F[v * 8 + u] * prime_dct_cos[x][u];
            H[v * 8 + x] = s;
        }
    for (int x = 0; x < 8; x++)
        for (int y = 0; y < 8; y++) {
            double s = 0;
            for (int v = 0; v < 8; v++) s += (v == 0 ? DCT_A0 : DCT_A1) * H[v * 8 + x] * prime_dct_cos[y][v];
            f[y * 8 + x] = (int)dct_round(s);
        }
}

int prime_dct400a_mode(uint16_t mode, PrimeDctMode *m)
{
    unsigned ms = mode & ~0x7000u;   /* strip bank (0x3000) + flag bit 14 */
    m->fwd = (ms == 0x0800u);
    m->inv = (ms == 0x0400u);
    m->filt = (ms == 0x8000u || ms == 0x0000u || ms == 0x0100u || ms == 0x0200u);   /* 0x0000 == 0x8000 */
    m->use_c = (ms == 0x8000u || ms == 0x0000u || ms == 0x0200u);
    m->use_a = (ms == 0x8000u || ms == 0x0000u || ms == 0x0100u);
    m->lut_bank = ((mode >> 12) & 3u) * 0x200u;
    return m->fwd || m->inv || m->filt;
}

void prime_dct400a_block(const PrimeDctMode *m, const uint8_t *bank_400a,
                         const uint8_t *const src[8], uint8_t *const dst[8])
{
    int a[64], b[64];
    if (m->fwd) {
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) a[y * 8 + x] = (int)src[y][x] - 128;
        dct_fwd8(a, b);
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) {
                int c = b[y * 8 + x] & 0xfff;   /* 12-bit signed in the low 12 bits, big-endian */
                dst[y][x * 2] = (uint8_t)(c >> 8);
                dst[y][x * 2 + 1] = (uint8_t)(c & 0xff);
            }
        return;
    }
    if (m->inv) {
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) {
                int v = ((src[y][x * 2] << 8) | src[y][x * 2 + 1]) & 0xfff;
                a[y * 8 + x] = (v >= 0x800) ? v - 0x1000 : v;
            }
        dct_inv8(a, b);
    } else {   /* filter: FDCT(px - 128) -> LUT_C -> LUT_A -> IDCT (LUT_C before LUT_A, silicon s47) */
        int f[64];
        for (int y = 0; y < 8; y++)
            for (int x = 0; x < 8; x++) a[y * 8 + x] = (int)src[y][x] - 128;
        dct_fwd8(a, f);
        for (int i = 0; i < 64; i++) {
            int F = f[i];
            if (m->use_c) {   /* F_c = (F < 0) ? min(0, F + C) : (F + C), C 10-bit signed */
                int C = rd16(bank_400a, m->lut_bank + 0x0200u + (uint32_t)i * 2u) & 0x3ff;
                if (C & 0x200) C -= 0x400;
                F = (F < 0) ? (F + C < 0 ? F + C : 0) : (F + C);
            }
            if (m->use_a) {   /* F_a = trunc(F_c * A / 256), A Q8 */
                int A = rd16(bank_400a, m->lut_bank + 0x0100u + (uint32_t)i * 2u) & 0x3ff;
                F = (F * A) / 256;
            }
            f[i] = F;
        }
        dct_inv8(f, b);
    }
    for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++) {
            int px = b[y * 8 + x] + 128;
            dst[y][x] = (uint8_t)(px < 0 ? 0 : px > 255 ? 255 : px);
        }
}

/* ---- RESCON ---- */

void prime_rc_matrix(const uint16_t regs[16], int16_t m[4][4])
{
    for (int k = 0; k < 4; k++)
        for (int j = 0; j < 4; j++) {
            unsigned mv = regs[k * 4 + j] & 0x3ffu;                              /* signed 10-bit Q8 */
            m[k][j] = (mv & 0x200u) ? (int16_t)((int)mv - 0x400) : (int16_t)mv;
        }
}

void prime_rc_mat_lut(const uint8_t *const in[4], uint8_t *const out[4], uint32_t w, uint32_t rows,
                      uint32_t si, uint32_t so, const int16_t m[4][4], const uint8_t lut[4 * 256])
{
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++) {
            int in_v[4];
            for (int j = 0; j < 4; j++) in_v[j] = in[j] ? in[j][y * si + x] : 0;
            for (int k = 0; k < 4; k++) {
                if (!out[k]) continue;
                int acc = 0;
                for (int j = 0; j < 4; j++) acc += m[k][j] * in_v[j];   /* matrix first */
                acc = (acc + 128) >> 8;                                  /* Q8, round half up */
                /* 18-bit signed accumulator (silicon s47): the >> 8 result wraps to 10-bit signed [-512, 511]
                 * BEFORE the [0, 255] clamp, so a row summing past +511 wraps negative and clamps to 0 (the
                 * FORTIA50 cyan-grey solarization); +256..+511 clamps cleanly to 255. */
                acc = ((acc + 512) & 1023) - 512;
                int mc = acc < 0 ? 0 : acc > 255 ? 255 : acc;
                out[k][y * so + x] = lut[k * 0x100 + mc];                /* then LUT_k (silicon B_ORD=62) */
            }
        }
}

uint32_t prime_rc_resize_in_rows(uint32_t rows, uint32_t vr, uint32_t sv0)
{
    uint32_t clamp_rows = ((rows * vr) >> 8) + 2u;          /* bilinear clamp */
    uint32_t area_rows = ((sv0 + rows * vr) >> 8) + 2u;     /* furthest row the area average reads, + 1 */
    return clamp_rows > area_rows ? clamp_rows : area_rows;
}

/* Real Milbeaut M-4 interpolates bilinearly when upscaling; downscaling averages the covered area
 * (anti-aliasing). Source position = start + out * ratio. */
void prime_rc_resize(const uint8_t *in, uint8_t *out, uint32_t w, uint32_t rows, uint32_t si, uint32_t so,
                     uint32_t vr, uint32_t hr, uint32_t sv0, uint32_t sh0)
{
    int bilin = (vr <= 0x100u && hr <= 0x100u);
    uint32_t in_rows = ((rows * vr) >> 8) + 2u;
    for (uint32_t y = 0; y < rows; y++) {
        if (bilin) {
            uint32_t syf = sv0 + y * vr, sy = syf >> 8, fy = syf & 0xffu, sy1 = sy + 1u;
            if (sy >= in_rows) sy = in_rows - 1u;
            if (sy1 >= in_rows) sy1 = sy;
            for (uint32_t x = 0; x < w; x++) {
                uint32_t sxf = sh0 + x * hr, sx = sxf >> 8, fx = sxf & 0xffu, sx1 = sx + 1u;
                if (sx >= si) sx = si - 1u;
                if (sx1 >= si) sx1 = sx;
                int p00 = in[sy * si + sx], p01 = in[sy * si + sx1];
                int p10 = in[sy1 * si + sx], p11 = in[sy1 * si + sx1];
                int top = p00 * (256 - (int)fx) + p01 * (int)fx;
                int bot = p10 * (256 - (int)fx) + p11 * (int)fx;
                int val = (top * (256 - (int)fy) + bot * (int)fy + 32768) >> 16;
                out[y * so + x] = (uint8_t)(val < 0 ? 0 : val > 255 ? 255 : val);
            }
            continue;
        }
        uint32_t y0 = (sv0 + y * vr) >> 8;
        uint32_t y1 = (sv0 + (y + 1u) * vr) >> 8;
        if (y1 <= y0) y1 = y0 + 1u;
        for (uint32_t x = 0; x < w; x++) {
            uint32_t x0 = (sh0 + x * hr) >> 8;
            uint32_t x1 = (sh0 + (x + 1u) * hr) >> 8;
            if (x1 <= x0) x1 = x0 + 1u;
            if (x0 >= si) x0 = si - 1u;
            if (x1 > si) x1 = si;
            uint32_t sum = 0, cnt = 0;
            for (uint32_t sy = y0; sy < y1; sy++)
                for (uint32_t sx = x0; sx < x1; sx++) { sum += in[sy * si + sx]; cnt++; }
            out[y * so + x] = (uint8_t)(cnt ? (sum + (cnt >> 1)) / cnt : 0);
        }
    }
}

void prime_rc_conv3x3(const uint8_t *in, uint8_t *out, uint32_t w, uint32_t rows, uint32_t si, uint32_t so,
                      const int16_t k3[9], uint8_t *tmp)
{
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++) {
            int acc = 0;
            for (int dy = -1; dy <= 1; dy++) {
                int sy = (int)y + dy;
                if (sy < 0) sy = 0;
                if (sy >= (int)rows) sy = (int)rows - 1;
                for (int dx = -1; dx <= 1; dx++) {
                    int sx = (int)x + dx;
                    if (sx < 0) sx = 0;
                    if (sx >= (int)w) sx = (int)w - 1;
                    acc += k3[(dy + 1) * 3 + (dx + 1)] * in[(uint32_t)sy * si + (uint32_t)sx];
                }
            }
            acc = (acc + 128) >> 8;
            tmp[y * w + x] = (uint8_t)(acc < 0 ? 0 : acc > 255 ? 255 : acc);
        }
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++) out[y * so + x] = tmp[y * w + x];
}

void prime_rc_interleave(const uint8_t *const in[4], uint8_t *out, uint32_t w, uint32_t rows,
                         uint32_t si, uint32_t so)
{
    for (uint32_t y = 0; y < rows; y++)
        for (uint32_t x = 0; x < w; x++)
            for (int k = 0; k < 4; k++)
                out[y * so + 4 * x + k] = in[k] ? in[k][y * si + x] : 0;
}
