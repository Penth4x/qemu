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
static inline uint32_t rd32(const uint8_t *b, uint32_t o)
{
    return ((uint32_t)b[o] << 24) | ((uint32_t)b[o + 1] << 16) | ((uint32_t)b[o + 2] << 8) | b[o + 3];
}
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
    /* 11-bit signed OB / black-level offset (0x40100100=R, 0102=B, 0104=Gr, 0106=Gb, silicon Body #2 d364) */
    p->ob[0] = wr_4010[0x0100u] ? sxt(rd16(bank_4010, 0x0100u), 11) : 0;
    p->ob[1] = wr_4010[0x0104u] ? sxt(rd16(bank_4010, 0x0104u), 11) : 0;
    p->ob[2] = wr_4010[0x0106u] ? sxt(rd16(bank_4010, 0x0106u), 11) : 0;
    p->ob[3] = wr_4010[0x0102u] ? sxt(rd16(bank_4010, 0x0102u), 11) : 0;

    int wb_r = rd16(bank_4010, 0x0140u), wb_b = rd16(bank_4010, 0x0142u);
    int wb_gr = rd16(bank_4010, 0x0144u), wb_gb = rd16(bank_4010, 0x0146u);
    p->gain[0] = wb_r ? wb_r : 0x100;
    p->gain[1] = wb_gr ? wb_gr : 0x100;
    p->gain[2] = wb_gb ? wb_gb : 0x100;
    p->gain[3] = wb_b ? wb_b : 0x100;

    /* Pre-demosaic 12-bit channel clip (0x40100214..021A: R, Gr, Gb, B; default 4095 when unwritten/0) */
    for (int i = 0; i < 4; i++) {
        uint32_t a = 0x0214u + (uint32_t)i * 2u;
        int cv = wr_4010[a] ? (int)(rd16(bank_4010, a) & 0x0fffu) : 4095;
        p->pre_clip[i] = cv > 0 ? cv : 4095;
    }
    /* Pre-gamma 12-bit R/G/B clip (0x40100A02=R, 0A04=G, 0A06=B; silicon Body #2 d364) */
    for (int i = 0; i < 3; i++) {
        uint32_t a = 0x0a02u + (uint32_t)i * 2u;
        int cv = wr_4010[a] ? (int)(rd16(bank_4010, a) & 0x0fffu) : 4095;
        p->rgb_clip[i] = cv > 0 ? cv : 4095;
    }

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
    /* Output-stage gates (silicon Slice #52 + Body #2 d364): B00 bit15 clear bypasses the matrix and
     * writes (G, B, R) into (Y, Cb, Cr); A00 bit11 = gamma; C00 bit11 = Cb/Cr ^ 0x80 on both paths.
     * 0x40128108 bits 2:0 < 4 shift the 12-bit raw left by 2 (+2 EV); 4..7 (stock 7) is unity.
     * Per-channel 12->8 gamma LUTs live at 0x4010D000 (R), 0x4010E000 (G), 0x4010F000 (B); writing
     * 0x4010C000 broadcasts to all three on silicon (Body #2 d364). */
    p->ycbcr_en = (rd16(bank_4010, 0x0b00u) & 0x8000u) != 0;
    p->gamma_en = (rd16(bank_4010, 0x0a00u) & 0x0800u) != 0;
    p->cbcr_xor = (rd16(bank_4010, 0x0c00u) & 0x0800u) != 0;
    p->ev_shl2 = (reg_8108 & 0x7u) < 4u;
    p->b000_en = (rd16(bank_4010, 0x0a00u) & 0x8000u) != 0;
    const uint8_t *gamma_base = wr_4010[0xc000u] ? &bank_4010[0xc000u] : prime_srgb_lut_tab;
    p->gamma_r = wr_4010[0xd000u] ? &bank_4010[0xd000u] : gamma_base;
    p->gamma_g = wr_4010[0xe000u] ? &bank_4010[0xe000u] : gamma_base;
    p->gamma_b = wr_4010[0xf000u] ? &bank_4010[0xf000u] : gamma_base;
    p->b000_lut = &bank_4010[0xb000u];

    /* Output chroma subsampling (0x40100E00, silicon Body #2 d364): default 4:2:2 (0x8122);
     * bit 15 clear (0x0122) = 4:4:4; bit 15 set + bits 5:4 clear (0x8101) = 4:2:0. */
    if (wr_4010[0x0e00u]) {
        uint16_t r0e00 = rd16(bank_4010, 0x0e00u) & 0xb333u;
        if (!(r0e00 & 0x8000u)) p->chroma_mode = 1;
        else if ((r0e00 & 0x0030u) == 0u) p->chroma_mode = 2;
        else p->chroma_mode = 0;
    } else {
        p->chroma_mode = 0;
    }

    /* 12-sector MCAS (silicon Body #1 d361 + Body #2 d364): 0x40100506..0510 computes (Cb, Cr) for
     * quadrant + ratio classification against 0x40100520..053E (& 0x0fff, strict '>') selecting a
     * sector ID from 0x40100540..054C (left-aligned 5x4-bit nibbles, mask 0xfffff000; all-zero maps
     * every pixel to sector 0). Each sector matrix at 0x40100560 + s*0x20 is 9 x signed 14-bit Q10
     * (& 0x3ffc) with silicon row auto-normalization diag_eff = 1024 - off1 - off2. */
    int myc_nz = 0;
    for (int k = 0; k < 6; k++) {
        p->mcas_yc[k] = sxt(rd16(bank_4010, 0x0506u + (uint32_t)k * 2u), 9);
        if (p->mcas_yc[k]) myc_nz = 1;
    }
    if (!myc_nz) {
        static const int bt601_c[6] = { -43, -85, 128, 128, -107, -21 };
        for (int k = 0; k < 6; k++) p->mcas_yc[k] = bt601_c[k];
    }
    for (int q = 0; q < 4; q++) {
        for (int b = 0; b < 4; b++) {
            p->mcas_thr[q][b] = rd16(bank_4010, 0x0520u + (uint32_t)(q * 4 + b) * 2u) & 0x0fffu;
        }
        uint32_t ids = rd32(bank_4010, 0x0540u + (uint32_t)q * 4u);
        for (int b = 0; b < 5; b++) {
            uint8_t sid = (uint8_t)((ids >> (28 - b * 4)) & 0x0fu);
            p->mcas_id[q][b] = sid < 12u ? sid : 0u;
        }
    }
    p->mcas_en = 0;
    for (int s = 0; s < 12; s++) {
        uint32_t base = 0x0560u + (uint32_t)s * 0x20u;
        for (int k = 0; k < 9; k++) {
            int16_t v = (int16_t)sxt(rd16(bank_4010, base + (uint32_t)k * 2u) & 0x3ffcu, 14);
            p->mcas[s][k] = v;
            if ((k % 4 != 0) && v != 0) p->mcas_en = 1;
        }
    }

    /* B2Y YNR (0x40100700 / 0702 / 0704, silicon Body #2 d364): runs in 12-bit linear RGB BEFORE
     * B000 and gamma. bits 7:0 = threshold in 10-bit luma units (|dY_12| <= thr << 2, 0 = off);
     * bit 14 enables bright-peak suppression; 0702/0704 must equal 0x0100/0x0040 when written
     * (10-point Body #2 sweep proved silicon bypasses YNR for all other values). */
    uint16_t r0700 = rd16(bank_4010, 0x0700u);
    uint16_t r0702 = rd16(bank_4010, 0x0702u) & 0x03f0u;
    uint16_t r0704 = rd16(bank_4010, 0x0704u) & 0x007cu;
    int ynr_cfg_ok = (!wr_4010[0x0702u] || r0702 == 0x0100u) && (!wr_4010[0x0704u] || r0704 == 0x0040u);
    p->ynr_thr = (int)(r0700 & 0x00ffu);
    p->ynr_hi_en = (r0700 & 0x4000u) != 0;
    p->ynr_nondef_cfg = (p->ynr_thr > 0) && !ynr_cfg_ok;
    p->ynr_en = (p->ynr_thr > 0) && ynr_cfg_ok;

    /* B2Y 5x5 Edge Enhancement (0x40100800..080E + 0x40103000/4000/5000, silicon Body #2 d364):
     * runs in 12-bit linear RGB BEFORE B000 and gamma on Y_lin = (R + 2*G + B) >> 2.
     * 0800 bit 15 enables EE; 0802..080C hold [center, card1, card2, diag1, knight, diag2] in Q6;
     * 080E bits 12:8 = coring scale and bits 4:0 = edge gain (Q4: 16 = 1.0x, 17..31 wraps 1..15). */
    uint16_t r0800 = rd16(bank_4010, 0x0800u);
    uint16_t r080e = rd16(bank_4010, 0x080eu);
    int g_raw = (int)(r080e & 0x001fu);
    int c_raw = (int)((r080e >> 8) & 0x001fu);
    p->ee_gain = (g_raw == 16) ? 16 : (g_raw & 0x0f);
    p->ee_core = (c_raw == 16) ? 16 : (c_raw & 0x0f);
    p->ee_k[0] = sxt(rd16(bank_4010, 0x0802u) & 0x0ffcu, 12) >> 2;
    int ee_knz = p->ee_k[0] != 0;
    for (int k = 1; k < 6; k++) {
        p->ee_k[k] = sxt(rd16(bank_4010, 0x0802u + (uint32_t)k * 2u) & 0x03fcu, 10) >> 2;
        if (p->ee_k[k] != 0) ee_knz = 1;
    }
    p->ee_lut3000 = wr_4010[0x3000u] ? &bank_4010[0x3000u] : (const uint8_t *)0;
    p->ee_lut4000 = wr_4010[0x4000u] ? &bank_4010[0x4000u] : (const uint8_t *)0;
    p->ee_lut5000 = wr_4010[0x5000u] ? &bank_4010[0x5000u] : (const uint8_t *)0;
    p->ee_en = ((r0800 & 0x8000u) != 0) && ee_knz && (p->ee_gain > 0);

    /* Hardware Downscaler (0x40100D00..0D20, silicon Body #2 d364): M-of-N rational pixel-emit engine.
     * Each non-zero slot in 0..N-1 emits 1 output pixel/line per N input pixels/lines (stock 0x8001331c
     * table [0x0000, 0x0080, 0, ...] has M=1 -> exact 1/N). */
    uint16_t r0d00 = rd16(bank_4010, 0x0d00u) & 0x8077u;
    p->ds_en = (r0d00 & 0x8000u) != 0;
    p->ds_hdiv = (int)(r0d00 & 7u) + 1;
    p->ds_vdiv = (int)((r0d00 >> 4) & 7u) + 1;
    p->ds_hm = 0;
    p->ds_vm = 0;
    for (int t = 0; t < 8; t++) {
        p->ds_vtap[t] = (int16_t)(rd16(bank_4010, 0x0d02u + (uint32_t)t * 2u) & 0x01feu);
        p->ds_htap[t] = (int16_t)(rd16(bank_4010, 0x0d12u + (uint32_t)t * 2u) & 0x01feu);
        if (t < p->ds_vdiv && p->ds_vtap[t] != 0) p->ds_vm++;
        if (t < p->ds_hdiv && p->ds_htap[t] != 0) p->ds_hm++;
    }
}

void prime_b2y_unpack_row(const PrimeB2y *p, const uint8_t *srow, uint32_t in_w, uint32_t x_start,
                          uint32_t sy, uint16_t *drow, uint32_t bw)
{
    /* Window column mirrors the row clamp (a +1 column offset here once swapped R/Gr and B/Gb: green/magenta). */
    for (uint32_t rx = 0; rx < bw; rx++) {
        uint32_t sx = (x_start + rx >= 2u) ? (x_start + rx - 2u) : 0u;
        if (sx >= in_w) sx = in_w - 1u;
        uint32_t o = (sx >> 1) * 3u;
        int v = (sx & 1u) == 0
            ? (int)(((uint16_t)srow[o] << 4) | (srow[o + 1] >> 4))
            : (int)(((uint16_t)(srow[o + 1] & 0x0fu) << 8) | srow[o + 2]);
        if (p->ev_shl2) { v <<= 2; if (v > 4095) v = 4095; }
        int site = (int)(((sy & 1u) << 1) | (sx & 1u));
        v = clamp12(v + p->ob[site]);
        int gv = (v * p->gain[site]) >> 8;
        int lim = p->pre_clip[site];
        drow[rx] = (uint16_t)(gv > lim ? lim : gv);
    }
}

/* Silicon B2Y green demosaic, measured on Body #1 (d362) and constrained to exact zero cross-channel
 * leakage on flat saturated patches (Body #2 d364: unconstrained LLS leaked +8/+14 R+B into G,
 * creating a 3-LSB even/odd checkerboard zipper on saturated petals/bars that 5x5 EE amplified 5.5x).
 * Sums at R/B site: R=0, G=256, B=0; at G site: R=0, G=256, B=0. */
static inline int b2y_g_at_rb(const uint16_t *rm, const uint16_t *r0, const uint16_t *r1,
                              const uint16_t *r2, const uint16_t *rp, uint32_t c)
{
    int a = 36 * r1[c]
          + 62 * (r0[c] + r2[c] + r1[c - 1] + r1[c + 1])
          -  8 * (rm[c] + rp[c] + r1[c - 2] + r1[c + 2])
          +  1 * (rm[c - 1] + rm[c + 1] + rp[c - 1] + rp[c + 1]
                  + r0[c - 2] + r0[c + 2] + r2[c - 2] + r2[c + 2])
          -  1 * (rm[c - 2] + rm[c + 2] + rp[c - 2] + rp[c + 2]);
    return clamp12(a >> 8);
}
static inline int b2y_g_at_g(const uint16_t *rm, const uint16_t *r0, const uint16_t *r1,
                             const uint16_t *r2, const uint16_t *rp, uint32_t c)
{
    int a = 148 * r1[c]
          +  25 * (r0[c - 1] + r0[c + 1] + r2[c - 1] + r2[c + 1])
          +  10 * (r0[c] + r2[c] + r1[c - 1] + r1[c + 1])
          +   3 * (rm[c] + rp[c] + r1[c - 2] + r1[c + 2])
          -   5 * (rm[c - 1] + rm[c + 1] + rp[c - 1] + rp[c + 1]
                   + r0[c - 2] + r0[c + 2] + r2[c - 2] + r2[c + 2])
          -   1 * (rm[c - 2] + rm[c + 2] + rp[c - 2] + rp[c + 2]);
    return clamp12(a >> 8);
}
/* Silicon B2Y red/blue demosaic, measured on Body #1 (d362) from a full-resolution 4:4:4 linear
 * dump (0x40128202 = 2, 0x40100e00 = 0x0122, WB 1.0) and constrained to exact zero cross-channel
 * leakage (own-channel sum = 256, other-channel sums = 0 at every site; Body #2 d364). */
static const int b2y_k_native[5][5] = {
    {  7, -13,  24, -13,   7 }, { -13,   0,  26,   0, -13 }, {  24,  26, 132,  26,  24 },
    { -13,   0,  26,   0, -13 }, {  7, -13,  24, -13,   7 } };
static const int b2y_k_pair_h[5][5] = {
    { -7,  20, -11,  20,  -7 }, { -9,  -1,  18,  -1,  -9 }, { -9,  88,  72,  88,  -9 },
    { -9,  -1,  18,  -1,  -9 }, { -7,  20, -11,  20,  -7 } };
static const int b2y_k_diag[5][5] = {
    { -5, -12, -10, -12,  -5 }, { -12,  64,  24,  64, -12 }, { -10,  24,  60,  24, -10 },
    { -12,  64,  24,  64, -12 }, { -5, -12, -10, -12,  -5 } };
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

static inline void b2y_pixel_linear(const PrimeB2y *p, const uint16_t *rm, const uint16_t *r0,
                                    const uint16_t *r1, const uint16_t *r2, const uint16_t *rp,
                                    uint32_t c, int ypar, int xpar, int *rr_out, int *gg_out, int *bb_out)
{
    const int *cc = p->cc;
    int R, G, B;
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
    if (p->mcas_en) {
        /* 12-sector MCAS (silicon Body #1 d361 + Body #2 d364): classify linear RGB into
         * quadrant + hue ratio against 0x40100520..053E (strict '>'), look up sector ID in
         * 0x40100540..054C, apply row-normalized 3x3 Q10 matrix (diag = 1024 - off1 - off2). */
        const int *myc = p->mcas_yc;
        int64_t mcb = (int64_t)myc[0] * rr + (int64_t)myc[1] * gg + (int64_t)myc[2] * bb;
        int64_t mcr = (int64_t)myc[3] * rr + (int64_t)myc[4] * gg + (int64_t)myc[5] * bb;
        int64_t acb = mcb < 0 ? -mcb : mcb;
        int64_t acr = mcr < 0 ? -mcr : mcr;
        int64_t denom = acb + acr;
        int sec = 0;
        if (denom != 0) {
            int q;
            int64_t num;
            if (mcb >= 0 && mcr >= 0)      { q = 0; num = acb; }
            else if (mcb < 0 && mcr >= 0)  { q = 1; num = acr; }
            else if (mcb < 0 && mcr < 0)   { q = 2; num = acb; }
            else                           { q = 3; num = acr; }
            int64_t lhs = num * 0x0800;
            int bin = 4;
            for (int b = 0; b < 4; b++) {
                if (lhs > denom * (int64_t)p->mcas_thr[q][b]) { bin = b; break; }
            }
            sec = (int)p->mcas_id[q][bin];
        }
        const int16_t *m = p->mcas[sec];
        int d0 = 1024 - (int)m[1] - (int)m[2];
        int d1 = 1024 - (int)m[3] - (int)m[5];
        int d2 = 1024 - (int)m[6] - (int)m[7];
        int mr = (d0 * rr + (int)m[1] * gg + (int)m[2] * bb + 512) >> 10;
        int mg = ((int)m[3] * rr + d1 * gg + (int)m[5] * bb + 512) >> 10;
        int mb = ((int)m[6] * rr + (int)m[7] * gg + d2 * bb + 512) >> 10;
        rr = clamp12(mr);
        gg = clamp12(mg);
        bb = clamp12(mb);
    }
    *rr_out = rr; *gg_out = gg; *bb_out = bb;
}

static inline void b2y_pixel_finish(const PrimeB2y *p, int rr, int gg, int bb,
                                    uint8_t *py_out, uint8_t *cb_out, uint8_t *cr_out)
{
    if (p->b000_en) {
        /* 0x4010B000 luma-indexed gain: g = B000[Y_lin]/128, RGB *= g (clamp 4095), before gamma */
        int ylin = clamp12((77 * rr + 150 * gg + 29 * bb) >> 8);
        int g = p->b000_lut[ylin];
        rr = (rr * g) >> 7; if (rr > 4095) rr = 4095;
        gg = (gg * g) >> 7; if (gg > 4095) gg = 4095;
        bb = (bb * g) >> 7; if (bb > 4095) bb = 4095;
    }
    if (rr > p->rgb_clip[0]) rr = p->rgb_clip[0];
    if (gg > p->rgb_clip[1]) gg = p->rgb_clip[1];
    if (bb > p->rgb_clip[2]) bb = p->rgb_clip[2];
    /* Per-channel 12 -> 8 bit gamma (0x40100A00 bit11, D000=R, E000=G, F000=B; C000 broadcasts).
     * With gamma off, silicon outputs the low 8 bits (wraps, does not scale; Keel d362). */
    int sr = p->gamma_en ? p->gamma_r[rr] : (rr & 0xff);
    int sg = p->gamma_en ? p->gamma_g[gg] : (gg & 0xff);
    int sb = p->gamma_en ? p->gamma_b[bb] : (bb & 0xff);
    int Y, Cb, Cr;
    if (p->ycbcr_en) {
        const int *yc = p->yc;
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
    *py_out = (uint8_t)(Y < 0 ? 0 : Y > 255 ? 255 : Y);
    *cb_out = (uint8_t)Cb;
    *cr_out = (uint8_t)Cr;
}

static inline void b2y_emit_chroma(const PrimeB2y *p, uint32_t dev_w,
                                   const uint8_t *rcb, const uint8_t *rcr,
                                   uint8_t *pcb, uint8_t *pcr)
{
    if (p->chroma_mode == 1) {   /* 4:4:4 full-width chroma (0x40100E00 bit 15 clear) */
        for (uint32_t x = 0; x < dev_w; x++) { pcb[x] = rcb[x]; pcr[x] = rcr[x]; }
        return;
    }
    /* 4:2:2 (and horizontal stage of 4:2:0): 6-tap low-pass [3 8 21 21 8 3] / 64, edges clamp. */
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

void prime_b2y_linear_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                          uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                          uint16_t *r12, uint16_t *g12, uint16_t *b12)
{
    const uint16_t *rm = bayer + y * bw;   /* row y-2 */
    const uint16_t *r0 = rm + bw, *r1 = r0 + bw, *r2 = r1 + bw, *rp = r2 + bw;
    int ypar = (int)((y + y0_par) & 1u);
    for (uint32_t x = 0; x < dev_w; x++) {
        int rr, gg, bb;
        b2y_pixel_linear(p, rm, r0, r1, r2, rp, x + 2u, ypar, (int)((x + x0_par) & 1u), &rr, &gg, &bb);
        r12[x] = (uint16_t)rr;
        g12[x] = (uint16_t)gg;
        b12[x] = (uint16_t)bb;
    }
}

void prime_b2y_finish_row(const PrimeB2y *p, const uint16_t *r12, const uint16_t *g12, const uint16_t *b12,
                          uint32_t dev_w, uint8_t *py, uint8_t *pcb, uint8_t *pcr,
                          uint8_t *rcb, uint8_t *rcr)
{
    for (uint32_t x = 0; x < dev_w; x++)
        b2y_pixel_finish(p, r12[x], g12[x], b12[x], &py[x], &rcb[x], &rcr[x]);
    b2y_emit_chroma(p, dev_w, rcb, rcr, pcb, pcr);
}

void prime_b2y_develop_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                           uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                           uint8_t *py, uint8_t *pcb, uint8_t *pcr, uint8_t *rcb, uint8_t *rcr)
{
    const uint16_t *rm = bayer + y * bw;   /* row y-2 */
    const uint16_t *r0 = rm + bw, *r1 = r0 + bw, *r2 = r1 + bw, *rp = r2 + bw;
    int ypar = (int)((y + y0_par) & 1u);
    for (uint32_t x = 0; x < dev_w; x++) {
        int rr, gg, bb;
        b2y_pixel_linear(p, rm, r0, r1, r2, rp, x + 2u, ypar, (int)((x + x0_par) & 1u), &rr, &gg, &bb);
        b2y_pixel_finish(p, rr, gg, bb, &py[x], &rcb[x], &rcr[x]);
    }
    b2y_emit_chroma(p, dev_w, rcb, rcr, pcb, pcr);
}

static inline int b2y_ylin12(uint16_t r, uint16_t g, uint16_t b)
{
    /* Bayer-natural 1:2:1 linear luma (R + 2*G + B) >> 2, proven on Body #2 (d364):
     * pure R and pure B steps gave equal EE response (~12) while pure G gave ~2x (~27). */
    return ((int)r + ((int)g << 1) + (int)b) >> 2;
}

void prime_b2y_ynr_row(const PrimeB2y *p,
                       const uint16_t *const r_in[5], const uint16_t *const g_in[5],
                       const uint16_t *const b_in[5], uint32_t w,
                       uint16_t *r_out, uint16_t *g_out, uint16_t *b_out)
{
    if (!p->ynr_en || w < 5u) {
        for (uint32_t x = 0; x < w; x++) { r_out[x] = r_in[2][x]; g_out[x] = g_in[2][x]; b_out[x] = b_in[2][x]; }
        return;
    }
    /* 5x5 edge-preserving bilateral luma coring in 12-bit linear RGB (pre-B000/gamma, Body #2 d364):
     * threshold in 10-bit luma units (|dY_12| <= thr << 2), bit 14 gates bright-peak suppression,
     * delta dY = Y_filt - Y_lin added equally to R, G, B (clamp 0..4095). */
    static const int w5[5][5] = {
        { 1, 2, 3, 2, 1 },
        { 2, 4, 6, 4, 2 },
        { 3, 6, 48, 6, 3 },
        { 2, 4, 6, 4, 2 },
        { 1, 2, 3, 2, 1 },
    };
    int thr12 = p->ynr_thr << 2;
    int hi_en = p->ynr_hi_en;
    for (uint32_t x = 0; x < w; x++) {
        int c = b2y_ylin12(r_in[2][x], g_in[2][x], b_in[2][x]);
        int acc = c * 48, wsum = 48;
        for (int dy = 0; dy < 5; dy++) {
            for (int dx = -2; dx <= 2; dx++) {
                if (dy == 2 && dx == 0) continue;
                int sx = (int)x + dx;
                if (sx < 0) sx = 0; else if (sx >= (int)w) sx = (int)w - 1;
                int v = b2y_ylin12(r_in[dy][sx], g_in[dy][sx], b_in[dy][sx]);
                int diff = v - c;
                if (!hi_en && diff < 0) continue;
                int ad = diff < 0 ? -diff : diff;
                if (ad <= thr12) {
                    int wt = w5[dy][dx + 2];
                    acc += v * wt;
                    wsum += wt;
                }
            }
        }
        int yf = (acc + (wsum >> 1)) / wsum;
        int d = yf - c;
        r_out[x] = (uint16_t)clamp12((int)r_in[2][x] + d);
        g_out[x] = (uint16_t)clamp12((int)g_in[2][x] + d);
        b_out[x] = (uint16_t)clamp12((int)b_in[2][x] + d);
    }
}

/* Soft-knee shaping fallback in 12-bit ADU when 0x40105000 has not been uploaded:
 * quiet <=4 coring, linear slope ~3/8, smooth knee above 192 -> max 256 ADU. */
static inline int ee_default_shape5000(int idx)
{
    if (idx <= 4) return 0;
    int m = idx - 4;
    int s = (m * 3) >> 3;
    if (s > 192) s = 192 + ((s - 192) >> 1);
    return s > 256 ? 256 : s;
}

void prime_b2y_ee5x5_row(const PrimeB2y *p,
                         const uint16_t *const r_in[5], const uint16_t *const g_in[5],
                         const uint16_t *const b_in[5], uint32_t w,
                         uint16_t *r_out, uint16_t *g_out, uint16_t *b_out)
{
    if (!p->ee_en || w < 5u) {
        for (uint32_t x = 0; x < w; x++) { r_out[x] = r_in[2][x]; g_out[x] = g_in[2][x]; b_out[x] = b_in[2][x]; }
        return;
    }
    /* 5x5 Edge Enhancement in 12-bit linear RGB (pre-B000/gamma, Body #2 d364):
     *   - Y_lin = (R + 2*G + B) >> 2  (12-bit linear luma)
     *   - FIR taps: k0=center, k1=card1, k2=card2, k3=diag1, k4=knight, k5=diag2 (Q6)
     *   - hp = FIR(Y_lin) >> 6  (12-bit linear ADU)
     *   - yidx = pos ? (Y_lin >> 2) : (1024 + (Y_lin >> 2))  (10-bit linear luma index)
     *   - mag = (|hp| * ee_gain * T4000[yidx]) >> 12
     *   - core = (ee_core * T3000[yidx]) >> 6
     *   - idx = clamp(mag - core, 0, 1023)
     *   - delta_12bit = T5000[pos ? idx : 1024 + idx] & 0x3ff  (added to R, G, B before B000/gamma) */
    int k0 = p->ee_k[0], k1 = p->ee_k[1], k2 = p->ee_k[2];
    int k3 = p->ee_k[3], k4 = p->ee_k[4], k5 = p->ee_k[5];
    uint32_t gain = (uint32_t)p->ee_gain;
    int core_g = p->ee_core;
    const uint8_t *l3 = p->ee_lut3000, *l4 = p->ee_lut4000, *l5 = p->ee_lut5000;
    for (uint32_t x = 0; x < w; x++) {
        int xm2 = (int)x - 2; if (xm2 < 0) xm2 = 0;
        int xm1 = (int)x - 1; if (xm1 < 0) xm1 = 0;
        int xp1 = (int)x + 1; if (xp1 >= (int)w) xp1 = (int)w - 1;
        int xp2 = (int)x + 2; if (xp2 >= (int)w) xp2 = (int)w - 1;
        int c = b2y_ylin12(r_in[2][x], g_in[2][x], b_in[2][x]);
        int sc1 = b2y_ylin12(r_in[1][x],   g_in[1][x],   b_in[1][x])
                + b2y_ylin12(r_in[3][x],   g_in[3][x],   b_in[3][x])
                + b2y_ylin12(r_in[2][xm1], g_in[2][xm1], b_in[2][xm1])
                + b2y_ylin12(r_in[2][xp1], g_in[2][xp1], b_in[2][xp1]);
        int sc2 = k2 ? (b2y_ylin12(r_in[0][x],   g_in[0][x],   b_in[0][x])
                      + b2y_ylin12(r_in[4][x],   g_in[4][x],   b_in[4][x])
                      + b2y_ylin12(r_in[2][xm2], g_in[2][xm2], b_in[2][xm2])
                      + b2y_ylin12(r_in[2][xp2], g_in[2][xp2], b_in[2][xp2])) : 0;
        int sd1 = k3 ? (b2y_ylin12(r_in[1][xm1], g_in[1][xm1], b_in[1][xm1])
                      + b2y_ylin12(r_in[1][xp1], g_in[1][xp1], b_in[1][xp1])
                      + b2y_ylin12(r_in[3][xm1], g_in[3][xm1], b_in[3][xm1])
                      + b2y_ylin12(r_in[3][xp1], g_in[3][xp1], b_in[3][xp1])) : 0;
        int skn = k4 ? (b2y_ylin12(r_in[0][xm1], g_in[0][xm1], b_in[0][xm1])
                      + b2y_ylin12(r_in[0][xp1], g_in[0][xp1], b_in[0][xp1])
                      + b2y_ylin12(r_in[4][xm1], g_in[4][xm1], b_in[4][xm1])
                      + b2y_ylin12(r_in[4][xp1], g_in[4][xp1], b_in[4][xp1])
                      + b2y_ylin12(r_in[1][xm2], g_in[1][xm2], b_in[1][xm2])
                      + b2y_ylin12(r_in[1][xp2], g_in[1][xp2], b_in[1][xp2])
                      + b2y_ylin12(r_in[3][xm2], g_in[3][xm2], b_in[3][xm2])
                      + b2y_ylin12(r_in[3][xp2], g_in[3][xp2], b_in[3][xp2])) : 0;
        int sd2 = k5 ? (b2y_ylin12(r_in[0][xm2], g_in[0][xm2], b_in[0][xm2])
                      + b2y_ylin12(r_in[0][xp2], g_in[0][xp2], b_in[0][xp2])
                      + b2y_ylin12(r_in[4][xm2], g_in[4][xm2], b_in[4][xm2])
                      + b2y_ylin12(r_in[4][xp2], g_in[4][xp2], b_in[4][xp2])) : 0;
        int hp = (k0 * c + k1 * sc1 + k2 * sc2 + k3 * sd1 + k4 * skn + k5 * sd2) >> 6;
        if (!hp) {
            r_out[x] = r_in[2][x]; g_out[x] = g_in[2][x]; b_out[x] = b_in[2][x];
            continue;
        }
        int pos = hp > 0;
        uint32_t ahp = (uint32_t)(pos ? hp : -hp);
        uint32_t yidx = (uint32_t)(pos ? (c >> 2) : (1024 + (c >> 2)));
        uint32_t t4 = l4 ? (uint32_t)(rd16(l4, yidx * 2u) & 0x00ffu) : 255u;
        int t3 = l3 ? (int)(rd16(l3, yidx * 2u) & 0x00ffu) : 0;
        int mag = (int)((ahp * gain * t4) >> 12);
        int core = (core_g * t3) >> 6;
        int idx = mag - core;
        if (idx <= 0) {
            r_out[x] = r_in[2][x]; g_out[x] = g_in[2][x]; b_out[x] = b_in[2][x];
            continue;
        }
        if (idx > 1023) idx = 1023;
        uint32_t eidx = (uint32_t)(pos ? idx : (1024 + idx));
        int delta = l5 ? (int)(rd16(l5, eidx * 2u) & 0x03ffu) : ee_default_shape5000(idx);
        int sd = pos ? delta : -delta;
        r_out[x] = (uint16_t)clamp12((int)r_in[2][x] + sd);
        g_out[x] = (uint16_t)clamp12((int)g_in[2][x] + sd);
        b_out[x] = (uint16_t)clamp12((int)b_in[2][x] + sd);
    }
}

uint32_t prime_b2y_ds_out_dim(uint32_t n, int period, const int16_t slots[8])
{
    if (period <= 1) return n;
    if (period > 8) period = 8;
    uint32_t full = n / (uint32_t)period;
    uint32_t rem  = n % (uint32_t)period;
    uint32_t m_full = 0, m_rem = 0;
    for (int t = 0; t < period; t++) {
        if (slots[t] != 0) {
            m_full++;
            if ((uint32_t)t < rem) m_rem++;
        }
    }
    return full * m_full + m_rem;
}

void prime_b2y_downscale_plane(const PrimeB2y *p, uint8_t *plane, uint32_t w, uint32_t h,
                               uint32_t stride, uint8_t *tmp)
{
    if (!p->ds_en || (p->ds_hdiv <= 1 && p->ds_vdiv <= 1) || !w || !h) return;
    uint32_t hd = (uint32_t)p->ds_hdiv, vd = (uint32_t)p->ds_vdiv;
    uint32_t dw = prime_b2y_ds_out_dim(w, p->ds_hdiv, p->ds_htap);
    uint32_t dh = prime_b2y_ds_out_dim(h, p->ds_vdiv, p->ds_vtap);
    if (!dw || !dh) return;
    /* Horizontal pass: for each row y, emit src[x] at every active slot (ds_htap[x % hd] != 0). */
    for (uint32_t y = 0; y < h; y++) {
        const uint8_t *src = plane + y * stride;
        uint8_t *dst = tmp + y * dw;
        if (hd <= 1u) {
            for (uint32_t x = 0; x < w; x++) dst[x] = src[x];
        } else {
            uint32_t ox = 0;
            for (uint32_t x = 0; x < w; x++) {
                if (p->ds_htap[x % hd] != 0) dst[ox++] = src[x];
            }
        }
    }
    /* Vertical pass: emit every active row (ds_vtap[y % vd] != 0) into top-left dw x dh of plane. */
    uint32_t oy = 0;
    for (uint32_t y = 0; y < h; y++) {
        if (vd > 1u && p->ds_vtap[y % vd] == 0) continue;
        const uint8_t *src = tmp + y * dw;
        uint8_t *dst = plane + oy * stride;
        for (uint32_t ox = 0; ox < dw; ox++) dst[ox] = src[ox];
        oy++;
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

/* ---- IMGP Engine B (0x40060100): hardware 2D dihedral rotation / mirror ---- */

void prime_imgp_b_xform(uint16_t mode, const uint8_t *src, uint8_t *dst,
                        uint32_t w, uint32_t h, uint32_t si, uint32_t so)
{
    unsigned op = (mode >> 2) & 7u;
    unsigned sub = mode & 3u;
    if (!w || !h) return;
    if (op < 4u) {
        /* 90-degree dihedral transforms (silicon Body #2 d364):
         * op=0: 90 CW  dst[oy,ox] = src[h-1-ox, oy]
         * op=1: 90 CCW dst[oy,ox] = src[ox,     w-1-oy]
         * op=2: anti-T dst[oy,ox] = src[h-1-ox, w-1-oy]
         * op=3: trans  dst[oy,ox] = src[ox,     oy]
         * sub=2: 2x vertical row doubling (oy -> oy >> 1) for 4:2:2 chroma rotation.
         * sub=1: 2:1 vertical pair average (out_h = w / 2) for 4:2:2 -> 4:2:0 rotation. */
        if (sub == 1u) {
            uint32_t oh = w >> 1;
            for (uint32_t oy = 0; oy < oh; oy++) {
                uint32_t c0 = oy * 2u, c1 = c0 + 1u;
                if (op == 1u || op == 2u) { c0 = w - 1u - c0; c1 = w - 1u - c1; }
                for (uint32_t ox = 0; ox < h; ox++) {
                    uint32_t sr = (op == 0u || op == 2u) ? (h - 1u - ox) : ox;
                    dst[oy * so + ox] = (uint8_t)(((int)src[sr * si + c0] + (int)src[sr * si + c1] + 1) >> 1);
                }
            }
            return;
        }
        for (uint32_t oy = 0; oy < w; oy++) {
            uint32_t sy_in = (sub == 2u) ? (oy >> 1) : oy;
            uint32_t sc = (op == 1u || op == 2u) ? (w - 1u - sy_in) : sy_in;
            for (uint32_t ox = 0; ox < h; ox++) {
                uint32_t sr = (op == 0u || op == 2u) ? (h - 1u - ox) : ox;
                dst[oy * so + ox] = src[sr * si + sc];
            }
        }
    } else if (op == 4u) {         /* 180 deg rotation */
        for (uint32_t oy = 0; oy < h; oy++)
            for (uint32_t ox = 0; ox < w; ox++)
                dst[oy * so + ox] = src[(h - 1u - oy) * si + (w - 1u - ox)];
    } else if (op == 5u) {         /* horizontal flip */
        for (uint32_t oy = 0; oy < h; oy++)
            for (uint32_t ox = 0; ox < w; ox++)
                dst[oy * so + ox] = src[oy * si + (w - 1u - ox)];
    } else if (op == 6u) {         /* vertical flip */
        for (uint32_t oy = 0; oy < h; oy++)
            for (uint32_t ox = 0; ox < w; ox++)
                dst[oy * so + ox] = src[(h - 1u - oy) * si + ox];
    }
}

/* ---- IMGP Engine C (0x400600C0): 12-bit BE packed Bayer arithmetic & spatial filter ---- */

static inline uint16_t raw12_rd(const uint8_t *row, uint32_t x)
{
    uint32_t o = (x >> 1) * 3u;
    return (x & 1u) == 0u
        ? (uint16_t)(((uint16_t)row[o] << 4) | (row[o + 1u] >> 4))
        : (uint16_t)(((uint16_t)(row[o + 1u] & 0x0fu) << 8) | row[o + 2u]);
}

static inline void raw12_wr_pair(uint8_t *row, uint32_t x, uint16_t a, uint16_t b)
{
    uint32_t o = (x >> 1) * 3u;
    row[o]      = (uint8_t)(a >> 4);
    row[o + 1u] = (uint8_t)(((a & 0x0fu) << 4) | (b >> 8));
    row[o + 2u] = (uint8_t)(b & 0xffu);
}

uint16_t prime_imgp_c_raw12(uint16_t mode, uint16_t phase_d8,
                            const uint8_t *src0, const uint8_t *src1, uint8_t *dst,
                            uint32_t w, uint32_t h, uint32_t s0_px, uint32_t s1_px, uint32_t dst_px,
                            const uint16_t da[4], const uint16_t e2[4], uint16_t clip_max,
                            uint16_t *scratch)
{
    if (!w || !h || !src0) return 0u;
    uint32_t sb0 = (s0_px * 3u) >> 1;
    uint32_t sb1 = (s1_px * 3u) >> 1;
    uint32_t sbd = (dst_px * 3u) >> 1;
    int lim = (clip_max & 0x0fffu) ? (int)(clip_max & 0x0fffu) : 4095;
    unsigned m = mode & 0xffu;
    /* 0x400600D8 Bayer phase mapping (0=RGGB, 2=GRBG, 3=GBRG, 1=BGGR) */
    unsigned pxor = (phase_d8 == 2u) ? 1u : (phase_d8 == 3u) ? 2u : (phase_d8 == 1u) ? 3u : 0u;

    if (m == 0x00u || m == 0x01u) {
        /* Per-Bayer-channel Q7 weighted blend / dark-frame subtract (silicon Body #2 d364):
         * out = clamp((sxt12(da[site]) * src0 + sxt12(e2[site]) * src1) >> 7, 0, lim) */
        if (!dst) return 0u;
        int w0[4], w1[4];
        for (int s = 0; s < 4; s++) { w0[s] = sxt(da[s], 12); w1[s] = sxt(e2[s], 12); }
        for (uint32_t y = 0; y < h; y++) {
            const uint8_t *r0 = src0 + y * sb0;
            const uint8_t *r1 = src1 ? (src1 + y * sb1) : (const uint8_t *)0;
            uint8_t *rd = dst + y * sbd;
            for (uint32_t x = 0; x + 1u < w; x += 2u) {
                uint16_t pair[2];
                for (uint32_t k = 0; k < 2u; k++) {
                    uint32_t xx = x + k;
                    unsigned site = (((y & 1u) << 1) | (xx & 1u)) ^ pxor;
                    int p0 = (int)raw12_rd(r0, xx);
                    int p1 = r1 ? (int)raw12_rd(r1, xx) : 0;
                    int v = (w0[site] * p0 + w1[site] * p1) >> 7;
                    if (v < 0) v = 0; else if (v > lim) v = lim;
                    pair[k] = (uint16_t)v;
                }
                raw12_wr_pair(rd, x, pair[0], pair[1]);
            }
        }
        return 0u;
    }

    if (m == 0x03u || m == 0x83u) {
        /* Hot-pixel / threshold counter (returns saturated 16-bit count for 0x400600F4; dst untouched) */
        uint32_t cnt = 0;
        int thr = (int)(da[0] & 0x0fffu);
        for (uint32_t y = 0; y < h; y++) {
            const uint8_t *r0 = src0 + y * sb0;
            for (uint32_t x = 0; x < w; x++) {
                if ((int)raw12_rd(r0, x) >= thr) {
                    if (cnt < 0xffffu) cnt++;
                }
            }
        }
        return (uint16_t)cnt;
    }

    if ((m == 0x02u || m == 0x05u || m == 0x06u) && dst && scratch) {
        /* Spatial same-color Bayer filters (silicon Body #2 d364):
         * m=0x02: 3x3 same-color blur (8*c + 7*sum_8_nb) >> 6 (bit-exact: 3000 on 1000 -> 1250 / 1218)
         * m=0x05: same-color hot-pixel suppression (replaces single-pixel outliers with neighbor mean)
         * m=0x06: 5x5 same-color blur (8*c + 7*sum_8_nb2 + 4*sum_16_nb4) >> 7 (bit-exact: 1125 / 1109) */
        for (uint32_t y = 0; y < h; y++) {
            const uint8_t *r0 = src0 + y * sb0;
            uint16_t *u = scratch + y * w;
            for (uint32_t x = 0; x < w; x++) u[x] = raw12_rd(r0, x);
        }
        for (uint32_t y = 0; y < h; y++) {
            uint8_t *rd = dst + y * sbd;
            for (uint32_t x = 0; x + 1u < w; x += 2u) {
                uint16_t pair[2];
                for (uint32_t k = 0; k < 2u; k++) {
                    int xx = (int)(x + k), yy = (int)y;
                    int c = (int)scratch[y * w + (uint32_t)xx];
                    int sum8 = 0, mx = 0, mn = 4095;
                    for (int dy = -2; dy <= 2; dy += 2) {
                        int sy = yy + dy;
                        if (sy < 0) sy = (yy & 1);
                        else if (sy >= (int)h) sy = (int)h - 2 + (yy & 1);
                        for (int dx = -2; dx <= 2; dx += 2) {
                            if (dy == 0 && dx == 0) continue;
                            int sx = xx + dx;
                            if (sx < 0) sx = (xx & 1);
                            else if (sx >= (int)w) sx = (int)w - 2 + (xx & 1);
                            int nv = (int)scratch[(uint32_t)sy * w + (uint32_t)sx];
                            sum8 += nv;
                            if (nv > mx) mx = nv;
                            if (nv < mn) mn = nv;
                        }
                    }
                    int v;
                    if (m == 0x02u) {
                        v = (8 * c + 7 * sum8) >> 6;
                    } else if (m == 0x05u) {
                        int mean = (sum8 + 4) >> 3;
                        int spread = mx - mn;
                        int d = c - mean;
                        if (d < 0) d = -d;
                        v = (d > spread + 64) ? mean : c;
                    } else {
                        int sum16 = 0;
                        for (int dy = -4; dy <= 4; dy += 2) {
                            int sy = yy + dy;
                            if (sy < 0) sy = (yy & 1);
                            else if (sy >= (int)h) sy = (int)h - 2 + (yy & 1);
                            for (int dx = -4; dx <= 4; dx += 2) {
                                if (dy >= -2 && dy <= 2 && dx >= -2 && dx <= 2) continue;
                                int sx = xx + dx;
                                if (sx < 0) sx = (xx & 1);
                                else if (sx >= (int)w) sx = (int)w - 2 + (xx & 1);
                                sum16 += (int)scratch[(uint32_t)sy * w + (uint32_t)sx];
                            }
                        }
                        v = (8 * c + 7 * sum8 + 4 * sum16) >> 7;
                    }
                    if (v < 0) v = 0; else if (v > lim) v = lim;
                    pair[k] = (uint16_t)v;
                }
                raw12_wr_pair(rd, x, pair[0], pair[1]);
            }
        }
    }
    return 0u;
}
