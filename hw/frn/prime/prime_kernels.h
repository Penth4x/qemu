/*
 * Milbeaut M-4 (Pentax K10D "PRIME") image engines: the pixel arithmetic, shared by the qemu-frn device
 * models (hw/frn/k10d_capture.c, hw/frn/k10d_imgproc.c) and by anything else that must compute exactly what
 * the camera computes (Film Lab compiles this file to WebAssembly).
 *
 * Rules for this file: C99, <stdint.h> only. No libc, no libm, no allocation, no QEMU types, no I/O.
 * The caller owns memory (buffers and scratch are passed in) and policy (register-access logging, strict
 * warnings, DMA timing). Register banks are the big-endian 64 KiB images the models keep (offset = address
 * & 0xffff). Results must be identical on every target: floating point appears only in the DCT, which is
 * compiled with -ffp-contract=off and rounds with an explicit round-half-even.
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#ifndef PRIME_KERNELS_H
#define PRIME_KERNELS_H

#include <stdint.h>

/* ---- B2Y: Bayer 12-bit -> YCbCr 4:2:2 develop (0x40100000 / 0x40128000) ---- */

typedef struct PrimeB2y {
    int ob[4];                  /* 0x40100100/0104/0106/0102: 11-bit signed OB offset (R, Gr, Gb, B) */
    int gain[4];                /* WB per Bayer site ((row & 1) << 1 | (col & 1)): R, Gr, Gb, B; 0x100 = 1.0 */
    int pre_clip[4];            /* 0x40100214..021A (& 0x0fff): pre-demosaic 12-bit clip (R, Gr, Gb, B) */
    int rgb_clip[3];            /* 0x40100A02..0A06 (& 0x0fff): pre-gamma 12-bit clip (R, G, B) */
    int cc[9];                  /* colour correction 3x3, / 256 (identity when disabled) */
    int yc[9];                  /* RGB -> YCbCr 3x3, / 256 */
    int ccm_on;                 /* 0x40100400 bit 8 */
    int ycbcr_en;               /* 0x40100B00 bit 15: matrix on; clear = (G, B, R) bypass */
    int gamma_en;               /* 0x40100A00 bit 11 */
    int cbcr_xor;               /* 0x40100C00 bit 11: Cb/Cr ^ 0x80 */
    int ev_shl2;                /* 0x40128108 bits 2:0 < 4: raw << 2 */
    int b000_en;                /* 0x40100A00 bit 15: luma-indexed gain table 0x4010B000 */
    int chroma_mode;            /* 0x40100E00: 0 = 4:2:2, 1 = 4:4:4 (bit15=0), 2 = 4:2:0 (bit15=1, b5:4=0) */
    const uint8_t *gamma_r;     /* 4096 entries: 0x4010D000 (or 0x4010C000 broadcast), else sRGB fallback */
    const uint8_t *gamma_g;     /* 4096 entries: 0x4010E000 (or 0x4010C000 broadcast), else sRGB fallback */
    const uint8_t *gamma_b;     /* 4096 entries: 0x4010F000 (or 0x4010C000 broadcast), else sRGB fallback */
    const uint8_t *b000_lut;    /* 4096 entries at 0x4010B000 */
    /* 12-sector MCAS (0x40100500..0510 hue matrix, 0x0520..054C boundaries/IDs, 0x0560..06DF matrices) */
    int mcas_en;                /* non-zero when any sector has non-zero off-diagonals (& 0x3ffc) */
    int mcas_yc[6];             /* Cb/Cr rows of 0x40100506..0510 (9-bit signed), fallback BT.601 */
    uint16_t mcas_thr[4][4];    /* 0x40100520..053E (& 0x0fff): 4 quadrant hue ratio thresholds */
    uint8_t mcas_id[4][5];      /* 0x40100540..054C (bits 31:12): 4x5 sector IDs (0..11) */
    int16_t mcas[12][9];        /* 12x9 signed 14-bit Q10 (& 0x3ffc); diag auto-normalized to 1024-off1-off2 */
    /* B2Y YNR (0x40100700 / 0702 / 0704): 5x5 12-bit linear-RGB bilateral luma coring (pre-gamma) */
    int ynr_en;                 /* active when thr > 0 and 0702/0704 match silicon defaults (0x100/0x40) */
    int ynr_nondef_cfg;         /* set when thr > 0 but 0702/0704 differ from 0x100/0x40 (silicon bypass) */
    int ynr_thr;                /* 0x40100700 bits 7:0 (10-bit luma units: |dY_12| <= thr << 2) */
    int ynr_hi_en;              /* 0x40100700 bit 14: suppress positive bright peaks */
    /* B2Y 5x5 Edge Enhancement (0x40100800..080E + 0x40103000/4000/5000 LUTs, 12-bit linear pre-gamma) */
    int ee_en;                  /* 0x40100800 bit 15, non-zero FIR weights, and ee_gain > 0 */
    int ee_k[6];                /* [center, card1, card2, diag1, knight, diag2] from 0x40100802..080C (Q6) */
    int ee_gain;                /* 0x4010080E bits 4:0 (Q4: 16 = 1.0x; 17..31 wraps to 1..15) */
    int ee_core;                /* 0x4010080E bits 12:8 (Q4: 16 = 1.0x; 17..31 wraps to 1..15) */
    const uint8_t *ee_lut3000;  /* 2048 x u16 BE @ 0x40103000 (coring by 10-bit Y_lin, 8-bit), or NULL */
    const uint8_t *ee_lut4000;  /* 2048 x u16 BE @ 0x40104000 (gain by 10-bit Y_lin, 8-bit), or NULL */
    const uint8_t *ee_lut5000;  /* 2048 x u16 BE @ 0x40105000 (12-bit ADU delta, 10-bit u16), or NULL */
    /* B2Y Hardware Downscaler (0x40100D00..0D20): M-of-N rational pixel-emit engine */
    int ds_en;                  /* 0x40100D00 bit 15 */
    int ds_hdiv;                /* (0x40100D00 & 7) + 1 (period N_h = 1..8) */
    int ds_vdiv;                /* ((0x40100D00 >> 4) & 7) + 1 (period N_v = 1..8) */
    int ds_hm;                  /* count of non-zero entries in ds_htap[0..ds_hdiv-1] (M_h = 0..N_h) */
    int ds_vm;                  /* count of non-zero entries in ds_vtap[0..ds_vdiv-1] (M_v = 0..N_v) */
    int16_t ds_vtap[8];         /* 0x40100D02..0D10 (& 0x01fe): non-zero slot emits 1 line per N_v */
    int16_t ds_htap[8];         /* 0x40100D12..0D20 (& 0x01fe): non-zero slot emits 1 pixel per N_h */
} PrimeB2y;

/* Decode the develop settings from the 0x4010xxxx bank (bank_4010 = values, wr_4010 = written flags) and
 * 0x40128108. The CCD front-end gain (0x400040d4) is the capture path's and is applied by the caller. */
void prime_b2y_from_regs(PrimeB2y *p, const uint8_t *bank_4010, const uint8_t *wr_4010, uint16_t reg_8108);

/* One row of the WB-applied Bayer window: source row srow (12-bit big-endian packed, in_w pixels) at raw
 * row sy, window columns x_start - 2 .. x_start - 2 + bw - 1 (clamped to the row). */
void prime_b2y_unpack_row(const PrimeB2y *p, const uint8_t *srow, uint32_t in_w, uint32_t x_start,
                          uint32_t sy, uint16_t *drow, uint32_t bw);

/* Stage 1 (pre-YNR/EE): demosaic + CCM + 12-sector MCAS -> 12-bit linear (r12, g12, b12)[0..dev_w-1]. */
void prime_b2y_linear_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                          uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                          uint16_t *r12, uint16_t *g12, uint16_t *b12);

/* Stage 2a (linear 12-bit pre-gamma): 5x5 YNR (0x40100700) on 5-row window (row 2 = centre) -> out row. */
void prime_b2y_ynr_row(const PrimeB2y *p,
                       const uint16_t *const r_in[5], const uint16_t *const g_in[5],
                       const uint16_t *const b_in[5], uint32_t w,
                       uint16_t *r_out, uint16_t *g_out, uint16_t *b_out);

/* Stage 2b (linear 12-bit pre-gamma): 5x5 EE (0x40100800..080E) on 5-row window (row 2 = centre) -> out. */
void prime_b2y_ee5x5_row(const PrimeB2y *p,
                         const uint16_t *const r_in[5], const uint16_t *const g_in[5],
                         const uint16_t *const b_in[5], uint32_t w,
                         uint16_t *r_out, uint16_t *g_out, uint16_t *b_out);

/* Stage 3 (post-linear): B000 gain + RGB clip + per-channel D000/E000/F000 gamma + YCbCr + chroma out.
 * Writes py[0..dev_w-1] and pcb/pcr[0..c_out_w-1] (dev_w when chroma_mode == 1, else dev_w/2). */
void prime_b2y_finish_row(const PrimeB2y *p, const uint16_t *r12, const uint16_t *g12, const uint16_t *b12,
                          uint32_t dev_w, uint8_t *py, uint8_t *pcb, uint8_t *pcr,
                          uint8_t *rcb, uint8_t *rcr);

/* Fast-path single-row develop (when !p->ynr_en && !p->ee_en): Stage 1 + Stage 3 with no row buffers.
 * Writes py[0..dev_w-1] and pcb/pcr (dev_w bytes if 4:4:4, else dev_w/2 bytes); rcb/rcr: dev_w scratch. */
void prime_b2y_develop_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                           uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                           uint8_t *py, uint8_t *pcb, uint8_t *pcr, uint8_t *rcb, uint8_t *rcr);

/* Output dimension produced by the M-of-N downscaler for input size n, period N (1..8), and emit slots. */
uint32_t prime_b2y_ds_out_dim(uint32_t n, int period, const int16_t slots[8]);

/* Post-develop hardware downscaler (0x40100D00..0D20) on one 8-bit plane in place.
 * Emits M-of-N pixels/lines (every non-zero slot in ds_htap[0..ds_hdiv-1] / ds_vtap[0..ds_vdiv-1]
 * emits 1 output sample per period) into top-left dw x dh at the same stride.
 * tmp must hold w * h bytes. No-op when !p->ds_en or (ds_hdiv == 1 && ds_vdiv == 1). */
void prime_b2y_downscale_plane(const PrimeB2y *p, uint8_t *plane, uint32_t w, uint32_t h,
                               uint32_t stride, uint8_t *tmp);

/* The sRGB 12 -> 8 bit table the model uses when no gamma table was uploaded. */
const uint8_t *prime_srgb_lut(void);

/* ---- 0x400A: 8x8 DCT / IDCT / DCT-domain filter ---- */

typedef struct PrimeDctMode {
    int fwd, inv, filt;         /* exactly one is set */
    int use_c, use_a;           /* filter: LUT_C (additive), LUT_A (Q8 gain) */
    uint32_t lut_bank;          /* byte offset of the selected LUT bank (mode bits 13:12 * 0x200) */
} PrimeDctMode;

/* Decode 0x400a0020. Returns 0 when the mode is not an operation the model performs. */
int prime_dct400a_mode(uint16_t mode, PrimeDctMode *m);

/* One 8x8 block. src / dst are the block's 8 rows: forward reads 8 pixels and writes 8 coefficients as
 * 16-bit big-endian (12-bit signed); inverse the reverse; filter reads and writes 8 pixels. bank_400a
 * holds the LUTs (LUT_A at lut_bank + 0x100, LUT_C at lut_bank + 0x200, 64 x 10-bit, big-endian). */
void prime_dct400a_block(const PrimeDctMode *m, const uint8_t *bank_400a,
                         const uint8_t *const src[8], uint8_t *const dst[8]);

/* ---- RESCON converters (0x4010xxxx per unit): planes are 8-bit, k = 0..3 ---- */

/* Matrix then per-output LUT: out_k[x] = LUT_k[clamp(wrap10((sum_j M[k][j] in_j[x] + 128) >> 8))].
 * in[j] may be NULL (reads 0), out[k] NULL (skipped). si / so: input / output stride. */
void prime_rc_mat_lut(const uint8_t *const in[4], uint8_t *const out[4], uint32_t w, uint32_t rows,
                      uint32_t si, uint32_t so, const int16_t m[4][4], const uint8_t lut[4 * 256]);

/* Decode the 4x4 matrix registers (+0x38, 16 x 16-bit, signed 10-bit Q8). */
void prime_rc_matrix(const uint16_t regs[16], int16_t m[4][4]);

/* Resize one plane (control 2): vr / hr ratios and sv0 / sh0 start, 8.8 fixed. Bilinear when both ratios
 * are <= 1.0 (source rows clamp at ((rows * vr) >> 8) + 2), else area average. in must hold
 * prime_rc_resize_in_rows() rows of si bytes. */
void prime_rc_resize(const uint8_t *in, uint8_t *out, uint32_t w, uint32_t rows, uint32_t si, uint32_t so,
                     uint32_t vr, uint32_t hr, uint32_t sv0, uint32_t sh0);
uint32_t prime_rc_resize_in_rows(uint32_t rows, uint32_t vr, uint32_t sv0);

/* 3x3 convolution of one plane (control 4), / 256 with rounding, edges clamped. tmp: w * rows bytes, so
 * in and out may be the same plane. */
void prime_rc_conv3x3(const uint8_t *in, uint8_t *out, uint32_t w, uint32_t rows, uint32_t si, uint32_t so,
                      const int16_t k3[9], uint8_t *tmp);

/* Interleave (control bit 0x10): out[4x + k] = in_k[x] (in[k] NULL reads 0). */
void prime_rc_interleave(const uint8_t *const in[4], uint8_t *out, uint32_t w, uint32_t rows,
                         uint32_t si, uint32_t so);

/* ---- IMGP Engine B (0x40060100): 2D hardware rotation / mirror / chroma resample ---- */
/* Transforms an 8-bit w x h plane (stride si) into dst (stride so).
 * mode = 0x40060100 & 0x1f: bits 4:2 select the dihedral transform (0=90CW, 1=90CCW,
 * 2=anti-transpose, 3=transpose, 4=180, 5=H-flip, 6=V-flip); bits 1:0 = chroma mode
 * (0=1:1, 1=2:1 vertical average on rotate, 2=2x vertical row doubling on rotate). */
void prime_imgp_b_xform(uint16_t mode, const uint8_t *src, uint8_t *dst,
                        uint32_t w, uint32_t h, uint32_t si, uint32_t so);

/* ---- IMGP Engine C (0x400600C0): 12-bit BE packed Bayer RAW arithmetic / filter ---- */
/* Operates on 12-bit big-endian packed Bayer frames (w x h pixels, strides in pixels; byte stride = px*3/2).
 * mode = 0x400600C0 & 0xff: 0x00/0x01 per-Bayer-channel Q7 weighted blend (src0*da + src1*e2)>>7,
 * 0x02 3x3 same-color blur, 0x03/0x83 hot-pixel counter (returns count, dst untouched),
 * 0x05 same-color hot-pixel suppression, 0x06 5x5 same-color blur.
 * scratch: if non-NULL, must hold w * h uint16_t (used for spatial modes 0x02/0x05/0x06). */
uint16_t prime_imgp_c_raw12(uint16_t mode, uint16_t phase_d8,
                            const uint8_t *src0, const uint8_t *src1, uint8_t *dst,
                            uint32_t w, uint32_t h, uint32_t s0_px, uint32_t s1_px, uint32_t dst_px,
                            const uint16_t da[4], const uint16_t e2[4], uint16_t clip_max,
                            uint16_t *scratch);

#endif
