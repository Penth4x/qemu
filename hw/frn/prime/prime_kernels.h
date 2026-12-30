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
    int gain[4];                /* WB per Bayer site ((row & 1) << 1 | (col & 1)): R, Gr, Gb, B; 0x100 = 1.0 */
    int cc[9];                  /* colour correction 3x3, / 256 (identity when disabled) */
    int yc[9];                  /* RGB -> YCbCr 3x3, / 256 */
    int ccm_on;                 /* 0x40100400 bit 8 */
    int ycbcr_en;               /* 0x40100B00 bit 15: matrix on; clear = (G, B, R) bypass */
    int gamma_en;               /* 0x40100A00 bit 11 */
    int cbcr_xor;               /* 0x40100C00 bit 11: Cb/Cr ^ 0x80 */
    int ev_shl2;                /* 0x40128108 bits 2:0 < 4: raw << 2 */
    int b000_en;                /* 0x40100A00 bit 15: luma-indexed gain table 0x4010B000 */
    const uint8_t *gamma_lut;   /* 4096 entries: uploaded 0x4010C000, else the sRGB fallback */
    const uint8_t *b000_lut;    /* 4096 entries at 0x4010B000 */
} PrimeB2y;

/* Decode the develop settings from the 0x4010xxxx bank (bank_4010 = values, wr_4010 = written flags) and
 * 0x40128108. The CCD front-end gain (0x400040d4) is the capture path's and is applied by the caller. */
void prime_b2y_from_regs(PrimeB2y *p, const uint8_t *bank_4010, const uint8_t *wr_4010, uint16_t reg_8108);

/* One row of the WB-applied Bayer window: source row srow (12-bit big-endian packed, in_w pixels) at raw
 * row sy, window columns x_start - 2 .. x_start - 2 + bw - 1 (clamped to the row). */
void prime_b2y_unpack_row(const PrimeB2y *p, const uint8_t *srow, uint32_t in_w, uint32_t x_start,
                          uint32_t sy, uint16_t *drow, uint32_t bw);

/* Develop output row y (0-based) of dev_w pixels: bayer is the unpacked window (rows of bw = out_w + 4,
 * row y + 2 is the centre), x0_par / y0_par the Bayer phase of output (0, 0). Writes py[0..dev_w-1] and the
 * 4:2:2 chroma pcb/pcr[0..dev_w/2-1]; rcb/rcr are dev_w-byte scratch. */
void prime_b2y_develop_row(const PrimeB2y *p, const uint16_t *bayer, uint32_t bw, uint32_t y,
                           uint32_t x0_par, uint32_t y0_par, uint32_t dev_w,
                           uint8_t *py, uint8_t *pcb, uint8_t *pcr, uint8_t *rcb, uint8_t *rcr);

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

#endif
