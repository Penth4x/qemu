/*
 * Cross-target check of prime_kernels.c: one seeded workload over every kernel (B2Y, the 0x400A DCT in all
 * modes and LUT banks, RESCON matrix / resize / 3x3), hashed (FNV-1a) per kernel. Every build of the kernels
 * must print the same hashes: a native build and a WebAssembly build (Film Lab) agreeing is what makes Film
 * Lab compute what the emulator computes.
 *   native: cc -O2 -DNATIVE -I hw/frn/prime hw/frn/prime/prime_xcheck.c hw/frn/prime/prime_kernels.c && ./a.out
 *   wasm:   clang --target=wasm32 -O3 -ffreestanding -nostdlib -c (both files), link with wasm-ld --no-entry
 *           --export=run, then print run(7, part) for part = 4, 0, 1, 2, 3, 5 (B2Y+MCAS, DCT, matrix, resize, 3x3, YNR+EE).
 * Expected (both): 4:78b75f00 0:3326cbeb 1:2a681105 2:407c5ab2 3:d57cf365 5:a06443e0
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "prime_kernels.h"
static uint8_t bank[0x10000], src[8][16], dstb[8][16], pa[4][64 * 64], pb[4][64 * 64], tmp[64 * 64];
static uint64_t rs;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static uint32_t h;
static uint8_t b4010[0x10000], wr4010[0x10000], raw[3 * 70], py[64], pcb[64], pcr[64], rcb[64], rcr[64];
static uint16_t bay[68 * 6], linr[5][64], ling[5][64], linb[5][64], outr[64], outg[64], outb[64];
static void mix(const uint8_t *p, uint32_t n) { for (uint32_t i = 0; i < n; i++) h = (h ^ p[i]) * 16777619u; }
uint32_t run(uint32_t seed, uint32_t part)
{
    rs = 0x9e3779b97f4a7c15ull ^ seed; h = 2166136261u;
    static const uint16_t modes[] = { 0x0800, 0x0400, 0x8000, 0x0000, 0x0100, 0x0200 };
    for (int i = 0; i < 20000; i++) {
        if (i % 64 == 0) for (uint32_t o = 0x100; o < 0xa00; o++) bank[o] = rnd();
        for (int y = 0; y < 8; y++) for (int x = 0; x < 16; x++) src[y][x] = rnd();
        PrimeDctMode m; prime_dct400a_mode(modes[i % 6] | ((rnd() & 3) << 12), &m);
        const uint8_t *s[8]; uint8_t *d[8];
        for (int y = 0; y < 8; y++) { s[y] = src[y]; d[y] = dstb[y]; }
        prime_dct400a_block(&m, bank, s, d); if (part == 0) mix(&dstb[0][0], sizeof dstb);
    }
    for (int i = 0; i < 300; i++) {
        for (int k = 0; k < 4; k++) for (int j = 0; j < 64 * 64; j++) pa[k][j] = rnd();
        uint16_t regs[16]; int16_t mm[4][4]; uint8_t lut[1024];
        for (int k = 0; k < 16; k++) regs[k] = rnd();
        for (int k = 0; k < 1024; k++) lut[k] = rnd();
        prime_rc_matrix(regs, mm);
        const uint8_t *in[4] = { pa[0], pa[1], pa[2], pa[3] }; uint8_t *out[4] = { pb[0], pb[1], pb[2], pb[3] };
        prime_rc_mat_lut(in, out, 64, 64, 64, 64, mm, lut); if (part == 1) mix(pb[0], sizeof pb);
        uint32_t vr = 0x80 + rnd() % 0x200, hr = 0x80 + rnd() % 0x200, sv0 = rnd() % 0x80, sh0 = rnd() % 0x80;
        prime_rc_resize(pa[0], pb[1], 40, 20, 64, 64, vr, hr, sv0, sh0); if (part == 2) mix(pb[1], 64 * 20);
        int16_t k3[9]; for (int k = 0; k < 9; k++) k3[k] = (int16_t)(rnd() % 129) - 32;
        prime_rc_conv3x3(pa[2], pb[2], 60, 60, 64, 64, k3, tmp); if (part == 3) mix(pb[2], 64 * 60);
    }
    for (int i = 0; i < 3000; i++) {   /* B2Y: random registers (incl. MCAS, OB, clips, RGB gamma, 4:4:4) */
        if (i % 50 == 0) {
            for (int o = 0; o < 0x10000; o++) b4010[o] = rnd();
            for (int o = 0; o < 0x10000; o += 997) wr4010[o] = rnd() & 1;
            wr4010[0xc000] = rnd() & 1; wr4010[0xd000] = rnd() & 1;
            wr4010[0xe000] = rnd() & 1; wr4010[0xf000] = rnd() & 1;
            wr4010[0x0e00] = rnd() & 1;
        }
        uint16_t r8108 = (uint16_t)(rnd() & 0xffff);
        PrimeB2y p; prime_b2y_from_regs(&p, b4010, wr4010, r8108);
        for (int r = 0; r < 6; r++) {
            for (int k = 0; k < (int)sizeof raw; k++) raw[k] = rnd();
            prime_b2y_unpack_row(&p, raw, 140, 8, r, bay + r * 68, 68);
        }
        prime_b2y_develop_row(&p, bay, 68, 0, i & 1, (i >> 1) & 1, 64, py, pcb, pcr, rcb, rcr);
        if (part == 4) { uint32_t cw = p.chroma_mode == 1 ? 64u : 32u; mix(py, 64); mix(pcb, cw); mix(pcr, cw); }
    }
    for (int i = 0; i < 200; i++) {    /* B2Y linear 12-bit YNR + 5x5 EE + downscaler */
        if (i % 20 == 0) {
            for (int o = 0; o < 0x10000; o++) b4010[o] = rnd();
            wr4010[0x0702] = wr4010[0x0704] = 0;
            wr4010[0x3000] = rnd() & 1; wr4010[0x4000] = rnd() & 1; wr4010[0x5000] = rnd() & 1;
            wr4010[0x0e00] = 0;
        }
        b4010[0x0700] = (uint8_t)((rnd() & 0x70) | 0x30); b4010[0x0701] = (uint8_t)(1 + (rnd() & 0x7f));
        b4010[0x0800] = 0x80; b4010[0x0801] = 0x03;
        b4010[0x080e] = (uint8_t)(rnd() & 0x1f); b4010[0x080f] = (uint8_t)(1 + (rnd() & 0x1e));
        b4010[0x0d00] = 0x80; b4010[0x0d01] = (uint8_t)(((rnd() & 3) << 4) | (rnd() & 3));
        PrimeB2y p; prime_b2y_from_regs(&p, b4010, wr4010, 7);
        for (int r = 0; r < 5; r++)
            for (int x = 0; x < 64; x++) {
                linr[r][x] = (uint16_t)(rnd() & 4095);
                ling[r][x] = (uint16_t)(rnd() & 4095);
                linb[r][x] = (uint16_t)(rnd() & 4095);
            }
        const uint16_t *pr[5] = { linr[0], linr[1], linr[2], linr[3], linr[4] };
        const uint16_t *pg[5] = { ling[0], ling[1], ling[2], ling[3], ling[4] };
        const uint16_t *pb5[5] = { linb[0], linb[1], linb[2], linb[3], linb[4] };
        prime_b2y_ynr_row(&p, pr, pg, pb5, 64, outr, outg, outb);
        pr[2] = outr; pg[2] = outg; pb5[2] = outb;
        prime_b2y_ee5x5_row(&p, pr, pg, pb5, 64, linr[2], ling[2], linb[2]);
        prime_b2y_finish_row(&p, linr[2], ling[2], linb[2], 64, py, pcb, pcr, rcb, rcr);
        if (part == 5) { mix(py, 64); mix(pcb, 32); mix(pcr, 32); }
        for (int j = 0; j < 64 * 64; j++) pa[0][j] = rnd();
        prime_b2y_downscale_plane(&p, pa[0], 60, 60, 64, tmp);
        if (part == 5) mix(pa[0], 64 * 30);
    }
    for (int i = 0; i < 64; i++) {     /* IMGP Engine B (rotation/mirror) + Engine C (12-bit RAW ops) */
        for (int j = 0; j < 32 * 32; j++) { pa[0][j] = rnd(); pa[1][j] = rnd(); }
        uint16_t bmodes[9] = { 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x01, 0x02 };
        prime_imgp_b_xform(bmodes[i % 9], pa[0], pb[0], 16, 16, 16, 16);
        if (part == 5) mix(pb[0], 16 * 16);
        uint16_t cmodes[5] = { 0x00, 0x01, 0x02, 0x05, 0x06 };
        uint16_t da[4] = { 0x80, 0x40, 0xc0, 0x80 }, e2[4] = { 0x40, 0x80, 0xfc0, 0x80 };
        uint16_t scr[16 * 16];
        uint16_t cnt = prime_imgp_c_raw12(cmodes[i % 5], (uint16_t)(i & 3), pa[0], pa[1], pb[1],
                                          16, 16, 16, 16, 16, da, e2, 0x0fffu, scr);
        if (part == 5) { mix(pb[1], 16 * 24); h = (h ^ cnt) * 16777619u; }
    }
    return h;
}
#ifdef NATIVE
#include <stdio.h>
int main(void) { unsigned p[] = {4,0,1,2,3,5}; for (int i = 0; i < 6; i++) printf("%u:%08x ", p[i], run(7, p[i])); printf("\n"); return 0; }
#endif
