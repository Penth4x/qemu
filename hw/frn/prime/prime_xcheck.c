/*
 * Cross-target check of prime_kernels.c: one seeded workload over every kernel (B2Y, the 0x400A DCT in all
 * modes and LUT banks, RESCON matrix / resize / 3x3), hashed (FNV-1a) per kernel. Every build of the kernels
 * must print the same hashes: a native build and a WebAssembly build (Film Lab) agreeing is what makes Film
 * Lab compute what the emulator computes.
 *   native: cc -O2 -DNATIVE -I hw/frn/prime hw/frn/prime/prime_xcheck.c hw/frn/prime/prime_kernels.c && ./a.out
 *   wasm:   clang --target=wasm32 -O3 -ffreestanding -nostdlib -c (both files), link with wasm-ld --no-entry
 *           --export=run, then print run(7, part) for part = 4, 0, 1, 2, 3, 5 (B2Y+MCAS, DCT, matrix, resize, 3x3, YNR+EE).
 * Expected (both): 4:67af08bd 0:3326cbeb 1:2a681105 2:407c5ab2 3:d57cf365 5:0a693fbb
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "prime_kernels.h"
static uint8_t bank[0x10000], src[8][16], dstb[8][16], pa[4][64 * 64], pb[4][64 * 64], tmp[64 * 64];
static uint64_t rs;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static uint32_t h;
static uint8_t b4010[0x10000], wr4010[0x10000], raw[3 * 70], py[64], pcb[32], pcr[32], rcb[64], rcr[64];
static uint16_t bay[68 * 6];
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
    for (int i = 0; i < 3000; i++) {   /* B2Y: random registers (incl. MCAS) and raw rows */
        if (i % 50 == 0) { for (int o = 0; o < 0x10000; o++) b4010[o] = rnd(); for (int o = 0; o < 0x10000; o += 997) wr4010[o] = rnd() & 1; wr4010[0xc000] = rnd() & 1; }
        uint16_t r8108 = (uint16_t)(rnd() & 0xffff);
        PrimeB2y p; prime_b2y_from_regs(&p, b4010, wr4010, r8108);
        for (int r = 0; r < 6; r++) {
            for (int k = 0; k < (int)sizeof raw; k++) raw[k] = rnd();
            prime_b2y_unpack_row(&p, raw, 140, 8, r, bay + r * 68, 68);
        }
        prime_b2y_develop_row(&p, bay, 68, 0, i & 1, (i >> 1) & 1, 64, py, pcb, pcr, rcb, rcr);
        if (part == 4) { mix(py, 64); mix(pcb, 32); mix(pcr, 32); }
    }
    for (int i = 0; i < 200; i++) {    /* B2Y post-Y: YNR (0x40100700) + 5x5 EE (0x40100800..080E) */
        if (i % 20 == 0) {
            for (int o = 0; o < 0x10000; o++) b4010[o] = rnd();
            wr4010[0x0702] = wr4010[0x0704] = 0;
            wr4010[0x3000] = rnd() & 1; wr4010[0x4000] = rnd() & 1; wr4010[0x5000] = rnd() & 1;
        }
        b4010[0x0700] = (uint8_t)((rnd() & 0x70) | 0x30); b4010[0x0701] = (uint8_t)(1 + (rnd() & 0x7f));
        b4010[0x0800] = 0x80; b4010[0x0801] = 0x03;
        b4010[0x080e] = (uint8_t)(rnd() & 0x1f); b4010[0x080f] = (uint8_t)(1 + (rnd() & 0x1e));
        PrimeB2y p; prime_b2y_from_regs(&p, b4010, wr4010, 7);
        for (int j = 0; j < 64 * 64; j++) pa[0][j] = rnd();
        prime_b2y_ynr(&p, pa[0], 60, 60, 64, tmp);
        prime_b2y_ee5x5(&p, pa[0], 60, 60, 64, tmp);
        if (part == 5) mix(pa[0], 64 * 60);
    }
    return h;
}
#ifdef NATIVE
#include <stdio.h>
int main(void) { unsigned p[] = {4,0,1,2,3,5}; for (int i = 0; i < 6; i++) printf("%u:%08x ", p[i], run(7, p[i])); printf("\n"); return 0; }
#endif
