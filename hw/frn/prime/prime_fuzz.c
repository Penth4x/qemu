/*
 * Fuzz the IMGP Engine B / C kernels with buffers sized exactly as hw/frn/k10d_imgproc.c sizes them.
 *   AddressSanitizer: any access outside those buffers.
 *     clang -g -O1 -fsanitize=address,undefined -I hw/frn/prime hw/frn/prime/prime_fuzz.c hw/frn/prime/prime_kernels.c
 *   MemorySanitizer: output bytes the kernel leaves unwritten (the wrapper stores every row it sizes).
 *     clang -g -O1 -fsanitize=memory -I hw/frn/prime hw/frn/prime/prime_fuzz.c hw/frn/prime/prime_kernels.c
 * Arguments: "b" fuzzes Engine B only; a second argument skips Engine B transform 7 (unimplemented: writes
 * nothing, so MemorySanitizer must flag it, which shows the check works). CMODE=<hex> fixes the Engine C mode;
 * unimplemented C modes (0x04, 0x07, 0x80) are flagged the same way. Clean run: "fuzz done".
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "prime_kernels.h"
#ifdef __has_feature
#if __has_feature(memory_sanitizer)
#include <sanitizer/msan_interface.h>
#define CHECK(p, n) __msan_check_mem_is_initialized(p, n)
#endif
#endif
#ifndef CHECK
#define CHECK(p, n) ((void)0)
#endif
static uint64_t rs = 12345;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }
static size_t span(uint32_t rows, uint32_t w, uint32_t s) { return rows ? (size_t)(rows - 1) * s + w : 0; }
static void use(const uint8_t *b, size_t n) { CHECK(b, n); }
int main(int argc, char **argv)
{
    int only_b = argc > 1 && argv[1][0] == 'b', skip_op7 = argc > 2;
    for (int it = 0; it < 4000; it++) {
        if (only_b || (!getenv("CMODE") && (it & 1))) {
            uint16_t mode = rnd() & 0x1f; unsigned op = (mode >> 2) & 7, sub = mode & 3;
            if (skip_op7 && op == 7) continue;
            uint32_t w = 16 * (1 + rnd() % 8), h = 16 * (1 + rnd() % 8);
            uint32_t s0 = w + 16 * (rnd() % 3), ow = op < 4 ? h : w, oh = op < 4 ? (sub == 1 ? w >> 1 : w) : h;
            uint32_t s1 = ow + 16 * (rnd() % 3);
            uint8_t *ib = malloc(span(h, w, s0)), *ob = malloc(span(oh, ow, s1));
            for (size_t i = 0; i < span(h, w, s0); i++) ib[i] = rnd();
            prime_imgp_b_xform(mode, ib, ob, w, h, s0, s1);
            for (uint32_t y = 0; y < oh; y++) use(ob + (size_t)y * s1, ow);   /* what rc_store copies out */
            free(ib); free(ob);
        } else {
            static const uint16_t modes[] = { 0x00, 0x01, 0x02, 0x03, 0x83, 0x05, 0x06, 0x04, 0x07, 0x80 };
            uint16_t mode = getenv("CMODE") ? (uint16_t)strtoul(getenv("CMODE"), 0, 16) : modes[rnd() % 10];
            uint32_t w = 8 * (1 + rnd() % 16), h = 2 * (1 + rnd() % 16);
            uint32_t s0 = w + 16 * (rnd() % 2), s1 = w + 16 * (rnd() % 2), sd = w + 16 * (rnd() % 2);
            uint32_t bw = w * 3 / 2, sb0 = s0 * 3 / 2, sb1 = s1 * 3 / 2, sbd = sd * 3 / 2;
            uint8_t *i0 = malloc(span(h, bw, sb0)), *i1 = malloc(span(h, bw, sb1)), *ob = malloc(span(h, bw, sbd));
            for (size_t i = 0; i < span(h, bw, sb0); i++) i0[i] = rnd();
            for (size_t i = 0; i < span(h, bw, sb1); i++) i1[i] = rnd();
            uint16_t *scr = (mode == 2 || mode == 5 || mode == 6) ? malloc((size_t)w * h * 2) : NULL;
            uint16_t da[4], e2[4]; for (int k = 0; k < 4; k++) { da[k] = rnd(); e2[k] = rnd(); }
            prime_imgp_c_raw12(mode, rnd() & 3, i0, i1, ob, w, h, s0, s1, sd, da, e2, rnd() & 0xfff, scr);
            if (mode != 0x03 && mode != 0x83) for (uint32_t y = 0; y < h; y++) use(ob + (size_t)y * sbd, bw);
            free(i0); free(i1); free(ob); free(scr);
        }
    }
    puts("fuzz done");
    return 0;
}
