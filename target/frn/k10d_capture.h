/*
 * K10D Milbeaut M-4 Capture, B2Y Develop, RAW (PEF/DNG) and JPEG Codec Model.
 *
 * Opt-in: active when FRN_CAP_MODEL=1, leaving
 * the default single-CPU path byte-for-byte identical to frn-publish.
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#ifndef K10D_CAPTURE_H
#define K10D_CAPTURE_H

#include <stdint.h>
#include <stdio.h>

extern int k10d_cap_on;
int  k10d_cap_enabled_init(void);
/* Called on every guest instruction: the answer is fixed after the first call, so the common
 * path is an inline load. */
static inline int k10d_cap_enabled(void)
{
    return k10d_cap_on >= 0 ? k10d_cap_on : k10d_cap_enabled_init();
}
void k10d_cap_set_mem(uint8_t (*ld8)(uint32_t), void (*st8)(uint32_t, uint8_t));
/* FRN_SDRAM_PROFILE: bill one hardware engine operation (op_helper.c). ns = engine time measured
 * on K10D Body #1 for this operation's size. No-op unless the profiler is on. */
enum { K10D_DMA_B2Y, K10D_DMA_400A, K10D_DMA_RC0, K10D_DMA_RC1, K10D_DMA_JPEG, K10D_DMA_N };
void k10d_dma_account(int engine, double ns);
/* [STRICT SDRAM-COHERENCY]: a hardware DMA operation reads (wr = 0) or writes (wr = 1) the SDRAM
 * range [addr, addr + len); checked against the CPU's non-snooped write / read line buffers. */
void k10d_dma_touch(uint32_t addr, uint32_t len, int wr, const char *who);
void k10d_cap_tick_lean(void);      /* FRN_JIT lean loop: skips no-op ticks between countdown expiries */
uint32_t k10d_cap_irq_mask(void);  /* FRN_JIT: k10d_cap_irq34..47 as bits 0..7 */

/* MMIO intercepts for 0x40000000..0x400fffff (outside 0x4002/0x4006/0x400f) */
int  k10d_cap_read8(uint32_t a, uint32_t *v);
int  k10d_cap_read16(uint32_t a, uint32_t *v);
int  k10d_cap_read32(uint32_t a, uint32_t *v);
int  k10d_cap_write8(uint32_t a, uint32_t v, uint32_t pc, FILE *log);
int  k10d_cap_write16(uint32_t a, uint32_t v, uint32_t pc, FILE *log);
int  k10d_cap_write32(uint32_t a, uint32_t v, uint32_t pc, FILE *log);

/* Deterministic per-instruction tick and level-triggered IRQ queries */
void k10d_cap_tick(void);
int  k10d_cap_irq34(void);   /* 0x4010/0x40128 B2Y develop (src 0x12, ICR18 @ 0x452) */
int  k10d_cap_irq36(void);   /* 0x40000000 CCD readout / OB (src 0x14, ICR20 @ 0x454) */
int  k10d_cap_irq37(void);   /* 0x400a0000 filter / scale (src 0x15, ICR21 @ 0x455) */
int  k10d_cap_irq38(void);   /* 0x40030000 JPEG codec (src 0x16, ICR22 @ 0x456) */
int  k10d_cap_irq41(void);   /* 0x40090000 RAW PEF codec (src 0x19, ICR25 @ 0x459) */
int  k10d_cap_irq42(void);   /* 0x400d0000 CCD deinterlace (src 0x1a, ICR26 @ 0x45a) */
int  k10d_cap_irq44(void);   /* 0x400e0000 RAW PEF/DNG codec (src 0x1c, ICR28 @ 0x45c) */
int  k10d_cap_irq47(void);   /* 0x4004/05/07 post-proc (src 0x1f, ICR31 @ 0x45f) */

#endif
