/* K10D image-processor block (0x40060000) operation-engine model — see k10d_imgproc.c. */
#ifndef K10D_IMGPROC_H
#define K10D_IMGPROC_H
#include <stdio.h>
#include <stdint.h>

extern int k10d_img_on;
int k10d_img_enabled_init(void);
/* FRN_IMG_MODEL=0 disables. Called on every guest instruction: inline after the first call. */
static inline int k10d_img_enabled(void)
{
    return k10d_img_on >= 0 ? k10d_img_on : k10d_img_enabled_init();
}
int k10d_img_read16(uint32_t a, uint32_t *v);     /* 1 = handled */
int k10d_img_read32(uint32_t a, uint32_t *v);
int k10d_img_write16(uint32_t a, uint32_t v, FILE *log,
                     uint32_t (*ram16)(uint32_t), uint32_t (*ram32)(uint32_t));
int k10d_img_tick(void);                          /* per instruction; 1 = op completed now */
/* k10d_img_tick runs at every instruction boundary but only counts down while an operation is running; with
 * every countdown idle (-1) it does nothing, which this checks inline (all negative <=> the AND is negative). */
extern long k10d_img_countdown[3], k10d_rc_countdown[2];
static inline void k10d_img_tick_fast(void)
{
    if ((k10d_img_countdown[0] & k10d_img_countdown[1] & k10d_img_countdown[2] &
         k10d_rc_countdown[0] & k10d_rc_countdown[1]) < 0)
        return;
    k10d_img_tick();
}
int k10d_img_irq(void);                           /* 1 = request vector 35 */
/* k10d_img_irq needs a status bit in 0x2c: the FRN_JIT lean loop checks that inline before calling it. */
extern uint16_t k10d_img_stat;
static inline int k10d_img_irq_fast(void)
{
    return (k10d_img_stat & 0x2c) ? k10d_img_irq() : 0;
}
int k10d_rc_irq(int unit);
/* k10d_rc_irq is checked at every instruction boundary; it can only be true while a status bit is set. */
#define K10D_RC_N 2
extern uint16_t k10d_rc_st_hi[K10D_RC_N], k10d_rc_st_lo[K10D_RC_N];
static inline int k10d_rc_irq_fast(int unit)
{
    return (k10d_rc_st_hi[unit] | k10d_rc_st_lo[unit]) ? k10d_rc_irq(unit) : 0;
}
int k10d_img_write8(uint32_t a, uint32_t v);                       /* byte store hook (converter LUTs) */
void k10d_img_set_load(uint8_t (*ld8)(uint32_t a));
void k10d_img_set_store(void (*st8)(uint32_t a, uint8_t v));   /* memory store used by engine fills */                        /* 1 = request vector 39 (unit 0) / 40 (unit 1) */

#endif
