#ifndef HW_FRN_K10D_BOARD_H
#define HW_FRN_K10D_BOARD_H
#include "target/frn/board.h"
extern const FrnBoard k10d_board;   /* hw/frn/k10d_board.c */
/* hw/frn/k10d_sddma.c: the SD block mover (FR60 DMA channel 3) */
void k10d_sddma_start(CPUFRNState *e);         /* 16-bit store to 0xd64 with bit 15 set */
void k10d_sddma_flush_read(CPUFRNState *e);    /* run a held SD->RAM DMA after its CMD17/18 */
void k10d_sddma_flush_write(CPUFRNState *e);   /* run a held RAM->SD DMA after its CMD24/25 */
unsigned k10d_sd_led_ons(void);      /* hw/frn/k10d.c: times the SD access LED (0x5000010E bit 0) turned on */
#endif
