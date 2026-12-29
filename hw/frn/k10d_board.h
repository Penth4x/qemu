#ifndef HW_FRN_K10D_BOARD_H
#define HW_FRN_K10D_BOARD_H
#include "target/frn/board.h"
extern const FrnBoard k10d_board;   /* hw/frn/k10d_board.c */
unsigned k10d_sd_led_ons(void);      /* hw/frn/k10d.c: times the SD access LED (0x5000010E bit 0) turned on */
#endif
