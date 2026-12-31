/*
 * The Pentax K10D body around the companion MCU (hw/frn/k10d_body.c); the chip itself is hw/frn/frn_mcu.h.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_FRN_K10D_COMPANION_H
#define HW_FRN_K10D_COMPANION_H

#include <stddef.h>
#include <stdint.h>
#include "hw/frn/frn_mcu.h"
const FrnMcuBody *k10d_body_ops(void);   /* the K10D body's hooks (hw/frn/k10d_body.c) */

int k10d_companion_enabled(void);
/* the companion program is the 256 KiB at prog_offset in the update image (K10D 0x800000) */
void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len, size_t prog_offset);
const uint8_t *k10d_companion_flash(void);   /* its 256 KiB internal flash, or NULL */
int k10d_companion_flash_dirty(void);          /* programmed/erased since power-on */
void k10d_companion_set_pin(int port, int bit, int level);  /* port input pin */
void k10d_companion_button_row(int row, uint8_t active_low);   /* switch-matrix row 0-2 */
void k10d_companion_dial(int dial, int detents);               /* e-dial 0 = front, 1 = rear; detents +/- */
uint8_t k10d_lcd_ram(int i);                         /* the top-LCD driver's display memory, bytes 0-15 */
void k10d_companion_post_key_record(const uint8_t *rec);  /* 9-byte switch record */
void k10d_companion_set_k100d_mode(bool on);              /* K100D ASIC reg 3 layout (bit 7 = FUNC, bit 5 = AFMD) */
bool k100d_flash_is_up(void);                             /* K100D built-in flash head popped up (FLPOP low) */
void k100d_flash_set_up(bool up);                         /* latch K100D built-in flash head open/closed */
uint16_t k100d_af_leds(void);                             /* K100D 11-point SAFOX VIII AF-LED lit bitmask */
uint8_t k100d_af_uart_xfer(void *opaque, uint8_t tx);     /* K100D SAFOX VIII UART2 status/cmd peer */
bool k100d_shutter_consume_exposed(void);                 /* K100D 1st-curtain opened since last CCD frame */

/* the main CPU's side of the link (target/frn/op_helper.c) */
uint8_t k10d_companion_link_lines(uint8_t stored);   /* main reads 0x50000106 */
void k10d_companion_link_main_write(uint8_t v);       /* main writes 0x50000106 */
void k10d_companion_link_txn_start(void);
void k10d_companion_link_tx(uint8_t byte, uint32_t pc, uint32_t rp, uint64_t main_ic);
void k10d_companion_link_clock(void);
uint8_t k10d_companion_link_rx(void);
int k10d_companion_link_busy(void);                   /* main SPI status BUSY */
int k10d_companion_main_power(void);                  /* port D bit 0: main CPU powered */
extern bool k10d_lk_irq31, k10d_lk_irq30;
static inline int k10d_companion_link_irq31(void)     /* read-and-clear */
{
    if (likely(!k10d_lk_irq31)) return 0;
    k10d_lk_irq31 = false;
    return 1;
}
static inline int k10d_companion_link_irq30(void)
{
    if (likely(!k10d_lk_irq30)) return 0;
    k10d_lk_irq30 = false;
    return 1;
}

/* hw/frn/k10d.c: 1 while the main flash chip is in read-array mode (its storage may be read directly) */
int k10d_flash_array_mode(void);

#endif
