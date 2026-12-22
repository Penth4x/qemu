/*
 * Pentax K10D companion MCU as a second QEMU FR CPU (hw/frn/k10d_companion.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_FRN_K10D_COMPANION_H
#define HW_FRN_K10D_COMPANION_H

#include <stddef.h>
#include <stdint.h>

/* set when FRN_COMPANION=1: the companion CPU's state, stepped by the main CPU's interpreter */
extern CPUFRNState *k10d_companion_env;
extern uint32_t k10d_companion_xrom_base;
int k10d_companion_ours_in_ram(uint32_t pc);  /* FRN_COMPANION_RAMCODE: a verified RAM copy of XROM code */   /* nonzero: FRN_COMPANION_XROM is loaded at this address */

/* a serial channel's other end: xfer gets each transmitted byte and returns the byte clocked back in
 * (clock-synchronous mode; ignored in asynchronous mode) */
typedef struct {
    uint8_t (*xfer)(void *opaque, uint8_t tx);
    void *opaque;
} K10dCompanionUartPeer;
void k10d_companion_uart_peer(int ch, K10dCompanionUartPeer peer);
void k10d_companion_uart_rx(int ch, uint8_t byte);

/* Host pointers to the companion's plain memory, for the interpreter's fast-path loads (target/frn/op_helper.c):
 * internal RAM, internal flash (only valid while the chip is in read-array mode, k10d_comp_flash_mr), and the
 * optional FRN_COMPANION_XROM.  NULL / 0 when absent.  I/O and the flash control block are never covered. */
#define K10D_COMP_RAM_BASE   0x0003C000u
#define K10D_COMP_RAM_SIZE   0x00004000u
#define K10D_COMP_FLASH_BASE 0x000C0000u
#define K10D_COMP_FLASH_SIZE 0x00040000u
#define K10D_COMP_XROM_BASE  0x00100000u
extern uint8_t *k10d_comp_ram_host, *k10d_comp_flash_host;
extern MemoryRegion *k10d_comp_flash_mr;
extern const uint8_t *k10d_comp_xrom_host;
extern uint32_t k10d_comp_xrom_size;
int k10d_companion_enabled(void);
void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len);
const uint8_t *k10d_companion_flash(void);   /* its 256 KiB internal flash, or NULL */
int k10d_companion_flash_dirty(void);          /* programmed/erased since power-on */
void k10d_companion_tick(void);
void k10d_companion_tick_lean(void);                  /* FRN_JIT=1: same effects, fewer host insns */                       /* one companion instruction elapsed */
void k10d_companion_extint(int bank, int ch, int level);  /* external interrupt pin */
void k10d_companion_set_pin(int port, int bit, int level);  /* port input pin */
void k10d_companion_button_row(int row, uint8_t active_low);
void k10d_companion_dial(int dial, int detents);
uint8_t k10d_lcd_ram(int i);                         /* the top-LCD driver's display memory, bytes 0-15 */    /* e-dial 0 = front, 1 = rear; detents +/- */  /* switch-matrix row 0-2 */
void k10d_companion_post_key_record(const uint8_t *rec);  /* 9-byte switch record */

/* the main CPU's side of the link (target/frn/op_helper.c) */
uint8_t k10d_companion_link_lines(uint8_t stored);   /* main reads 0x50000106 */
void k10d_companion_link_main_write(uint8_t v);       /* main writes 0x50000106 */
void k10d_companion_link_txn_start(void);
void k10d_companion_link_tx(uint8_t byte, uint32_t pc, uint32_t rp, uint64_t main_ic);
void k10d_companion_link_clock(void);
uint8_t k10d_companion_link_rx(void);
int k10d_companion_link_busy(void);                   /* main SPI status BUSY */
int k10d_companion_main_power(void);                  /* port D bit 0: main CPU powered */
int k10d_companion_link_irq31(void);                  /* read-and-clear */
int k10d_companion_link_irq30(void);

/* hw/frn/k10d.c: 1 while the main flash chip is in read-array mode (its storage may be read directly) */
int k10d_flash_array_mode(void);

#endif
