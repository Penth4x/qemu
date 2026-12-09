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

/* a serial channel's other end: xfer gets each transmitted byte and returns the byte clocked back in
 * (clock-synchronous mode; ignored in asynchronous mode) */
typedef struct {
    uint8_t (*xfer)(void *opaque, uint8_t tx);
    void *opaque;
} K10dCompanionUartPeer;
void k10d_companion_uart_peer(int ch, K10dCompanionUartPeer peer);
void k10d_companion_uart_rx(int ch, uint8_t byte);

int k10d_companion_enabled(void);
void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len);
const uint8_t *k10d_companion_flash(void);   /* its 256 KiB internal flash, or NULL */
void k10d_companion_tick(void);                       /* one companion instruction elapsed */
void k10d_companion_extint(int bank, int ch, int level);  /* external interrupt pin */
void k10d_companion_set_pin(int port, int bit, int level);  /* port input pin */

#endif
