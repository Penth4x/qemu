/*
 * K10D 0xC0000 companion CPU (body-control FR core) emulator.
 *
 * Runs the 256 KiB second FR image (FWDC162B.BIN + 0x800000, mapped at
 * 0x000C0000..0x000FFFFF, 16 KiB RAM at 0x0003C000..0x0003FFFF, reset 0xD55BA,
 * vectors 0xFFC00) either standalone (FRN_SUBCPU_ONLY=1) or coupled in
 * deterministic lockstep with the main K10D FR CPU (FRN_SUBCPU=1).
 *
 * Supports mixed boots via FRN_SUBCPU_ROM=<file> (auto-enables dual-FR and
 * auto-detects full >=8.4 MiB firmware images at +0x800000 vs raw 256 KiB
 * 0xC0000 ROM images at +0x0; FRN_SUBCPU_OFFSET overrides offset).
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#ifndef K10D_SUBCPU_H
#define K10D_SUBCPU_H

#include <stdint.h>
#include <stdio.h>

int      k10d_subcpu_enabled(void);            /* FRN_SUBCPU=1 or FRN_SUBCPU_ONLY=1 */
void     k10d_subcpu_init(const char *fw_path);
void     k10d_subcpu_run_standalone(void);     /* if FRN_SUBCPU_ONLY=1, boot & exit */
void     k10d_subcpu_tick(void);               /* deterministic step from main CPU */

/* Main-CPU <-> 0xC0000 CPUCOM hardware wire bridge (used when FRN_SUBCPU=1) */
void     k10d_subcpu_main_gpio106_write(uint8_t val);
uint8_t  k10d_subcpu_main_gpio106_read(uint8_t stored);
void     k10d_subcpu_spi_txn_start(FILE *log);
void     k10d_subcpu_spi_tx(uint8_t byte, FILE *log);
void     k10d_subcpu_spi_clock(FILE *log);     /* SPI_STATUS bit 0x100 clocks 1 full-duplex byte */
uint8_t  k10d_subcpu_spi_rx(FILE *log);
int      k10d_subcpu_main_irq31(void);         /* attention / ready edge to main vec 31 */
int      k10d_subcpu_main_irq30(void);         /* release pulse to main vec 30 */
void     k10d_subcpu_post_key_record(const uint8_t *payload9);
const uint8_t *k10d_subcpu_get_rom(void);      /* 256 KiB internal flash array */
int      k10d_subcpu_rom_dirty(void);          /* 1 if internal flash was erased/programmed */

#endif
