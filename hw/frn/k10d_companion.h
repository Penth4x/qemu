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

int k10d_companion_enabled(void);
void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len);
const uint8_t *k10d_companion_flash(void);   /* its 256 KiB internal flash, or NULL */

#endif
