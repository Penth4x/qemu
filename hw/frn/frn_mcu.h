/*
 * Fujitsu MB91F610A-class companion microcontroller as a second QEMU FR CPU (hw/frn/frn_mcu.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_FRN_FRN_MCU_H
#define HW_FRN_FRN_MCU_H

#include <stddef.h>
#include <stdint.h>

/* a serial channel's other end: xfer gets each transmitted byte and returns the byte clocked back in
 * (clock-synchronous mode; ignored in asynchronous mode) */
typedef struct {
    uint8_t (*xfer)(void *opaque, uint8_t tx);
    void *opaque;
} FrnMcuUartPeer;

#define FRN_MCU_NUART 4

/*
 * What is wired to the chip's pins: the camera body.  Every hook is optional; a machine with no body (or a
 * body without a hook) sees the chip alone -- every input pin high (pulled up), every A/D channel at full
 * scale (0x3ff), nothing ticking, no serial peers.  The hooks run on the companion's instruction time base,
 * inside the chip's register accesses and per-instruction tick, in the order documented here.
 *
 * The body reads the chip's register file (frn_mcu_io: latched output / direction / control bytes) and the
 * time per companion instruction (frn_mcu_cpi) directly; it drives the chip through frn_mcu_extint(),
 * frn_mcu_udc_add() and frn_mcu_uart_rx().
 */
typedef struct FrnMcuBody {
    /* once, at chip creation, after the on-chip registers are reset */
    void (*init)(void);
    /* the levels of the input pins of port `port` (0-F) as read through PDR; only the bits whose DDR bit is 0
     * are used */
    uint8_t (*port_pins)(uint32_t port);
    /* a byte is about to be written to on-chip I/O address `a` (before the chip decodes it) */
    void (*io_write)(uint32_t a, uint8_t v);
    /* a byte was latched into on-chip I/O address `a` (a plain register: not one of the chip's own special
     * registers), before the interrupt controller is re-evaluated */
    void (*io_written)(uint32_t a, uint8_t v);
    /* serial channel `ch`'s SODR was written (the transfer starts) */
    void (*uart_tx)(int ch, uint8_t v);
    /* the 10-bit value on A/D channel `ch` (0-15) at the end of a conversion */
    uint16_t (*adc_in)(int ch);
    /* once per companion instruction, after the chip's peripherals have counted and before the interrupt
     * controller is re-evaluated */
    void (*tick)(void);
    /* optional: true when tick() would be a no-op for the current port/motor/key state, allowing
     * frn_mcu_tick_lean to skip body ticks until the next peripheral event, I/O access, or frn_mcu_wake() */
    bool (*tick_idle)(void);
    /* the serial channels' other ends */
    FrnMcuUartPeer uart[FRN_MCU_NUART];
} FrnMcuBody;

/* the on-chip I/O register file (latched bytes) and the machine clock cycles per companion instruction */
#define FRN_MCU_IO_SIZE 0x1000u
extern uint8_t frn_mcu_io[FRN_MCU_IO_SIZE];
extern uint32_t frn_mcu_cpi;

/* set when FRN_COMPANION=1: the companion CPU's state, stepped by the main CPU's interpreter */
extern CPUFRNState *frn_mcu_env;
extern uint32_t frn_mcu_xrom_base;   /* nonzero: FRN_COMPANION_XROM is loaded at this address */
int frn_mcu_ours_in_ram(uint32_t pc);  /* FRN_COMPANION_RAMCODE: a verified RAM copy of XROM code */

void frn_mcu_uart_peer(int ch, FrnMcuUartPeer peer);
void frn_mcu_uart_rx(int ch, uint8_t byte);

/* Host pointers to the companion's plain memory, for the interpreter's fast-path loads: internal RAM,
 * internal flash (only valid while the chip is in read-array mode, frn_mcu_flash_mr), and the optional
 * FRN_COMPANION_XROM.  NULL / 0 when absent.  I/O and the flash control block are never covered. */
#define FRN_MCU_RAM_BASE   0x0003C000u
#define FRN_MCU_RAM_SIZE   0x00004000u
#define FRN_MCU_FLASH_BASE 0x000C0000u
#define FRN_MCU_FLASH_SIZE 0x00040000u
#define FRN_MCU_XROM_BASE  0x00100000u
extern uint8_t *frn_mcu_ram_host, *frn_mcu_flash_host;
extern MemoryRegion *frn_mcu_flash_mr;
extern const uint8_t *frn_mcu_xrom_host;
extern uint32_t frn_mcu_xrom_size;

/* Direct on-chip I/O access for the companion CPU's lean interpreter path (0 <= off, off + size <= FRN_MCU_IO_SIZE). */
uint32_t frn_mcu_io_read(uint32_t off, unsigned size);
void frn_mcu_io_write(uint32_t off, uint32_t v, unsigned size);

int frn_mcu_enabled(void);
/* the companion program is the 256 KiB at prog_offset in the update image (K10D 0x800000, K100D 0x400000);
 * body may be NULL */
void frn_mcu_init(const char *cpu_type, const uint8_t *image, size_t image_len, size_t prog_offset,
                  const FrnMcuBody *body);
/* board.h run_others: step the companion one instruction per FRN_COMPANION_RATIO main ones */
void frn_mcu_run(CPUFRNState *main, int insns, int lean);
const uint8_t *frn_mcu_flash(void);   /* its 256 KiB internal flash, or NULL */
int frn_mcu_flash_dirty(void);          /* programmed/erased since power-on */
void frn_mcu_tick(void);                /* one companion instruction elapsed */
void frn_mcu_tick_lean(void);           /* FRN_JIT=1: same effects, skips idle ticks to next event */
void frn_mcu_wake(void);                /* wake frn_mcu_tick_lean horizon (e.g. async key record posted) */
void frn_mcu_extint(int bank, int ch, int level);  /* external interrupt pin */
/* turn up/down counter `ch` (0 = UDCR0 at 0xB3, 1 = UDCR1 at 0xB2) by `delta` counts */
void frn_mcu_udc_add(int ch, uint8_t delta);
/* current 16-bit reload timer 0 count (and reload register if rlr != NULL), for SAFOX pixel-clock readout */
uint16_t frn_mcu_tmr0(uint16_t *rlr);
/* clock one external AF encoder pulse on TIN2 (TMR2 when CSL=11) and EIRR1 ch5 (vec 42) */
void frn_mcu_af_pulse(void);

#endif
