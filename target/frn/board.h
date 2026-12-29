/*
 * The board an FR CPU sits on.
 *
 * The CPU core (target/frn) implements the FR instruction set and the FR60 on-chip peripherals. What lies
 * outside the chip -- device models that advance with guest time, board interrupt sources, the board's
 * memory map -- belongs to the machine (hw/frn) and reaches the core only through this table, so one CPU
 * core serves several cameras. A CPU with no board (board == NULL) runs instructions only.
 *
 * Hooks marked "per instruction" are called once for every guest instruction of the main CPU: keep them
 * cheap, and do the work in the device's own state.
 */
#ifndef FRN_BOARD_H
#define FRN_BOARD_H

#include "cpu.h"

typedef struct FrnBoard {
    const char *name;
    /* per instruction: one instruction of device time (engines counting down, timed messages) */
    void (*tick)(CPUFRNState *env);
    /* per instruction, FRN_JIT=1: the same, allowed to skip ticks that cannot change device state */
    void (*tick_lean)(CPUFRNState *env);

    /*
     * Interrupt requests from the board's devices, as FR vectors: irq_vec[i] is board source i's vector (its
     * level is the FR60's ICR for that vector, 0x440 + vector - 16), and the list order is the order in which
     * requests of equal level are taken -- after the FR60's own sources. irq_name[i] labels it in FRN_TR_IRQ.
     */
    const uint8_t *irq_vec;
    const char *const *irq_name;
    int n_irq;
    /* per instruction while I = 1: bit i set = board source i requests now (a poll may latch a request) */
    uint32_t (*irq_poll)(CPUFRNState *env, int lean);
    /* board source i's request was taken: clear whatever the board latched for it */
    void (*irq_taken)(CPUFRNState *env, int src);

    /* FRN_ENDSTATE, after the main CPU: the board's other CPUs (frn_dump_cpu) and a hash of each of its
     * memories (frn_hash_bytes), one "name=hash" line each, so two runs can be compared */
    void (*dump_state)(FILE *f);
} FrnBoard;

/* FRN_ENDSTATE helpers: a CPU's registers as "<tag> name=value" lines, and the FNV-1a hash of n bytes
 * (0 for NULL). */
void frn_dump_cpu(FILE *f, const char *tag, CPUFRNState *env);
uint64_t frn_hash_bytes(const uint8_t *p, size_t n);

/* The level (0-31) an FR interrupt vector is programmed to in the ICR; 31 = disabled. */
uint32_t frn_irq_level(CPUFRNState *env, unsigned vec);

/*
 * Memory access for device models (DMA engines and the like) through the main CPU's view of the bus: the
 * same bytes a CPU load returns, through the core's direct host windows where they apply. frn_bus_st8 is a
 * hardware store: FRN_ETRACE records it as one. frn_bus_set_env selects the CPU whose bus is used.
 */
void frn_bus_set_env(CPUFRNState *env);
uint8_t frn_bus_ld8(uint32_t a);
uint32_t frn_bus_ld16(uint32_t a);
uint32_t frn_bus_ld32(uint32_t a);
void frn_bus_st8(uint32_t a, uint8_t v);

#endif
