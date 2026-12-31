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
    /* the main CPU's serial channel 0 data register (0x61) is not a debug console: don't echo its bytes to
     * stderr (the K100D streams binary set-up tables to its sensor front end there) */
    bool no_uart61_echo;
    /* default to FRN_CLOCK=insns (1 emulated tick per main-CPU instruction) when FRN_CLOCK is unset; an
     * explicit FRN_CLOCK=calls|insns still wins. Used by boards whose stock firmware runs long call-free
     * hardware-timer busy-waits (where the call clock's 1/64 non-idle heuristic would slow waits 64x). */
    bool default_insn_clock;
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

    /*
     * The main CPU's loads and stores outside its direct windows, after the core's own observers (traces,
     * watches, FRN_FORCE). bus_read: answer from a board device (true, *v) or leave it to the address space
     * (false). bus_write is called with FRN_BUS_BEFORE_STORE before the store reaches the address space and
     * with FRN_BUS_AFTER_STORE after it (8-bit stores get both; 16-bit stores only AFTER; 32-bit stores only
     * BEFORE -- where the K10D's device models have always run). size is 1, 2 or 4 bytes.
     */
    bool (*bus_read)(CPUFRNState *env, uint32_t a, int size, uint32_t *v);
    uint32_t bus_read_min;   /* lowest address bus_read() ever handles (0 = any) */
    void (*bus_write)(CPUFRNState *env, uint32_t a, int size, uint32_t v, int phase);

    /* The main CPU runs only while this returns true (NULL: always) -- e.g. until a companion CPU powers it. */
    bool (*main_powered)(void);
    /* after each batch of insns main-CPU instructions (run or held off): run the board's other CPUs for that
     * much time, one instruction at a time with frn_cpu_take_irq + frn_cpu_exec (lean: FRN_JIT=1) */
    void (*run_others)(CPUFRNState *main, int insns, int lean);

    /* FRN_INPUT: press or release a button by name (false: no such button); led=K counts led_ons */
    bool (*key)(const char *name, bool down);
    unsigned (*led_ons)(void);
    /* FRN_FRAMES: sample the screen at emulated time ic (frames_final: the one showing at exit); returns the
     * new frame's number, or -1 if nothing changed, and its hash */
    int (*frames_tick)(long ic, uint64_t *hash);
    int (*frames_final)(long ic, uint64_t *hash);

    /* FRN_ENDSTATE, after the main CPU: the board's other CPUs (frn_dump_cpu) and a hash of each of its
     * memories (frn_hash_bytes), one "name=hash" line each, so two runs can be compared */
    void (*dump_state)(FILE *f);
} FrnBoard;

enum { FRN_BUS_BEFORE_STORE, FRN_BUS_AFTER_STORE };

/* Install a CPU's direct-memory windows (cpu.h FrnMemWindow), tried in the given order. */
void frn_set_windows(CPUFRNState *env, const FrnMemWindow *w, int n);

/* Where diagnostic device output goes: the FRN_TRACE file if one is open, else stderr. */
FILE *frn_trace_out(void);

/* The firmware's RTOS current-task variable (a halfword) and the value it holds when idle (0 is also
 * treated as idle, covering pre-RTOS boot): the call clock, FRN_INPUT idle= and the etrace task watch
 * default to it. Set by the board before the CPU runs; FRN_INPUT_TASKVAR overrides the address. */
void frn_set_rtos_taskvar(uint32_t a, uint16_t idle_val);

/*
 * A bus master's word access (a board DMA engine) through the main CPU's full path, devices included; the core's
 * observers count it as hardware, not the running task (the SDRAM profiler skips it; FRN_ETRACE records the
 * store as a hardware store). frn_etr_hw records any other hardware store (width in bytes).
 */
uint32_t frn_hw_ld32(CPUFRNState *env, uint32_t a);
void frn_hw_st32(CPUFRNState *env, uint32_t a, uint32_t v);
void frn_etr_hw(int w, uint32_t a, uint32_t v);

/* One instruction on a CPU other than the main one: take its pending interrupt request (ext_irq_vec /
 * ext_irq_level, at an instruction boundary), then execute one instruction (lean: the FRN_JIT executor). */
void frn_cpu_take_irq(CPUFRNState *c);
void frn_cpu_exec(CPUFRNState *c, int lean);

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
