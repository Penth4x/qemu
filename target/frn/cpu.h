/*
 * Fujitsu FR (FR60Lite / Milbeaut MB91683) CPU — QEMU target.
 * 32-bit, big-endian, RISC-ish with branch delay slots and a banked
 * system/user stack pointer (r15). Modelled faithfully on the reference
 * Python emulator fremu.py (k10d-re): same register file, PS layout, and
 * delayed-transfer semantics.
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#ifndef FRN_CPU_H
#define FRN_CPU_H

#include "cpu-qom.h"
#include "exec/cpu-common.h"
#include "exec/cpu-interrupt.h"
#include "exec/cpu-defs.h"

/*
 * Plain memory the interpreter accesses through host pointers instead of the address space (no device
 * model, no side effects): guest range [base, base + span) backed by host bytes. Offsets at or above
 * size alias modulo size (a power of two; size == span: no aliasing). With romd set, the window is direct
 * only while that ROM device is in ROM (read-array) mode. The board fills a CPU's windows (board.h);
 * they are tried in order.
 */
typedef struct FrnMemWindow {
    uint32_t base, span, size;
    const uint8_t *host;         /* direct host backing for reads */
    MemoryRegion *romd;
    uint32_t flags;
    uint8_t *wr_host;            /* non-NULL only for plain writable RAM (direct stores in lean mode) */
} FrnMemWindow;
#define FRN_MAX_WIN 4
/* The window is a ROM device (romd) on a 16-bit bus -- a flash chip: while it is out of ROM mode the CPU reads
 * it through the address space, because leaving ROM mode flushes the softmmu TLB only when the CPU next leaves
 * its execution loop, and a stale ROM page would hide the chip's status; and a 32-bit store reaches it as two
 * 16-bit ones. */
#define FRN_WIN_FLASH16 (1u << 0)

#define FRN_NGPR 16          /* r0..r15 ; r15 is the active (banked) stack ptr */

/*
 * PS (program status) layout as packed by fremu.pack_ps():
 *   bit5 = S (stack select: 0 => r15 is SSP, 1 => USP)
 *   bit4 = I (interrupt enable)
 *   bit3 = N, bit2 = Z, bit1 = V, bit0 = C   (CCR)
 *   bits 16..20 = ILM (interrupt level mask), reset value 0x0F
 * We keep the condition bits decomposed (like fremu) for a correct first
 * port; a lazy cc_op optimisation can come later without changing semantics.
 */
typedef struct CPUArchState {
    uint32_t regs[FRN_NGPR];  /* general registers; regs[15] = active SP */
    uint32_t pc;

    /* dedicated / system registers */
    uint32_t rp;              /* return pointer */
    uint32_t tbr;             /* trap base register (vector table top = tbr+0x3fc) */
    uint32_t ssp;             /* banked system stack pointer */
    uint32_t usp;             /* banked user stack pointer   */
    uint32_t mdh, mdl;        /* multiply/divide result high/low */
    uint32_t bp, fcr, esr, dbr;  /* other special regs (SR_NAMES 6,7,8,15) */

    /* program status (kept decomposed) */
    uint32_t cc_n, cc_z, cc_v, cc_c;  /* condition flags, each 0/1 */
    uint32_t sf;              /* S: stack select */
    uint32_t i_flag;          /* I: interrupt enable */
    uint32_t ilm;             /* interrupt level mask (reset 0x0f) */
    uint32_t d0, d1;          /* SCR division bits D0 (PS bit 9) / D1 (PS bit 10): step-division state */

    /*
     * Branch delay slot. FR delayed transfers (ret:D, call:D, jmp:D, bra:D,
     * b<cc>:D, ldi:D ...) take effect AFTER the following instruction. In TCG
     * this is handled like MicroBlaze's btarget/D_FLAG: when delay_armed is
     * set, the instruction in the delay slot executes, then control transfers
     * to delay_pc. Modelled explicitly here for the interpreter-parity bring-up.
     */
    uint32_t delay_pc;
    uint32_t delay_armed;

    /* pending hardware interrupt bookkeeping (Milbeaut reload timer + DICR) */
    uint32_t pending_vec;
    uint32_t pending_level;
    uint32_t pending_valid;      /* fremu pending_irq is-not-None */
    uint32_t dicr_pending;       /* FR delayed interrupt (DICR bit0) */

    /* Milbeaut reload-timer ch0 (fremu model) */
    uint32_t tmr_running;
    uint32_t tmr_count;
    uint32_t tmr_reload;
    uint32_t tmr_div;

    /* instructions this CPU has executed (the K10D main board's own time base is frn_ic) */
    uint64_t icount;

    /*
     * Interrupt request from the board's interrupt controller device, for a CPU without the
     * built-in K10D main-board model: level-triggered (it stays while the source is pending, the
     * handler clears the source), ext_irq_level 31 = none. Taken at an instruction boundary when
     * I = 1 and ILM > level, through the TBR vector table, like the main CPU's sources.
     */
    uint32_t ext_irq_vec;
    uint32_t ext_irq_level;

    uint32_t bsm_result;         /* FR60 bit search module: the detection result (0-32) */

    /* Fields below survive CPU reset: set by the board when it creates the CPU. */
    struct {} end_reset_fields;
    bool board_main;             /* the K10D main CPU: runs the built-in main-board model */
    const struct FrnBoard *board; /* the machine around this CPU (board.h); NULL: instructions only */
    FrnMemWindow win[FRN_MAX_WIN]; /* this CPU's direct memory, set by the board (frn_set_windows) */
    int nwin;
    int flash16_win;             /* 1 + index of the FRN_WIN_FLASH16 window, 0 = none */
    /* Cached code-fetch window (frn_fetch_host) and fast-path writable RAM windows (lean rd/wr). */
    uint32_t fetch_base, fetch_limit;
    const uint8_t *fetch_host;
    const MemoryRegion *fetch_romd;
    uint32_t ram0_base, ram0_span, ram0_mask;
    uint8_t *ram0_host;
    uint32_t ram1_base, ram1_span, ram1_mask;
    uint8_t *ram1_host;
    uint8_t *onchip_host;        /* the FR60 on-chip register block (ICR etc.) as plain RAM, or NULL */
    uint32_t onchip_size;        /* bytes of plain RAM at address 0 behind onchip_host (0: unknown) */
    uint32_t code_lo, code_hi;   /* valid interrupt / INT handler addresses [lo, hi) */
    bool reset_state_set;        /* CPU reset loads reset_pc / reset_tbr (else they stay 0) */
    uint32_t reset_pc, reset_tbr;
} CPUFRNState;

struct ArchCPU {
    CPUState parent_obj;
    CPUFRNState env;
};

struct FRNCPUClass {
    CPUClass parent_class;
    DeviceRealize parent_realize;
    ResettablePhases parent_phases;
};

#define CPU_RESOLVING_TYPE TYPE_FRN_CPU

/* FR has no MMU on MB91683 — single flat address space. */
#define MMU_USER_IDX 0

void frn_cpu_do_interrupt(CPUState *cs);
bool frn_cpu_exec_interrupt(CPUState *cs, int int_req);
hwaddr frn_cpu_get_phys_page_debug(CPUState *cs, vaddr addr);
void frn_cpu_dump_state(CPUState *cpu, FILE *f, int flags);
int frn_cpu_gdb_read_register(CPUState *cpu, GByteArray *buf, int reg);
int frn_cpu_gdb_write_register(CPUState *cpu, uint8_t *buf, int reg);

void frn_tcg_init(void);
void frn_translate_code(CPUState *cs, TranslationBlock *tb,
                        int *max_insns, vaddr pc, void *host_pc);

/* Pack/unpack PS between the decomposed fields and the 32-bit PS word,
 * matching fremu.pack_ps()/unpack_ps() bit layout exactly. */
static inline uint32_t frn_pack_ps(const CPUFRNState *env)
{
    return ((env->sf & 1) << 5) | ((env->i_flag & 1) << 4)
         | ((env->cc_n & 1) << 3) | ((env->cc_z & 1) << 2)
         | ((env->cc_v & 1) << 1) | (env->cc_c & 1)
         | ((env->d1 & 1) << 10) | ((env->d0 & 1) << 9)
         | ((env->ilm & 0x1f) << 16);
}

static inline void frn_unpack_ps(CPUFRNState *env, uint32_t ps)
{
    env->sf     = (ps >> 5) & 1;
    env->i_flag = (ps >> 4) & 1;
    env->cc_n   = (ps >> 3) & 1;
    env->cc_z   = (ps >> 2) & 1;
    env->cc_v   = (ps >> 1) & 1;
    env->cc_c   = ps & 1;
    env->ilm    = (ps >> 16) & 0x1f;
    env->d0     = (ps >> 9) & 1;
    env->d1     = (ps >> 10) & 1;
}


/* defined in hw/frn/k10d.c, used by target/frn/op_helper.c */

/* defined in target/frn/op_helper.c, used by hw/frn/k10d.c and hw/frn/k100d.c */
extern long frn_ic, frn_clk;
extern int frn_clk_mode;
static inline long frn_clock_ticks(void) { return frn_clk_mode == 1 ? frn_clk : frn_ic; }
int64_t frn_clock_ns(void);                         /* the machine's emulated time base, ns */
int64_t frn_clock_tick_of_ns(int64_t ns);           /* smallest frn_clock_ticks() where frn_clock_ns() >= ns */

#endif
