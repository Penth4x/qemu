/*
 * Fujitsu FR interpreter helper — faithful C port of fremu.py _execute.
 * Executes exactly one instruction at env->pc per call, carrying the FR branch
 * delay slot across calls via env->delay_armed/delay_pc. Memory goes through
 * QEMU's softmmu accessors (big-endian, matching FR), so RAM/ROM/MMIO/devices
 * all work "for free". Validated against fremu by PC/state parity.
 *
 * NOTE (bring-up scope): the Milbeaut timer tick + interrupt delivery and the
 * stateful 0x67000000 / timer-reg side effects are NOT modelled here yet (they
 * become real QEMU devices). The heap is NOT stubbed — real SDRAM means the
 * firmware's own allocator runs.
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "cpu.h"
#include "exec/helper-proto.h"
#include "accel/tcg/cpu-ldst.h"
#include "hw/frn/k10d_cpucom.h"
#include "hw/frn/k10d_imgproc.h"
#include "hw/frn/k10d_capture.h"
#include "system/runstate.h"
#include "system/memory.h"
#include "hw/frn/k10d_companion.h"
#include "hw/frn/k10d_usb.h"
#include "hw/frn/k10d_sd.h"
#include "hw/frn/k10d_prime_irq.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

/* Direct host access to the board's plain-RAM regions (hw/frn/k10d.c sets these). The
 * interpreter runs every guest instruction through helpers, and QEMU's softmmu lookup for
 * each fetch and load was the dominant cost. Only ROM (0x10000000, 16 MiB), SDRAM
 * (0x80000000, 256 MiB) and work RAM (0x6a000000, 1 MiB) use this; all device models and
 * debug hooks still run before the load. */
extern uint8_t *k10d_host_lowram, *k10d_host_rom, *k10d_host_rom_hi, *k10d_host_sdram, *k10d_host_wram;
extern uint32_t k10d_sdram_size;   /* real backed SDRAM size; CPU accesses above it alias (FRN_SDRAM_SIZE) */
extern uint8_t *k10d_host_blk5c;
/* 1 while the K10D main CPU executes, 0 for a CPU without the main-board model (the companion):
 * main-board hooks, traces and debug knobs act only for the main CPU. One vCPU thread at a time. */
static int frn_main_active = 1;

/* FRN_SDRAM_PROFILE=1: the FR60 external 0x8xxxxxxx SDRAM is uncached (no D-cache), so CPU loads
 * and stores pay a bus cost that the HW DMA engines (B2Y, 0x400A, JPEG) avoid. Model measured on
 * K10D Body #1 (Keel, d362, zero-spill FR30 asm probes run from on-chip SRAM 0x6a007e00, CPU 96 MHz,
 * costs net of an empty loop, no access-width dependence, no read<->write switch cost):
 *   - READS block. One 32-byte read line: same line 24 ns; the other 32 B half of the same 64 B
 *     block 120 ns; any other line 213 ns (flat to 128 MB). A read miss waits for the bus.
 *   - WRITES go to one 32-byte write line that holds dirty data until forced out (it does not
 *     drain while idle: store A then load A+4 costs the same after 32 nops as after none).
 *     Writing the held line, or into an empty buffer: 23 ns. Writing another line: 40 ns for the
 *     CPU, and the evicted line occupies the bus for 124 ns (same 4 KB page) / 130 ns (other
 *     page) in the background; a write or read miss that needs the bus meanwhile stalls.
 *   - Reading the line held in the write buffer forces a blocking commit (61 ns, after any bus
 *     wait) before the read; writing the line held in the read buffer invalidates it.
 * Time between accesses is taken as main-CPU instructions x 16.3 ns (see [sdram-est]). Reproduces
 * the POVL nop-distance sweeps within a few ns, except alternating writes to two lines (model 105
 * vs 80 ns/pair with long gaps, 178 vs 160 with none) and the write stride sweep (83/89 vs 78/84).
 * The firmware's _memcpy_bytes loop models at 52 ns/byte vs 61 measured. OPEN: an in-place byte
 * read-modify-write loop (load x, ALU work, store x, load x+1) pays a forced commit plus a far
 * read on every element here, as the store A / load A+4 probe implies, but Grain/Vignette on
 * silicon look much cheaper; same-word read-after-write is unmeasured. Estimates memory stall only. */
static int frn_sdram_prof = -1;
static uint32_t frn_sd_rline = ~0u, frn_sd_wline = ~0u, frn_sd_wpage = ~0u;
static unsigned long long frn_sd_n[2][3];     /* [0 read / 1 write][read: hit/half/far | write: hit/evict-page/evict-far] */
static unsigned long long frn_sd_commit;      /* reads that forced a write-line commit */
static unsigned long long frn_sd_ps;          /* estimated memory stall time, picoseconds */
static unsigned long long frn_sd_now, frn_sd_busfree;   /* CPU time and bus-free time, picoseconds */
long k10d_main_ic(void);                      /* below: main CPU instructions (idle spinning included) */
static long frn_sd_ic0 = -1, frn_sd_iclast;
#define FRN_SD_INSN_PS 16300ull

static unsigned long long frn_dma_ps[K10D_DMA_N], frn_dma_n[K10D_DMA_N];
static void frn_sdram_report(void);
static int frn_sdram_init(void)
{
    if (frn_sdram_prof < 0) {
        frn_sdram_prof = getenv("FRN_SDRAM_PROFILE") ? 1 : 0;
        if (frn_sdram_prof) { frn_sd_ic0 = frn_sd_iclast = k10d_main_ic(); atexit(frn_sdram_report); }
    }
    return frn_sdram_prof;
}

/* [STRICT SDRAM-COHERENCY]: on Body #1 the CPU reaches SDRAM through one 32-byte posted WRITE
 * buffer and one 32-byte READ line buffer, and hardware DMA (0x400A, RESCON, B2Y, JPEG, the d60 /
 * gdma movers) does NOT snoop either (Keel, d362: Slice #73 read back stale words until a 2-word
 * SDRAM fence was added). The written line stays held until the CPU writes another line or reads
 * that line; the read line stays until the CPU reads another line or writes into it (measured,
 * POVL). qemu's memory is coherent, so firmware missing a fence used to pass here and fail on
 * silicon. This tracks both buffers on every main-CPU SDRAM access and reports, without changing
 * data: a DMA operation touching a line still held in the CPU write buffer (it would read stale
 * memory, or have its output overwritten when the CPU line is committed), and a CPU read that
 * hits a read line DMA has overwritten since the CPU fetched it. */
static uint32_t frn_co_wline = ~0u, frn_co_rline = ~0u;
static int frn_co_rstale;
static const char *frn_co_rstale_by;
static unsigned long frn_co_viol;
static void frn_co_total(void);
static void frn_co_report(const char *what, const char *who, uint32_t line, uint32_t pc)
{
    if (frn_co_viol == 0) atexit(frn_co_total);
    if (++frn_co_viol <= 20)
        fprintf(stderr, "[STRICT SDRAM-COHERENCY] %s: %s, SDRAM line 0x%08x (pc=%08x)\n",
                what, who, 0x80000000u + (line << 5), pc);
    else if (frn_co_viol == 21)
        fprintf(stderr, "[STRICT SDRAM-COHERENCY] further violations not printed; total at exit\n");
}
static void frn_co_total(void)
{
    if (frn_co_viol > 20) fprintf(stderr, "[STRICT SDRAM-COHERENCY] total violations: %lu\n", frn_co_viol);
}
static inline void frn_co_cpu(uint32_t off, int wr, uint32_t pc)
{
    uint32_t line = off >> 5;
    if (!wr) {
        if (line == frn_co_wline) frn_co_wline = ~0u;               /* read of the held line commits it */
        if (line == frn_co_rline) {
            if (frn_co_rstale) {
                frn_co_report("CPU read hit its read line after DMA overwrote it (stale data on silicon)",
                              frn_co_rstale_by, line, pc);
                frn_co_rstale = 0;                                    /* report once per line */
            }
        } else {
            frn_co_rline = line; frn_co_rstale = 0;
        }
    } else {
        frn_co_wline = line;                                          /* the previous held line is committed */
        if (line == frn_co_rline) { frn_co_rline = ~0u; frn_co_rstale = 0; }
    }
}
/* A DMA operation reads (wr = 0) or writes (wr = 1) [addr, addr + len) in SDRAM. addr is either a
 * PRIME DMA register value (30-bit physical offset, 0x0xxxxxxx) or a CPU address (0x8xxxxxxx). */
void k10d_dma_touch(uint32_t addr, uint32_t len, int wr, const char *who)
{
    uint32_t off = addr >= 0x80000000u ? addr - 0x80000000u : addr;
    if (!len || off >= 0x10000000u) return;
    if (off >= k10d_sdram_size) off &= (k10d_sdram_size - 1u);
    uint32_t lo = off >> 5, hi = (off + len - 1u) >> 5;
    if (frn_co_wline != ~0u && frn_co_wline >= lo && frn_co_wline <= hi) {
        frn_co_report(wr ? "DMA writes a line the CPU still holds in its posted write buffer (CPU data will overwrite it)"
                         : "DMA reads a line the CPU still holds in its posted write buffer (DMA sees stale memory)",
                      who, frn_co_wline, 0);
        frn_co_wline = ~0u;                                           /* report once */
    }
    if (wr && frn_co_rline != ~0u && frn_co_rline >= lo && frn_co_rline <= hi) {
        frn_co_rstale = 1; frn_co_rstale_by = who;
    }
}

/* Engine time per operation, billed by the device models with rates measured on Body #1 (Keel,
 * d362, PDMABW microbenchmark, not fitted to any recipe). The emulator completes DMA instantly, so
 * when the firmware really waited is unknown; the report gives a fully serial total and one with
 * RC0 and RC1 assumed perfectly overlapped (they run 2.00x in parallel on silicon). */
void k10d_dma_account(int engine, double ns)
{
    if (engine < 0 || engine >= K10D_DMA_N || frn_sdram_init() <= 0) return;
    frn_dma_ps[engine] += (unsigned long long)(ns * 1000.0);
    frn_dma_n[engine]++;
}

static void frn_sdram_report(void)
{
    unsigned long long rd = frn_sd_n[0][0] + frn_sd_n[0][1] + frn_sd_n[0][2];
    unsigned long long wr = frn_sd_n[1][0] + frn_sd_n[1][1] + frn_sd_n[1][2];
    int anydma = 0;
    for (int e = 0; e < K10D_DMA_N; e++) anydma |= frn_dma_n[e] != 0;
    if (!rd && !wr && !anydma) return;
    fprintf(stderr, "[sdram] CPU SDRAM loads+stores: %llu -> ~%.1f ms (~%.2f s) memory stall, "
            "Body #1 read line + posted write line model (instructions not included)\n",
            rd + wr, frn_sd_ps / 1e9, frn_sd_ps / 1e12);
    fprintf(stderr, "[sdram-class] rd hit/half/far=%llu/%llu/%llu wr hit/evict-page/evict-far=%llu/%llu/%llu "
            "rd-forced-commits=%llu\n", frn_sd_n[0][0], frn_sd_n[0][1], frn_sd_n[0][2],
            frn_sd_n[1][0], frn_sd_n[1][1], frn_sd_n[1][2], frn_sd_commit);
    long ic = k10d_main_ic() - frn_sd_ic0;
    fprintf(stderr, "[sdram-insns] main CPU instructions while profiling: %ld (includes idle spinning)\n", ic);
    /* 16.3 ns/instruction (1.56 cycles at 96 MHz): fitted on ONE Body #1 delta, Slice #71 optin minus
     * fast (same DMA work), under the earlier additive memory model. Idle spinning is counted, so only
     * differences between two runs are meaningful. */
    static const char *en[K10D_DMA_N] = { "B2Y", "0x400A", "RC0", "RC1", "JPEG" };
    double dma = 0, rc0 = frn_dma_ps[K10D_DMA_RC0] / 1e12, rc1 = frn_dma_ps[K10D_DMA_RC1] / 1e12;
    fprintf(stderr, "[sdram-dma]");
    for (int e = 0; e < K10D_DMA_N; e++) {
        fprintf(stderr, " %s=%llux/%.3fs", en[e], frn_dma_n[e], frn_dma_ps[e] / 1e12);
        dma += frn_dma_ps[e] / 1e12;
    }
    double dma_par = dma - (rc0 < rc1 ? rc0 : rc1);
    fprintf(stderr, " -> serial %.3f s, RC0||RC1 overlapped %.3f s\n", dma, dma_par);
    double cpu = frn_sd_ps / 1e12 + ic * 16.3e-9;
    fprintf(stderr, "[sdram-est] memory %.2f s + instructions %.2f s (16.3 ns each) + DMA %.2f..%.2f s "
            "= %.2f..%.2f s; compare deltas between runs\n",
            frn_sd_ps / 1e12, ic * 16.3e-9, dma_par, dma, cpu + dma_par, cpu + dma);
}

static inline void frn_sd_stall(unsigned long long ps) { frn_sd_ps += ps; frn_sd_now += ps; }
static inline void frn_sd_waitbus(void) { if (frn_sd_busfree > frn_sd_now) frn_sd_stall(frn_sd_busfree - frn_sd_now); }

static inline void frn_sdram_profile(uint32_t off, int wr, long ic)
{
    uint32_t line = off >> 5;
    frn_sd_now += (unsigned long long)(ic - frn_sd_iclast) * FRN_SD_INSN_PS;
    frn_sd_iclast = ic;
    if (!wr) {
        if (line == frn_sd_wline) {                 /* read of the held write line: blocking commit */
            frn_sd_waitbus(); frn_sd_stall(61000); frn_sd_wline = ~0u; frn_sd_commit++;
        }
        if (line == frn_sd_rline) { frn_sd_n[0][0]++; frn_sd_stall(24000); return; }
        int half = (line >> 1) == (frn_sd_rline >> 1);
        frn_sd_waitbus();
        frn_sd_n[0][half ? 1 : 2]++;
        frn_sd_stall(half ? 120000 : 213000);
        frn_sd_rline = line;
    } else {
        uint32_t page = off >> 12;
        if (line == frn_sd_wline || frn_sd_wline == ~0u) {
            frn_sd_n[1][0]++; frn_sd_stall(23000);
        } else {                                     /* evict the held line in the background */
            int far = page != frn_sd_wpage;
            frn_sd_waitbus();
            frn_sd_n[1][far ? 2 : 1]++;
            frn_sd_busfree = frn_sd_now + (far ? 130000 : 124000);   /* bus time starts at the store */
            frn_sd_stall(40000);
        }
        frn_sd_wline = line; frn_sd_wpage = page;
        if (line == frn_sd_rline) frn_sd_rline = ~0u;
    }
}

/* Nonzero while a DMA model (SD block mover 0xd60, gdma channels) moves data through the CPU
 * access functions: those transfers are hardware, not CPU loads/stores, and are not billed. */
static int frn_hw_xfer;

/* Called from the main CPU's data access functions (rd8/16/32_raw, wr8/16/32_raw) only. Not from
 * frn_host: that resolver also serves instruction fetch (I-cached) and the image-processor / capture
 * DMA engines (k10d_img_ld8), none of which pay the uncached CPU row cost. */
static inline void frn_sdram_cpu(uint32_t a, int wr, unsigned size, uint32_t pc)
{
    if (a - 0x80000000u < 0x10000000u) {
        if (frn_hw_xfer) { k10d_dma_touch(a, size, wr, "d60/gdma DMA"); return; }
        uint32_t o = a - 0x80000000u;
        if (o >= k10d_sdram_size) o &= (k10d_sdram_size - 1u);
        frn_co_cpu(o, wr, pc);
    }
    if (likely(frn_sdram_prof == 0) || frn_hw_xfer) return;
    if (frn_sdram_prof < 0 && !frn_sdram_init()) return;
    uint32_t off = a - 0x80000000u;
    if (off >= 0x10000000u) return;
    if (off >= k10d_sdram_size) off &= (k10d_sdram_size - 1u);
    frn_sdram_profile(off, wr, k10d_main_ic());
}

static inline const uint8_t *frn_host(uint32_t a, unsigned n)
{
    if (a - 0x80000000u <= 0x10000000u - n) {
        if (!k10d_host_sdram) return NULL;
        uint32_t off = a - 0x80000000u;
        /* SDRAM-controller aliasing: wrap CPU accesses above the real size into [0, size). Straddling
         * the wrap boundary falls to the slow path (rare). Default 256 MiB size = identity (no wrap). */
        if (off >= k10d_sdram_size) { off &= (k10d_sdram_size - 1u); if (off + n > k10d_sdram_size) return NULL; }
        return k10d_host_sdram + off;
    }
    /* ROM window: the low 8 MiB may be an emulated flash chip (FRN_PFLASH) -- while it is in a
     * command / status / CFI mode its reads must go through the device, not the backing store */
    if (a - 0x10000000u <= 0x00800000u - n)
        return k10d_host_rom && k10d_flash_array_mode() ? k10d_host_rom + (a - 0x10000000u) : NULL;
    if (a - 0x10800000u <= 0x00800000u - n) return k10d_host_rom_hi ? k10d_host_rom_hi + (a - 0x10800000u) : NULL;
    if (a - 0x6a000000u <= 0x00100000u - n) return k10d_host_wram ? k10d_host_wram + (a - 0x6a000000u) : NULL;
    return NULL;
}
static inline uint32_t frn_ld16(CPUFRNState *e, uint32_t a)
{
    const uint8_t *h = frn_host(a, 2);
    return h ? (uint32_t)(h[0] << 8 | h[1]) : cpu_lduw_be_data(e, a);
}
static inline uint32_t frn_ld32(CPUFRNState *e, uint32_t a)
{
    const uint8_t *h = frn_host(a, 4);
    return h ? ((uint32_t)h[0] << 24 | h[1] << 16 | h[2] << 8 | h[3]) : cpu_ldl_be_data(e, a);
}
/* Low-RAM control registers read every instruction (timer 0x4e/0x4f, ICR 0x440-0x47f). */
static inline uint32_t frn_icr(CPUFRNState *e, uint32_t a)
{
    return k10d_host_lowram ? k10d_host_lowram[a] : cpu_ldub_data(e, a);
}
void frn_etr_hw(int w, uint32_t a, uint32_t v);      /* FRN_ETRACE hardware store (below) */
void frn_etr_frame(int n, uint32_t h);               /* FRN_ETRACE FRAME record (below) */
int k10d_frames_tick(long ic, uint64_t *hash_out);   /* hw/frn/k10d_display.c (FRN_FRAMES) */
int k10d_frames_final(long ic, uint64_t *hash_out);  /* hw/frn/k10d_display.c: the screen at exit */
/* k10d_sd_* declarations come from hw/frn/k10d_sd.h */
static CPUFRNState *k10d_img_env;
static uint32_t k10d_img_ram16(uint32_t a) { return cpu_lduw_be_data(k10d_img_env, a); }
static uint32_t k10d_img_ram32(uint32_t a) { return cpu_ldl_be_data(k10d_img_env, a); }
static void k10d_img_st8(uint32_t a, uint8_t v) { cpu_stb_data(k10d_img_env, a, v); frn_etr_hw(1, a, v); }
static uint8_t k10d_img_ld8(uint32_t a) { const uint8_t *h = frn_host(a, 1); return h ? *h : cpu_ldub_data(k10d_img_env, a); }

#define M32 0xffffffffu
#define FW_BASE 0x10000000u
#define FW_END  0x11000000u   /* ROM window top (approx; exact = base+fw_size) */
#define TIMER_VECTOR 24u
#define TIMER_ICR    0x448u
#define DELAYED_VEC  63u

static void frn_timer_reg_written(CPUFRNState *e);

/* -------------------------------------------------------------------------
 * Inspectability: env-gated execution tracer (gold-standard core goal).
 * Performance is deliberately secondary; every interrupt and watched call is
 * observable. Controlled entirely by environment variables, parsed once:
 *   FRN_TRACE_FILE=path   send trace output here (default stderr)
 *   FRN_TRACE_IRQ=1       log every interrupt dispatch (vec, handler, from, ilm)
 *   FRN_TRACE_CALLS=hex,hex,...   log each time PC reaches one of these
 *                         addresses, with args r4-r7 and return addr (rp)
 * ------------------------------------------------------------------------- */
#define FRN_WATCH_MAX 32
static int      frn_tr_ready;
static FILE    *frn_tr_out;
static int      frn_tr_irq;
static uint32_t frn_tr_watch[FRN_WATCH_MAX];
static int      frn_tr_watch_n;

static void frn_trace_setup(void)
{
    const char *f, *s;
    if (frn_tr_ready) {
        return;
    }
    frn_tr_ready = 1;
    frn_tr_out = stderr;
    f = getenv("FRN_TRACE_FILE");
    if (f && *f) {
        FILE *fp = fopen(f, "w");
        if (fp) {
            frn_tr_out = fp;
            setvbuf(fp, NULL, _IOLBF, 0);
        }
    }
    frn_tr_irq = (getenv("FRN_TRACE_IRQ") != NULL);
    s = getenv("FRN_TRACE_CALLS");
    while (s && *s && frn_tr_watch_n < FRN_WATCH_MAX) {
        char *end;
        unsigned long v = strtoul(s, &end, 16);
        if (end == s) {
            break;
        }
        frn_tr_watch[frn_tr_watch_n++] = (uint32_t)v;
        s = (*end == ',') ? end + 1 : end;
    }
}

static inline int frn_tr_watched(uint32_t pc)
{
    for (int i = 0; i < frn_tr_watch_n; i++) {
        if (frn_tr_watch[i] == pc) {
            return 1;
        }
    }
    return 0;
}

/*
 * Memory snapshot for inspection. FRN_SNAP=path and FRN_SNAP_AT=<million insns>
 * dump the whole 64 MiB SDRAM (0x80000000..0x84000000) to a raw file once the
 * instruction count crosses the threshold, so the framebuffer can be rendered
 * offline. Written directly from the interpreter (no fragile monitor). A comma
 * list in FRN_SNAP_AT takes successive snapshots (path gets a .N suffix).
 */
/*
 * PC histogram (inspectability): when FRN_HIST is set, count executed PCs in
 * 16-byte buckets and dump the hottest to <FRN_SNAP>.hist.<idx> at snapshot
 * time, so we can see where the running task actually spends its cycles / what
 * loop it is parked in. Keyed by (pc>>4)&0xfffff -> the firmware's 16 MiB window.
 */
#define FRN_HIST_SZ (1u << 20)
static uint32_t *frn_hist;
static int frn_hist_on = -1;

static void __attribute__((noinline)) frn_hist_tick_slow(uint32_t pc)
{
    if (frn_hist_on < 0) {
        frn_hist_on = getenv("FRN_HIST") ? 1 : 0;
        if (frn_hist_on) {
            frn_hist = calloc(FRN_HIST_SZ, sizeof(uint32_t));
            if (!frn_hist) frn_hist_on = 0;
        }
    }
    if (frn_hist_on) {
        frn_hist[(pc >> 4) & (FRN_HIST_SZ - 1)]++;
    }
}
static inline __attribute__((always_inline)) void frn_hist_tick(uint32_t pc)
{
    if (likely(frn_hist_on == 0)) return;
    frn_hist_tick_slow(pc);
}


static void frn_hist_dump(const char *path, int idx)
{
    if (!frn_hist_on || !frn_hist) return;
    char fn[512];
    snprintf(fn, sizeof fn, "%s.hist.%d", path, idx);
    FILE *f = fopen(fn, "w");
    if (!f) return;
    /* FRN_HIST_ALL=1 dumps every non-zero bucket (for full boot-chain coverage);
     * otherwise the top 50 by hit-count. */
    if (getenv("FRN_HIST_ALL")) {
        for (uint32_t i = 0; i < FRN_HIST_SZ; i++) {
            if (frn_hist[i]) fprintf(f, "0x%08x  %u\n", 0x10000000u | (i << 4), frn_hist[i]);
        }
    } else {
        for (int top = 0; top < 50; top++) {
            uint32_t best = 0, bi = 0;
            for (uint32_t i = 0; i < FRN_HIST_SZ; i++) {
                if (frn_hist[i] > best) { best = frn_hist[i]; bi = i; }
            }
            if (best == 0) break;
            fprintf(f, "0x%08x  %u\n", 0x10000000u | (bi << 4), best);
            frn_hist[bi] = 0;
        }
    }
    fclose(f);
    fprintf(stderr, "[frn] PC histogram %d -> %s\n", idx, fn);
}

/* Write-address histogram (inspectability): FRN_WRHIST counts writes per 4 KiB
 * page so the most-written region (the framebuffer) is found without guessing. */
static uint32_t *frn_wrhist;
static int frn_wrhist_on = -1;
static inline void frn_wr_hist(uint32_t a)
{
    if (frn_wrhist_on < 0) {
        frn_wrhist_on = getenv("FRN_WRHIST") ? 1 : 0;
        if (frn_wrhist_on) {
            frn_wrhist = calloc(1u << 20, sizeof(uint32_t));
            if (!frn_wrhist) frn_wrhist_on = 0;
        }
    }
    if (frn_wrhist_on) frn_wrhist[(a >> 12) & 0xfffff]++;
}

/* Read-address histogram for MMIO polls (FRN_RDHIST): the register the firmware
 * busy-polls (the wait gate) shows up as the hottest MMIO read. */
static uint32_t *frn_rdhist;
static int frn_rdhist_on = -1;
static inline int frn_is_mmio(uint32_t a)
{
    return (a >= 0x40000000u && a < 0x50000000u) ||
           (a >= 0x67000000u && a < 0x67100000u) ||
           (a >= 0x01000000u && a < 0x10000000u);
}
static inline void frn_rd_hist(uint32_t a)
{
    if (frn_rdhist_on < 0) {
        frn_rdhist_on = getenv("FRN_RDHIST") ? 1 : 0;
        if (frn_rdhist_on) {
            frn_rdhist = calloc(1u << 20, sizeof(uint32_t));
            if (!frn_rdhist) frn_rdhist_on = 0;
        }
    }
    if (frn_rdhist_on && frn_is_mmio(a)) frn_rdhist[(a >> 4) & 0xfffff]++;
}

/* Read-before-write detector (FRN_LOG_RBW=lo-hi): find addresses the firmware READS
 * before ever WRITING them in [lo,hi) -- i.e. DATA it expects to have been pre-
 * initialized (by a boot-ROM stage we don't emulate). Logs addr+PC+value, deduped.
 * Byte-granularity written-bitmap over the window. (Andrew: "missing RAM/ROM data".) */
static uint8_t *frn_rbw_bm; static uint32_t frn_rbw_lo, frn_rbw_hi; static int frn_rbw_init = 0;
static void frn_rbw_setup(void)
{
    frn_rbw_init = 1;
    const char *s = getenv("FRN_LOG_RBW");
    if (!s) return;
    char *e; frn_rbw_lo = (uint32_t)strtoul(s, &e, 16);
    frn_rbw_hi = (*e == '-') ? (uint32_t)strtoul(e + 1, NULL, 16) : frn_rbw_lo + 0x800000;
    size_t n = (frn_rbw_hi - frn_rbw_lo + 7) / 8;
    frn_rbw_bm = calloc(n, 1);
    if (!frn_rbw_bm) frn_rbw_lo = frn_rbw_hi = 0;
}
static inline void frn_rbw_mark(uint32_t a, unsigned sz)
{
    if (!frn_rbw_init) frn_rbw_setup();
    if (!frn_rbw_bm) return;
    for (unsigned i = 0; i < sz; i++) { uint32_t x = a + i;
        if (x >= frn_rbw_lo && x < frn_rbw_hi) { uint32_t o = x - frn_rbw_lo; frn_rbw_bm[o >> 3] |= 1u << (o & 7); } }
}
static inline void frn_rbw_check(CPUFRNState *e, uint32_t a, unsigned sz, uint32_t v)
{
    if (!frn_rbw_init) frn_rbw_setup();
    if (!frn_rbw_bm) return;
    if (a < frn_rbw_lo || a >= frn_rbw_hi) return;
    uint32_t o = a - frn_rbw_lo;
    if (frn_rbw_bm[o >> 3] & (1u << (o & 7))) return;     /* already written */
    /* mark now so we log each address only once */
    for (unsigned i = 0; i < sz; i++) { uint32_t x = a + i; if (x >= frn_rbw_lo && x < frn_rbw_hi) {
        uint32_t oo = x - frn_rbw_lo; frn_rbw_bm[oo >> 3] |= 1u << (oo & 7); } }
    static int n;
    static long cap = -1;   /* FRN_RBW_MAX: raise the dedup-log cap (default 4000). A flood of
                             * benign reads (e.g. Lua realloc->memcpy over struct padding) can
                             * otherwise burn the cap and MASK a real uninit read later in boot. */
    if (cap < 0) { const char *c = getenv("FRN_RBW_MAX"); cap = c ? atol(c) : 4000; }
    if (n++ < cap)
        fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[rbw] read-before-write 0x%08x (sz%u) = 0x%08x  pc~0x%08x\n", a, sz, v, e->pc);
}

static void frn_rdhist_dump(const char *path, int idx)
{
    if (!frn_rdhist_on || !frn_rdhist) return;
    char fn[512];
    snprintf(fn, sizeof fn, "%s.rdhist.%d", path, idx);
    FILE *f = fopen(fn, "w");
    if (!f) return;
    for (int top = 0; top < 40; top++) {
        uint32_t best = 0, bi = 0;
        for (uint32_t i = 0; i < (1u << 20); i++) {
            if (frn_rdhist[i] > best) { best = frn_rdhist[i]; bi = i; }
        }
        if (best == 0) break;
        fprintf(f, "0x%08x  %u reads\n", bi << 4, best);
        frn_rdhist[bi] = 0;
    }
    fclose(f);
    fprintf(stderr, "[frn] MMIO read histogram %d -> %s\n", idx, fn);
}

static void frn_wrhist_dump(const char *path, int idx)
{
    if (!frn_wrhist_on || !frn_wrhist) return;
    char fn[512];
    snprintf(fn, sizeof fn, "%s.wrhist.%d", path, idx);
    FILE *f = fopen(fn, "w");
    if (!f) return;
    for (int top = 0; top < 40; top++) {
        uint32_t best = 0, bi = 0;
        for (uint32_t i = 0; i < (1u << 20); i++) {
            if (frn_wrhist[i] > best) { best = frn_wrhist[i]; bi = i; }
        }
        if (best == 0) break;
        fprintf(f, "0x%08x  %u writes\n", bi << 12, best);
        frn_wrhist[bi] = 0;
    }
    fclose(f);
    fprintf(stderr, "[frn] write histogram %d -> %s\n", idx, fn);
}

static int frn_snapshot_dead;
static void __attribute__((noinline)) frn_snapshot_slow(CPUFRNState *e)
{
    static const char *path;
    static long counts[8];
    static int n_at, idx, setup;
    static long insns;
    if (!setup) {
        setup = 1;
        path = getenv("FRN_SNAP");
        const char *at = getenv("FRN_SNAP_AT");
        while (at && *at && n_at < 8) {
            char *end; long v = strtol(at, &end, 10);
            if (end == at) break;
            counts[n_at++] = v * 1000000L;
            at = (*end == ',') ? end + 1 : end;
        }
        if (n_at == 0) { counts[n_at++] = 2000L * 1000000L; }
    }
    if (!path || idx >= n_at) {
        frn_snapshot_dead = 1;
        return;
    }
    if (++insns < counts[idx]) {
        return;
    }
    char fn[512];
    uint8_t buf[4096];
    snprintf(fn, sizeof fn, "%s.%d", path, idx);
    FILE *f = fopen(fn, "wb");
    if (f) {
        for (uint32_t a = 0x80000000u; a != 0x84000000u; a += 4096) {
            for (int i = 0; i < 4096; i++) {
                buf[i] = cpu_ldub_data(e, a + i);
            }
            fwrite(buf, 1, 4096, f);
        }
        fclose(f);
        fprintf(stderr, "[frn] SDRAM snapshot %d -> %s (after %ld insns)\n",
                idx, fn, insns);
    }
    /* FRN_SNAP_RANGE=hexstart,hexlen: also dump that range to <path>.range.<idx> (e.g. the
     * display layer buffers near the top of SDRAM, outside the 64 MiB dump above). */
    {
        const char *r = getenv("FRN_SNAP_RANGE");
        if (r) {
            char *end; uint32_t ra = (uint32_t)strtoul(r, &end, 16);
            uint32_t rl = (*end == ',') ? (uint32_t)strtoul(end + 1, NULL, 16) : 0x100000;
            snprintf(fn, sizeof fn, "%s.range.%d", path, idx);
            f = fopen(fn, "wb");
            if (f) {
                for (uint32_t o = 0; o < rl; o++) { uint8_t c = cpu_ldub_data(e, ra + o); fwrite(&c, 1, 1, f); }
                fclose(f);
            }
        }
    }
    /* also dump WRAM (0x6a000000, 1 MiB): TCBs + RTOS lists live here */
    snprintf(fn, sizeof fn, "%s.wram.%d", path, idx);
    f = fopen(fn, "wb");
    if (f) {
        for (uint32_t a = 0x6a000000u; a != 0x6a100000u; a += 4096) {
            for (int i = 0; i < 4096; i++) {
                buf[i] = cpu_ldub_data(e, a + i);
            }
            fwrite(buf, 1, 4096, f);
        }
        fclose(f);
        fprintf(stderr, "[frn] WRAM snapshot %d -> %s\n", idx, fn);
    }
    frn_hist_dump(path, idx);
    /* FRN_HIST_RESET: fully zero the PC histogram after each snapshot dump so the
     * NEXT snapshot's histogram is the delta since this one - isolates what a button
     * press (injected between snapshots) actually causes, instead of boot noise. */
    if (frn_hist_on && frn_hist && getenv("FRN_HIST_RESET"))
        memset(frn_hist, 0, FRN_HIST_SZ * sizeof(uint32_t));
    frn_wrhist_dump(path, idx);
    frn_rdhist_dump(path, idx);
    idx++;
}
static inline __attribute__((always_inline)) void frn_snapshot(CPUFRNState *e)
{
    if (likely(frn_snapshot_dead)) return;
    frn_snapshot_slow(e);
}


/* ---- memory (big-endian via target config) ----
 * Low control regs (<0x50) carry timer/DICR side effects and the timer-count
 * read (0x4A/0x4B), matching fremu's read_u8/write_u8; multi-byte accesses to
 * that window decompose to bytes so the side effects fire. */
/* Read-watchpoint (FRN_RDWATCH=hex): log PC whenever the firmware reads from the
 * 64-byte window at that address. Used to tell whether a code path (e.g. the
 * "Date Adjust" string access) is ever reached. */
static uint32_t frn_rdwatch = 0;
static int frn_rdwatch_init = 0;
static inline void frn_rd_watch(CPUFRNState *e, uint32_t a)
{
    if (!frn_rdwatch_init) {
        frn_rdwatch_init = 1;
        const char *s = getenv("FRN_RDWATCH");
        if (s) frn_rdwatch = (uint32_t)strtoul(s, NULL, 16);
    }
    if (frn_rdwatch) {
        static long len = -1;
        if (len < 0) { const char *l = getenv("FRN_RDWATCH_LEN"); len = l ? strtol(l, NULL, 0) : 64; }
        if (a >= frn_rdwatch && a < frn_rdwatch + len) {
            static int n;
            if (n++ < 200) {
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[rdwatch] read 0x%08x (+0x%lx) from pc~0x%08x\n",
                        a, (long)(a - frn_rdwatch), e->pc);
            }
        }
    }
    /* FRN_RDAT_PC=hex: when the PC is within [pc, pc+0x20), log the distinct
     * addresses this instruction window reads (the word a poll-loop spins on). */
    {
        static int rdat_init = 0; static uint32_t rdat_pc = 0;
        if (!rdat_init) { rdat_init = 1; const char *s = getenv("FRN_RDAT_PC");
            if (s) rdat_pc = (uint32_t)strtoul(s, NULL, 16); }
        if (rdat_pc && e->pc >= rdat_pc && e->pc < rdat_pc + 0x20) {
            static uint32_t seen[32]; static int nseen = 0; int found = 0;
            for (int i = 0; i < nseen; i++) if (seen[i] == a) { found = 1; break; }
            if (!found && nseen < 32) {
                seen[nseen++] = a;
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[rdat] pc 0x%08x reads addr 0x%08x\n", e->pc, a);
            }
        }
    }
}

/* Read-override (FRN_FORCE="addr:val,addr:val,…", up to 8): return val for a
 * read at addr. Lets me force a specific flag (e.g. the date-set bit) to a value
 * to test a gate hypothesis without patching the ROM. Width-agnostic: the value
 * is returned for the covering access. */
/* Execution steering, for exploring code the natural run never reaches.
 *   FRN_STEER=pc[:nth]:t|f[,...]          force the conditional branch at pc taken (t)
 *                                          or fall-through (f); nth (decimal, 1-based)
 *                                          limits it to that execution, else every one.
 *   FRN_STEER_CALL=pc[:nth]:target[,...]  at call @Ri / call:D @Ri at pc, call target
 *                                          (hex) instead of Ri — walks vtable slots.
 * Every steered event is logged "[steer]" so a trace records its counterfactuals. */
#define FRN_STEER_MAX 256
typedef struct { uint32_t pc, nth, val, seen; } FrnSteer;
static FrnSteer frn_steer_br[FRN_STEER_MAX], frn_steer_cl[FRN_STEER_MAX];
static int frn_steer_br_n = -1, frn_steer_cl_n = -1;
static FILE *frn_ft_fp;   /* defined with the FRN_FT tracer below */

/* --- Argument recorder (FRN_ARGS) ---------------------------------------------
 * FRN_ARGS=path: for every called function, classify the argument registers r4-r7
 * at the callee's first instruction (after any call:D delay slot) and count the
 * loads/stores the callee itself makes in [arg, arg+0x400): proof that an argument
 * is a pointer, with the largest field offset used. Frames are a shadow call stack
 * popped when execution reaches a frame's return address; accesses count only while
 * SP is within the frame's stack (a task switch runs on another stack).
 * Each call is filed as natural or steered: steered once any FRN_STEER/FRN_STEER_CALL
 * has overridden the firmware's own choice, since later state is not the firmware's.
 * The summary file is rewritten every FRN_ARGS_EVERY recorded calls (default 1M) and
 * at exit. Line format, one per (function, mode):
 *   <va> <natural|steered> calls=<n> a<i>=<zero>,<small>,<neg>,<rom>,<sdram>,<io>,<other>
 *        :deref=<n>:maxoff=0x<off>:sample=0x<v>   (i = 0..3 for r4..r7)
 *        ret=<r0>,<r1>,<r2>,<r3>  first distinct return addresses (call site = ret-2/-4) */
#define FA_CLS 7
#define FA_MAXOFF 0x400u
#define FA_DEPTH 256
typedef struct {
    uint32_t va, used, calls[2];
    uint32_t cls[2][4][FA_CLS], deref[2][4], maxoff[2][4], sample[2][4];
    uint32_t ret[4];   /* first distinct return addresses: the call sites (ret-2 / ret-4) */
} FaEnt;
typedef struct { uint32_t ret, sp, a[4]; FaEnt *e; int st; } FaFrame;
static int fa_on = -1, frn_steered = 0, fa_sp = 0;
static const char *fa_path;
static FaEnt *fa_tab; static uint32_t fa_cap = 1u << 16, fa_used = 0;
static uint64_t fa_n = 0, fa_every = 1000000;
static uint32_t fa_pending = 0xffffffffu, fa_pending_ret;
static FaFrame fa_stack[FA_DEPTH];
static uint32_t *fa_regs;
/* FRN_ARGS_TRACE=<path>: stream ONE line per call (not a once-per-function sample), so a
 * specific call (e.g. a value that only shows up on the 7th invocation) is recoverable.
 * FRN_ARGS_TRACE_VA=<hex> restricts it to one callee; FRN_ARGS_TRACE_MAX caps the lines. */
static FILE *fa_trace_fp = NULL; static uint32_t fa_trace_va = 0;
static long fa_trace_max = 2000000, fa_trace_n = 0;

static int fa_class(uint32_t v)
{
    if (v == 0) return 0;
    if (v < 0x10000u) return 1;
    if (v >= 0xffff0000u) return 2;
    if (v >= 0x10000000u && v < 0x11000000u) return 3;
    if (v >= 0x80000000u && v < 0x90000000u) return 4;
    if (v >= 0x20000000u && v < 0x80000000u) return 5;
    return 6;
}
static void fa_dump(void)
{
    if (fa_on != 1) return;
    char tmp[600]; snprintf(tmp, sizeof tmp, "%s.tmp", fa_path);
    FILE *f = fopen(tmp, "w"); if (!f) return;
    for (uint32_t i = 0; i < fa_cap; i++) {
        FaEnt *e = &fa_tab[i]; if (!e->used) continue;
        for (int st = 0; st < 2; st++) {
            if (!e->calls[st]) continue;
            fprintf(f, "%08x %s calls=%u", e->va, st ? "steered" : "natural", e->calls[st]);
            for (int a = 0; a < 4; a++) {
                fprintf(f, " a%d=", a);
                for (int c = 0; c < FA_CLS; c++) fprintf(f, c ? ",%u" : "%u", e->cls[st][a][c]);
                fprintf(f, ":deref=%u:maxoff=0x%x:sample=0x%08x",
                        e->deref[st][a], e->maxoff[st][a], e->sample[st][a]);
            }
            fprintf(f, " ret=%08x,%08x,%08x,%08x\n", e->ret[0], e->ret[1], e->ret[2], e->ret[3]);
        }
    }
    fclose(f); rename(tmp, fa_path);
}
static int fa_init(void)
{
    if (fa_on >= 0) return fa_on;
    fa_path = getenv("FRN_ARGS");
    fa_on = (fa_path && fa_path[0]) ? 1 : 0;
    if (fa_on) {
        const char *s = getenv("FRN_ARGS_EVERY"); if (s) fa_every = strtoull(s, NULL, 0);
        const char *tp = getenv("FRN_ARGS_TRACE");
        if (tp && tp[0]) {
            fa_trace_fp = fopen(tp, "w");
            if (fa_trace_fp) setvbuf(fa_trace_fp, NULL, _IONBF, 0);  /* unbuffered: survive SIGTERM (timeout) */
            const char *tv = getenv("FRN_ARGS_TRACE_VA"); if (tv) fa_trace_va = (uint32_t)strtoul(tv, NULL, 16);
            const char *tm = getenv("FRN_ARGS_TRACE_MAX"); if (tm) fa_trace_max = strtol(tm, NULL, 0);
        }
        fa_tab = calloc(fa_cap, sizeof(FaEnt));
        if (!fa_tab) fa_on = 0; else atexit(fa_dump);
    }
    return fa_on;
}
static FaEnt *fa_get(uint32_t va)
{
    if (fa_used * 2 >= fa_cap) return NULL;          /* table full: stop adding */
    uint32_t h = (va >> 1) * 2654435761u;
    for (uint32_t i = 0; i < fa_cap; i++) {
        FaEnt *e = &fa_tab[(h + i) & (fa_cap - 1)];
        if (e->used && e->va == va) return e;
        if (!e->used) { e->used = 1; e->va = va; fa_used++; return e; }
    }
    return NULL;
}
/* do_call: remember the target; the arguments are read when it is reached. */
static inline void fa_call(uint32_t target, uint32_t ret)
{
    if (fa_init() != 1) return;
    fa_pending = target; fa_pending_ret = ret;
}
/* Every instruction, before it executes. */
static void __attribute__((noinline)) fa_step_slow(uint32_t pc, uint32_t *r)
{
    if (fa_on != 1) return;
    fa_regs = r;
    for (int k = fa_sp - 1; k >= 0 && k >= fa_sp - 8; k--)
        if (fa_stack[k].ret == pc) { fa_sp = k; break; }
    if (pc != fa_pending) return;
    fa_pending = 0xffffffffu;
    FaEnt *e = fa_get(pc); if (!e) return;
    int st = frn_steered;
    e->calls[st]++;
    for (int k = 0; k < 4; k++) {
        if (e->ret[k] == fa_pending_ret) break;
        if (!e->ret[k]) { e->ret[k] = fa_pending_ret; break; }
    }
    if (fa_sp == FA_DEPTH) fa_sp = 0;                /* lost track (task switches): restart */
    FaFrame *fr = &fa_stack[fa_sp++];
    fr->ret = fa_pending_ret; fr->sp = r[15]; fr->e = e; fr->st = st;
    for (int a = 0; a < 4; a++) {
        uint32_t v = r[4 + a]; fr->a[a] = v;
        e->cls[st][a][fa_class(v)]++;
        if (fa_class(v) >= 3) e->sample[st][a] = v;
        else if (!e->sample[st][a]) e->sample[st][a] = v;
    }
    if (fa_trace_fp && (fa_trace_va == 0 || pc == fa_trace_va) && fa_trace_n < fa_trace_max) {
        fa_trace_n++;
        fprintf(fa_trace_fp, "%08x ret=%08x a=%08x,%08x,%08x,%08x\n",
                pc, fa_pending_ret, fr->a[0], fr->a[1], fr->a[2], fr->a[3]);
        if ((fa_trace_n & 0x3ff) == 0) fflush(fa_trace_fp);
    }
    if (++fa_n % fa_every == 0) fa_dump();
}
static inline __attribute__((always_inline)) void fa_step(uint32_t pc, uint32_t *r)
{
    if (likely(fa_on != 1)) return;
    fa_step_slow(pc, r);
}

/* Every load/store the firmware makes. */
static inline void fa_mem(uint32_t addr)
{
    if (fa_on != 1 || !fa_sp || !fa_regs) return;
    FaFrame *fr = &fa_stack[fa_sp - 1];
    uint32_t sp = fa_regs[15];
    if (sp > fr->sp || fr->sp - sp > 0x4000u) return;   /* not this frame's stack */
    for (int a = 0; a < 4; a++) {
        uint32_t v = fr->a[a];
        if (fa_class(v) < 3) continue;                   /* small/zero/negative: not a base */
        if (addr >= v && addr - v < FA_MAXOFF) {
            fr->e->deref[fr->st][a]++;
            if (addr - v > fr->e->maxoff[fr->st][a]) fr->e->maxoff[fr->st][a] = addr - v;
        }
    }
}

/* --- Branch-outcome recorder (FRN_BRANCHES) ------------------------------------
 * FRN_BRANCHES=path: per conditional branch PC, how often it was taken and how often
 * it fell through, split natural/steered like FRN_ARGS. One line per (pc, mode):
 *   <pc> <target> <natural|steered> taken=<n> fall=<n>
 * Rewritten every FRN_ARGS_EVERY calls by fa_dump's cadence and at exit. Used to find
 * branch sides the firmware never takes (frontier) without a full FRN_FT trace.   */
typedef struct { uint32_t pc, target, used, n[2][2]; } FbEnt;
static int fb_on = -1; static const char *fb_path;
static FbEnt *fb_tab; static uint32_t fb_cap = 1u << 18, fb_used = 0;
static void fb_dump(void)
{
    if (fb_on != 1) return;
    char tmp[600]; snprintf(tmp, sizeof tmp, "%s.tmp", fb_path);
    FILE *f = fopen(tmp, "w"); if (!f) return;
    for (uint32_t i = 0; i < fb_cap; i++) {
        FbEnt *e = &fb_tab[i]; if (!e->used) continue;
        for (int st = 0; st < 2; st++)
            if (e->n[st][0] || e->n[st][1])
                fprintf(f, "%08x %08x %s taken=%u fall=%u\n", e->pc, e->target,
                        st ? "steered" : "natural", e->n[st][1], e->n[st][0]);
    }
    fclose(f); rename(tmp, fb_path);
}
static void fb_record(uint32_t pc, uint32_t target, int take)
{
    if (!frn_main_active) return;
    if (fb_on < 0) {
        fb_path = getenv("FRN_BRANCHES"); fb_on = (fb_path && fb_path[0]) ? 1 : 0;
        if (fb_on) { fb_tab = calloc(fb_cap, sizeof(FbEnt)); if (!fb_tab) fb_on = 0; else atexit(fb_dump); }
    }
    if (fb_on != 1 || fb_used * 2 >= fb_cap) return;
    uint32_t h = (pc >> 1) * 2654435761u;
    for (uint32_t i = 0; i < fb_cap; i++) {
        FbEnt *e = &fb_tab[(h + i) & (fb_cap - 1)];
        if (!e->used) { e->used = 1; e->pc = pc; e->target = target; fb_used++; }
        if (e->pc == pc) { e->n[frn_steered][take ? 1 : 0]++; break; }
    }
    static uint64_t k; if (++k % 20000000 == 0) fb_dump();
}

/* --- Per-task position recorder (FRN_TASKS) ------------------------------------
 * FRN_TASKS=path: tracks the current task (low 16 bits of the word at 0x6a003758 hold
 * id<<16|prio; we use the id) and, per task, the last PC it executed outside the kernel
 * (0x1000c000-0x10012000) on its own (user, S=1) stack, plus that moment's rp. At exit (and every 50M instructions)
 * writes one line per task: id, instructions run, switches in, last PC, rp — where each
 * task is parked. Kernel addresses: K10D REALOS image layout.                       */
static int ft_on = -1; static const char *ft_path;
static uint32_t ft_last_pc[64], ft_last_rp[64]; static uint64_t ft_ins[64], ft_in[64];
static int ft_cur = -1; static uint64_t ft_n;
static void ft_dump(void)
{
    if (ft_on != 1) return;
    FILE *f = fopen(ft_path, "w"); if (!f) return;
    for (int i = 0; i < 64; i++)
        if (ft_ins[i]) fprintf(f, "task %2d ins=%llu switches_in=%llu last_pc=%08x rp=%08x\n", i,
                               (unsigned long long)ft_ins[i], (unsigned long long)ft_in[i], ft_last_pc[i], ft_last_rp[i]);
    fclose(f);
}
static void __attribute__((noinline)) ft_step_slow(CPUFRNState *env, uint32_t pc)
{
    if (ft_on < 0) { ft_path = getenv("FRN_TASKS"); ft_on = (ft_path && ft_path[0]) ? 1 : 0; if (ft_on) atexit(ft_dump); }
    if (ft_on != 1) return;
    int id = (int)((cpu_ldl_be_data(env, 0x6a003758u) >> 16) & 0x3f);
    if (id != ft_cur) { ft_cur = id; ft_in[id]++; }
    ft_ins[id]++;
    /* Task code runs on the user stack (S=1); interrupt handlers on the system stack. */
    if ((env->sf & 1) && (pc < 0x1000c000u || pc >= 0x10012000u)) { ft_last_pc[id] = pc; ft_last_rp[id] = env->rp; }
    if (++ft_n % 50000000 == 0) ft_dump();
}
static inline __attribute__((always_inline)) void ft_step(CPUFRNState *env, uint32_t pc)
{
    if (likely(ft_on == 0)) return;
    ft_step_slow(env, pc);
}


/* Steer events go into the FRN_FT trace when it is open, so a trace records
 * its own counterfactuals; otherwise to the IRQ-trace stream. */
static FILE *frn_steer_out(void)
{
    return frn_ft_fp ? frn_ft_fp : (frn_tr_out ? frn_tr_out : stderr);
}

static int frn_steer_parse(const char *s, FrnSteer *tab, int is_call)
{
    int n = 0;
    while (s && *s && n < FRN_STEER_MAX) {
        char *e;
        unsigned long pc = strtoul(s, &e, 16);
        if (e == s || *e != ':') break;
        s = e + 1;
        unsigned long nth = 0, val;
        /* optional decimal nth: present iff another ':' follows the next field */
        const char *colon = strchr(s, ':'), *comma = strchr(s, ',');
        if (colon && (!comma || colon < comma)) {
            nth = strtoul(s, &e, 10);
            if (e == s || *e != ':') break;
            s = e + 1;
        }
        if (is_call) {
            val = strtoul(s, &e, 16);
            if (e == s) break;
            s = e;
        } else {
            if (*s != 't' && *s != 'f') break;
            val = (*s == 't');
            s++;
        }
        tab[n].pc = (uint32_t)pc; tab[n].nth = (uint32_t)nth;
        tab[n].val = (uint32_t)val; tab[n].seen = 0;
        n++;
        if (*s != ',') break;
        s++;
    }
    return n;
}

static int frn_steer_lookup(FrnSteer *tab, int n, uint32_t pc, uint32_t *out)
{
    for (int i = 0; i < n; i++) {
        if (tab[i].pc != pc) continue;
        tab[i].seen++;
        if (tab[i].nth == 0 || tab[i].seen == tab[i].nth) { *out = tab[i].val; return 1; }
    }
    return 0;
}

static int frn_steer_branch(uint32_t pc, int natural, int *take)
{
    if (!frn_main_active) return 0;
    if (frn_steer_br_n < 0) frn_steer_br_n = frn_steer_parse(getenv("FRN_STEER"), frn_steer_br, 0);
    uint32_t v;
    if (!frn_steer_br_n || !frn_steer_lookup(frn_steer_br, frn_steer_br_n, pc, &v)) return 0;
    *take = (int)v;
    if ((int)v != (natural != 0)) frn_steered = 1;
    fprintf(frn_steer_out(), "[steer] branch pc=%08x forced=%c natural=%c\n",
            pc, v ? 't' : 'f', natural ? 't' : 'f');
    return 1;
}

static uint32_t frn_steer_call(uint32_t pc, uint32_t natural)
{
    if (!frn_main_active) return natural;
    if (frn_steer_cl_n < 0) frn_steer_cl_n = frn_steer_parse(getenv("FRN_STEER_CALL"), frn_steer_cl, 1);
    uint32_t v;
    if (!frn_steer_cl_n || !frn_steer_lookup(frn_steer_cl, frn_steer_cl_n, pc, &v)) return natural;
    fprintf(frn_steer_out(), "[steer] call pc=%08x forced=%08x natural=%08x\n",
            pc, v, natural);
    if (v != natural) frn_steered = 1;
    return v;
}

#define FRN_FORCE_MAX 8
static uint32_t frn_force_a[FRN_FORCE_MAX], frn_force_v[FRN_FORCE_MAX];
static int frn_force_n = -1;
static int frn_force_lookup(uint32_t a, uint32_t *out)
{
    if (frn_force_n < 0) {
        frn_force_n = 0;
        const char *s = getenv("FRN_FORCE");
        while (s && *s && frn_force_n < FRN_FORCE_MAX) {
            char *e1; unsigned long ad = strtoul(s, &e1, 16);
            if (e1 == s || *e1 != ':') break;
            char *e2; unsigned long va = strtoul(e1 + 1, &e2, 16);
            frn_force_a[frn_force_n] = (uint32_t)ad;
            frn_force_v[frn_force_n] = (uint32_t)va;
            frn_force_n++;
            s = (*e2 == ',') ? e2 + 1 : e2;
        }
    }
    for (int i = 0; i < frn_force_n; i++) {
        if (frn_force_a[i] == a) { *out = frn_force_v[i]; return 1; }
    }
    return 0;
}

/* --- Black-box DSP: CPUCOM SPI/CSIO at 0x5c004040(status)/0x5c004043(data) ----
 * The Cmd:04 handshake is a full-duplex SPI transfer (cpucom_spi_xfer 0x10465958):
 * firmware writes a TX byte to the data reg then reads the simultaneous RX byte;
 * the status reg bit10(0x400)=BUSY is polled until clear. The regs are in the
 * 0x5c block (RAM-backed -> read 0 -> all-zero reply -> validation times out). This
 * models the DSP: never-busy status, and a per-byte response stream. The firmware
 * sends [Cmd][Size][data...] and reads [resp0][InSize][data...]; discover the reply
 * that makes the transfer validate (result 0) empirically via FRN_SPI_REPLY. */
#define SPI_STATUS 0x5c004040u
#define SPI_DATA   0x5c004043u
static uint8_t frn_spi_reply[64]; static int frn_spi_reply_len = -1;
static int frn_spi_pos = 0; static int frn_spi_on = 0;
static int frn_spi_busy = 0;   /* pulses 1 after a start, cleared on next status read */
/* TX capture: the firmware writes [Cmd][OutSize][data...] to SPI_DATA. Record it so
 * the reply can be selected PER-COMMAND (the DSP answers Cmd:01 differently from
 * Cmd:04). frn_spi_tx[0]=Cmd, [1]=OutSize, [2..]=data. Reset on txn start. */
static uint8_t frn_spi_tx[64]; static int frn_spi_txlen = 0;
/* Per-command reply for Cmd:01 (the periodic DSP status poll). The full-duplex RX
 * stream is [ack][in-size][payload...]. The flat default stub returns ack=0x01 then
 * 0xff fill -> in-size reads 0xff -> firmware clamps it to 0 (sentinel) -> empty
 * payload -> the type-1 response handler never gets DSP status -> the poll repeats
 * forever and boot never advances past DSP init. So Cmd:01 MUST get a real in-size
 * (!=0xff) plus that many real payload bytes. Values are handler-defined (RAM vtable,
 * not statically known) -> probe via FRN_SPI_R01 (hex bytes, full RX stream incl. the
 * leading ack + in-size). Default: ack=01, in-size=04, payload a1 a2 a3 a4 (probe). */
static uint8_t frn_spi_r01[64]; static int frn_spi_r01_len = -1;
static uint8_t frn_hs_reqprev = 0, frn_hs_pendack = 0; static int frn_hs_busy[3];  /* 0x50000106 handshake: req edges -> ack pulse */
static void frn_spi_init(void)
{
    if (frn_spi_reply_len >= 0) return;
    frn_spi_reply_len = 0;
    const char *s = getenv("FRN_SPI_REPLY");
    /* The DSP/companion chip is ALWAYS physically present on the camera, so its
     * CPUCOM reply is permanent model behavior — not opt-in. Default ON (opt out
     * with FRN_NO_DSP for A/B testing). FRN_SPI_REPLY still overrides the reply
     * bytes. Without it, default to a single 0x01 ack (the known-good handshake
     * value) so the Cmd:04 transfer returns In Size:5 and POST passes. */
    frn_spi_on = (getenv("FRN_NO_DSP") == NULL);
    while (s && *s && frn_spi_reply_len < 64) {
        while (*s==' '||*s==',') s++;
        if (!*s) break;
        char buf[3]={0}; int n=0; while (n<2 && isxdigit((unsigned char)*s)) buf[n++]=*s++;
        if (!n) break;
        frn_spi_reply[frn_spi_reply_len++] = (uint8_t)strtoul(buf,NULL,16);
    }
    if (frn_spi_reply_len == 0) { frn_spi_reply[0] = 0x01; frn_spi_reply_len = 1; }
    /* Cmd:01 per-command reply (full RX stream): FRN_SPI_R01, else default probe. */
    frn_spi_r01_len = 0;
    const char *s1 = getenv("FRN_SPI_R01");
    while (s1 && *s1 && frn_spi_r01_len < 64) {
        while (*s1==' '||*s1==',') s1++;
        if (!*s1) break;
        char buf[3]={0}; int n=0; while (n<2 && isxdigit((unsigned char)*s1)) buf[n++]=*s1++;
        if (!n) break;
        frn_spi_r01[frn_spi_r01_len++] = (uint8_t)strtoul(buf,NULL,16);
    }
    if (frn_spi_r01_len == 0) {
        static const uint8_t def01[] = { 0x01, 0x04, 0xa1, 0xa2, 0xa3, 0xa4 };
        memcpy(frn_spi_r01, def01, sizeof def01); frn_spi_r01_len = sizeof def01;
    }
}

/* --- Full execution + memory trace (FRN_FT) --------------------------------
 * Windowed by instruction count so volume stays sane. Set:
 *   FRN_FT=path          output file (default stderr)
 *   FRN_FT_FROM=<n> FRN_FT_TO=<n>   log only instructions [from,to] (raw count)
 *   FRN_FT_PC=<hex>      alternative: start logging when PC first reaches this,
 *                        for FRN_FT_WIN instructions (default 200000)
 *   FRN_FT_GO=<path>     alternative: start the FRN_FT_WIN window once this file
 *                        exists (polled every 2^20 instructions), so a trace can be
 *                        armed from outside right before an action: `touch <path>`
 *   FRN_FT_FUNCS=<file>  inside the window, log only entries to the listed PCs
 *                        (lines "0xADDR [name]", e.g. from firmware.map), as
 *                        "<ic> F=0x.. r4=.. r5=.. r6=.. rp=..", and no memory lines
 * Emits one line per instruction: "<ic> PC=0x.. r4=.. r5=.. r13=..", and per
 * memory access within the window: "  R/W sz@0x.. =0x..". This is the full path +
 * RAM/MMIO access log to pinpoint exactly where boot diverges. */
static long     frn_ic = 0;              /* global instruction counter */
/* FRN_CLOCK=calls: emulated TIME counted in function calls instead of instructions.
 * Time is otherwise the instruction count, so a build that needs more instructions for the same work (the
 * recompiled firmware: ~9% more) gets ~9% more timer ticks, heartbeats and engine completions per unit of
 * work -- periodic tasks and interrupts land between different calls than in stock. With the calls clock:
 *   - each call made while a task (not the idle task) runs advances time by K (FRN_CLOCK_K, default 53 =
 *     stock's busy instructions per busy call), except calls to FRN_CLOCK_SKIP targets (one hex address per
 *     line: thunks only one build has -- __trap_* stubs, fcc runtime helpers);
 *   - every instruction of the idle task (current-task variable FRN_INPUT_TASKVAR == 0) advances time by 1
 *     (idle is pure waiting, and the idle loop is the same code in both builds);
 *   - any other instruction advances time by 1/E (FRN_CLOCK_E, default 64), so a call-free polling loop
 *     still sees time move.
 * Every time consumer (reload timers, autotimers, watch counter, image/capture engines, companion CPU or
 * its stub, FRN_INPUT triggers, FRN_FRAMES sampling) runs on this clock. It is the DEFAULT: an instruction
 * clock makes any stock-vs-recompiled comparison diverge on timing alone (the recompiled firmware runs ~9%
 * more instructions for the same work). FRN_CLOCK=insns restores time = instructions (single-build work only). */
static int      frn_clk_mode = -1;       /* 1 calls (default), 0 instructions (FRN_CLOCK=insns) */
static long     frn_clk = 0, frn_clk_owed = 0, frn_clk_ecnt = 0, frn_clk_k = 53, frn_clk_e = 64;
static uint32_t *frn_clk_skip, frn_clk_taskvar = 0x6a003758u;
static int      frn_clk_nskip;
static int frn_clk_cmp(const void *a, const void *b) { uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b; return x < y ? -1 : x > y; }
static void frn_clk_init(void)
{
    const char *m = getenv("FRN_CLOCK");
    if (m && *m && strcmp(m, "calls") && strcmp(m, "insns")) {
        fprintf(stderr, "FRN_CLOCK=%s: expected calls (default) or insns\n", m); exit(2);
    }
    frn_clk_mode = (m && !strcmp(m, "insns")) ? 0 : 1;
    if (frn_clk_mode != 1) return;
    const char *s;
    if ((s = getenv("FRN_CLOCK_K"))) frn_clk_k = strtol(s, NULL, 0);
    if ((s = getenv("FRN_CLOCK_E"))) frn_clk_e = strtol(s, NULL, 0);
    if (frn_clk_e < 1) frn_clk_e = 1;
    if ((s = getenv("FRN_INPUT_TASKVAR"))) frn_clk_taskvar = strtoul(s, NULL, 0);
    if ((s = getenv("FRN_CLOCK_SKIP")) && *s) {
        FILE *f = fopen(s, "r"); char line[64]; int cap = 0;
        if (!f) { perror("FRN_CLOCK_SKIP"); exit(2); }
        while (fgets(line, sizeof line, f)) {
            char *end; unsigned long a = strtoul(line, &end, 16);
            if (end == line) continue;
            if (frn_clk_nskip == cap) { cap = cap ? cap * 2 : 256; frn_clk_skip = g_renew(uint32_t, frn_clk_skip, cap); }
            frn_clk_skip[frn_clk_nskip++] = (uint32_t)a;
        }
        fclose(f);
        qsort(frn_clk_skip, frn_clk_nskip, sizeof(uint32_t), frn_clk_cmp);
    }
    fprintf(stderr, "[clock] calls: K=%ld per call, 1 per idle instruction, 1 per %ld other instructions, %d skipped targets\n",
            frn_clk_k, frn_clk_e, frn_clk_nskip);
}
static inline long frn_now(void) { return frn_clk_mode == 1 ? frn_clk : frn_ic; }
long k10d_main_ic(void) { return frn_ic; }   /* the main CPU's instruction count, for device logs */
/* FRN_INPUT quiet=N: N instructions since a function was called for the FIRST time (any context).
 * A booted / settled firmware only re-runs code it has run before; one bit per halfword of the
 * firmware window records every call target seen. */
#define FRN_NEW_LO 0x10000000u
#define FRN_NEW_HI 0x10c00000u
static uint8_t  frn_new_seen[(FRN_NEW_HI - FRN_NEW_LO) / 16];
static long     frn_last_new_fn;
static inline void frn_new_fn(uint32_t a) {
    if (a < FRN_NEW_LO || a >= FRN_NEW_HI) return;
    uint32_t k = (a - FRN_NEW_LO) >> 1; uint8_t b = 1u << (k & 7);
    if (!(frn_new_seen[k >> 3] & b)) { frn_new_seen[k >> 3] |= b; frn_last_new_fn = frn_now(); } }
static int      frn_ft_on = -1, frn_ft_active = 0;
static long     frn_ft_from = 0, frn_ft_to = 0, frn_ft_win = 200000, frn_ft_pcstart = 0, frn_ft_started = 0;
static int      frn_ft_fullregs = 0;     /* FRN_FT_FULLREGS=1: log all 16 regs per line */
static FILE    *frn_ft_fp = NULL;
static const char *frn_ft_go = NULL;     /* FRN_FT_GO trigger file */
static uint32_t *frn_ft_fn = NULL;       /* FRN_FT_FUNCS: sorted entry PCs */
static int      frn_ft_fn_n = 0;
static int frn_ft_cmp_u32(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return x < y ? -1 : x > y;
}
static void frn_ft_load_funcs(const char *path)
{
    FILE *fp = fopen(path, "r");
    if (!fp) { fprintf(stderr, "[ft] FRN_FT_FUNCS: cannot open %s\n", path); return; }
    char ln[256]; int cap = 0;
    while (fgets(ln, sizeof ln, fp)) {
        if (strncmp(ln, "0x", 2)) continue;
        if (frn_ft_fn_n == cap) { cap = cap ? cap * 2 : 4096; frn_ft_fn = g_renew(uint32_t, frn_ft_fn, cap); }
        frn_ft_fn[frn_ft_fn_n++] = (uint32_t)strtoul(ln, NULL, 16);
    }
    fclose(fp);
    if (frn_ft_fn_n) qsort(frn_ft_fn, frn_ft_fn_n, sizeof *frn_ft_fn, frn_ft_cmp_u32);
    fprintf(stderr, "[ft] FRN_FT_FUNCS: %d entry PCs\n", frn_ft_fn_n);
}
static bool frn_ft_is_func(uint32_t pc)
{
    int lo = 0, hi = frn_ft_fn_n - 1;
    while (lo <= hi) {
        int m = (lo + hi) / 2;
        if (frn_ft_fn[m] == pc) return true;
        if (frn_ft_fn[m] < pc) lo = m + 1; else hi = m - 1;
    }
    return false;
}
/* FRN_CODECHECK=<file>: the candidate's valid indirect-control-transfer targets (function entries +
 * return sites, from scripts/gen_code_targets.py). An indirect call/jmp/ret landing on anything else
 * is a derail — a corrupted function pointer or return address — caught AT the transfer, not after it
 * runs garbage. Off unless set. */
static uint32_t *frn_cc = NULL; static int frn_cc_n = 0, frn_cc_on = -1;
static void frn_cc_load(void)
{
    frn_cc_on = 0;
    const char *p = getenv("FRN_CODECHECK"); if (!p) return;
    FILE *fp = fopen(p, "r"); if (!fp) { fprintf(stderr, "[cc] cannot open %s\n", p); return; }
    char ln[64]; int cap = 0;
    while (fgets(ln, sizeof ln, fp)) { if (strncmp(ln, "0x", 2)) continue;
        if (frn_cc_n == cap) { cap = cap ? cap * 2 : 65536; frn_cc = g_renew(uint32_t, frn_cc, cap); }
        frn_cc[frn_cc_n++] = (uint32_t)strtoul(ln, NULL, 16); }
    fclose(fp);
    if (frn_cc_n) qsort(frn_cc, frn_cc_n, sizeof *frn_cc, frn_ft_cmp_u32);
    frn_cc_on = frn_cc_n > 0;
    fprintf(stderr, "[cc] FRN_CODECHECK: %d valid targets\n", frn_cc_n);
}
static bool frn_cc_ok(uint32_t t)
{
    int lo = 0, hi = frn_cc_n - 1;
    while (lo <= hi) { int m = (lo + hi) / 2;
        if (frn_cc[m] == t) return true;
        if (frn_cc[m] < t) lo = m + 1; else hi = m - 1; }
    return false;
}
/* check one indirect transfer target; halt at the first bad one (single-cycle derail capture) */
static inline void frn_cc_check(CPUFRNState *e, uint32_t target, const char *kind)
{
    if (!frn_main_active) return;
    if (frn_cc_on < 0) frn_cc_load();
    if (!frn_cc_on) return;
    if (!frn_cc_ok(target)) {
        fprintf(stderr, "[cc] DERAIL: %s -> 0x%08x (not a function entry / return site) at pc=0x%08x "
                        "r4=%08x rp=%08x sp=%08x\n", kind, target, e->pc, e->regs[4], e->rp, e->regs[15]);
        fflush(NULL); exit(0);
    }
}
static void frn_ft_init(void)
{
    if (frn_ft_on >= 0) return;
    const char *s = getenv("FRN_FT");
    frn_ft_on = (s != NULL);
    if (!frn_ft_on) return;
    frn_ft_fp = (s[0] && strcmp(s,"1")) ? fopen(s, "w") : NULL;
    if (!frn_ft_fp) frn_ft_fp = stderr;
    const char *a = getenv("FRN_FT_FROM"); if (a) frn_ft_from = strtol(a, NULL, 0);
    const char *b = getenv("FRN_FT_TO");   if (b) frn_ft_to   = strtol(b, NULL, 0);
    const char *p = getenv("FRN_FT_PC");   if (p) frn_ft_pcstart = strtoul(p, NULL, 16);
    const char *w = getenv("FRN_FT_WIN");  if (w) frn_ft_win = strtol(w, NULL, 0);
    const char *f = getenv("FRN_FT_FULLREGS"); if (f) frn_ft_fullregs = 1;
    frn_ft_go = getenv("FRN_FT_GO");
    if (frn_ft_go && !frn_ft_pcstart) frn_ft_pcstart = 1;   /* hold the window until GO (pc 1 never matches) */
    const char *fn = getenv("FRN_FT_FUNCS"); if (fn) frn_ft_load_funcs(fn);
}
/* FRN_UNINIT: flag the first read of SDRAM [0x80000000,0x88000000) never written since power-on
 * — an uninitialized read, i.e. the firmware skipped an init stock performs (or read a garbage
 * pointer). We must not tolerate these: a real init writes before it reads. Compare candidate vs
 * stock: reads stock ALSO makes are expected (benign / DMA filled outside this path); a
 * candidate-only uninit read is the real divergence, pinpointed AT the read (the root), not at the
 * crash it eventually causes. 1 bit per SDRAM byte = 16 MB. Reported once per byte. */
#define FRN_UI_LO 0x80000000u
#define FRN_UI_HI 0x88000000u
static uint8_t *frn_ui_map; static int frn_ui_on = -1;
static inline void frn_ui_init(void){
    if (frn_ui_on >= 0) return;
    frn_ui_on = (getenv("FRN_UNINIT") || getenv("FRN_UNINIT_STACK")) ? 1 : 0;
    if (frn_ui_on) frn_ui_map = calloc((FRN_UI_HI - FRN_UI_LO) / 8, 1);
}
static inline void frn_ui_mark(uint32_t a, int sz){
    if (frn_ui_on <= 0) return;
    for (int i = 0; i < sz; i++){ uint32_t x = a + i;
        if (x >= FRN_UI_LO && x < FRN_UI_HI){ uint32_t o = x - FRN_UI_LO; frn_ui_map[o>>3] |= (uint8_t)(1u << (o & 7)); } }
}
/* FRN_UNINIT_STACK=1 (implies FRN_UNINIT): a stack CANARY. On every RET the memory below the restored sp (the
 * frames just popped) goes back to "never written", so the next frame's reads of slots nobody wrote since it was
 * allocated are reported at the read: a callee reading a stack argument its caller did not store (the d349 dead-
 * stack-arg class), a local read before it is set, a frame struct read past its end. 1 KB below sp per return. */
static int frn_ui_stack = -1;
static inline void frn_ui_pop(CPUFRNState *e){
    if (frn_ui_stack < 0) frn_ui_stack = getenv("FRN_UNINIT_STACK") ? 1 : 0;
    if (frn_ui_stack <= 0 || frn_ui_on <= 0) return;
    uint32_t hi = e->regs[15], lo = hi - 1024;
    if (lo < FRN_UI_LO || hi > FRN_UI_HI) return;
    for (uint32_t x = lo; x < hi; x++){ uint32_t o = x - FRN_UI_LO; frn_ui_map[o>>3] &= (uint8_t)~(1u << (o & 7)); }
}
static inline void frn_ui_check(CPUFRNState *e, uint32_t a, int sz){
    frn_ui_init();
    if (frn_ui_on <= 0) return;
    for (int i = 0; i < sz; i++){ uint32_t x = a + i;
        if (x >= FRN_UI_LO && x < FRN_UI_HI){ uint32_t o = x - FRN_UI_LO;
            if (!(frn_ui_map[o>>3] & (1u << (o & 7)))){
                static long n = 0;
                if (n++ < 500000) fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[uninit] read %d@0x%08x pc=0x%08x rp=0x%08x\n", sz, a, e->pc, e->rp);
                frn_ui_map[o>>3] |= (uint8_t)(1u << (o & 7)); } } }   /* report once */
}

/* FRN_ETRACE=<file>: compact binary EFFECT trace. Instruction-level traces are useless across
 * compilers (stock = Pentax compiler, candidate = fcc), so record only what code DOES:
 * every load + store (all of them, no filtering), every call (target, return address, r4-r7 as
 * seen on ARRIVAL at the target so call:d delay-slot args are included), every return (r4 as seen
 * on arrival at the return address, so ret:d delay-slot results are included), reti, hardware
 * interrupt entry and int #u8. Raw addresses are recorded; the offline differ maps packed code
 * addresses back to original function addresses so stock and candidate runs compare directly.
 * Records (little-endian, byte-packed; first byte = type):
 *   0x01/02/04 LOAD  w=1/2/4  u32 addr u32 val          (9 B)
 *   0x11/12/14 STORE w=1/2/4  u32 addr u32 val          (9 B)
 *   0x20 CALL  u32 target u32 ret u32 r4 r5 r6 r7       (25 B)
 *   0x21 RET   u32 to u32 r4                            (9 B)
 *   0x22 RETI  u32 to                                   (5 B)
 *   0x23 IRQ   u8 vec u32 handler                       (6 B)
 *   0x24 INT   u8 num u32 r12                           (6 B)
 *   0x30 SPPG  u32 sp & ~0x3fff  (emitted when it changes) (5 B)  -- stack page, informational
 *   0x32 TASK  u16 RTOS current-task id (emitted when the kernel's current-task variable
 *              changes; FRN_ETRACE_TASKVAR=addr[:bytes], default 0x6a003758:2 = REALOS
 *              current task id, identified d-current from get_task_state_or_current + the
 *              stock trace: ids 0..39, one store per dispatch; several tasks share a stack
 *              page, so the SPPG record is NOT a task identity)  (3 B)
 *   0x31 ICNT  u64 instruction count (every 2^16 insns, and exactly at every TASK switch)  (9 B)
 *   0x27 FRAME u32 frame number u32 low half of its hash -- with FRN_FRAMES, a new screen was captured
 *              here (k10d_display.c: <dir>/frame_NNNN.ppm)  (9 B)
 *   0x26 HWST  u8 width u32 addr u32 val -- a store made by HARDWARE (DMA, image processor, flash
 *              program/erase, diagnostic poke), not by an instruction: with these the trace's stores
 *              reconstruct RAM exactly  (10 B)
 *   0x28 STKA  u32 sp u32 w0 w1 w2 w3 -- with FRN_ETRACE_STKARGS=1, right after every CALL record: the stack
 *              pointer on arrival at the callee and the four words at [sp], where the caller passed arguments 5-8.
 *              The differ compares only the slots the callee is seen to READ, so callers' locals are not noise.
 *              (A call whose stack arguments differ is otherwise invisible: d349, a dead-stack-arg bug.)  (21 B)
 *   0x25 REGS  u32 r8 r9 r10 r11 -- with FRN_ETRACE_REGS=1, right after every CALL record (on arrival at
 *              the callee) and every RET record (on arrival back at the caller): the callee-saved
 *              registers, so a call that returns with one of them changed is visible  (17 B)
 * Header "ETR1". Instruction-stream immediates (ldi:20/32, fetch) are not loads and are excluded.
 * FRN_ETRACE_MAXINSN=n exits (flushing) after n instructions.
 * FRN_ETRACE_FROM=n records nothing before instruction n: a trace of the window that matters, recorded and
 * decoded in a fraction of the time of a whole run. */
static int      etr_on = -1, etr_nest = 0;
static uint64_t etr_from;   /* FRN_ETRACE_FROM: armed (etr_on == -2) until frn_ic reaches it */
static FILE    *etr_fp;
static uint8_t *etr_buf; static size_t etr_len;
static uint32_t etr_task = 0xffffffffu;
static int      etr_pkind; static uint32_t etr_ptgt, etr_pret;
static long     etr_maxinsn;
static uint32_t etr_tv = 0x6a003758u, etr_tvsz = 2, etr_tvcur = 0xffffffffu;
static int      etr_regs, etr_stka;
static inline uint32_t rd32_raw(CPUFRNState *e, uint32_t a);
#define ETR_CAP (64u << 20)
static void etr_flush(void) { if (etr_fp && etr_len) { fwrite(etr_buf, 1, etr_len, etr_fp); etr_len = 0; } if (etr_fp) fflush(etr_fp); }
static void ar_dump(void);
/* SIG_DFL + raise skips atexit handlers, so write every pending output here */
static void etr_sig(int sig) { etr_flush(); ar_dump(); signal(sig, SIG_DFL); raise(sig); }
static void etr_init(void) {
    const char *f = getenv("FRN_ETRACE");
    etr_on = 0;
    if (!f || !f[0]) return;
    etr_fp = fopen(f, "wb"); if (!etr_fp) { perror("FRN_ETRACE"); return; }
    etr_buf = malloc(ETR_CAP); if (!etr_buf) { fclose(etr_fp); etr_fp = NULL; return; }
    fwrite("ETR1", 1, 4, etr_fp);
    const char *m = getenv("FRN_ETRACE_MAXINSN"); etr_maxinsn = m ? strtol(m, NULL, 0) : 0;
    const char *rg = getenv("FRN_ETRACE_REGS"); etr_regs = rg && rg[0] && rg[0] != '0';
    const char *sk = getenv("FRN_ETRACE_STKARGS"); etr_stka = sk && sk[0] && sk[0] != '0';
    const char *tv = getenv("FRN_ETRACE_TASKVAR");
    if (tv && tv[0]) { char *e2; etr_tv = strtoul(tv, &e2, 0); if (*e2 == ':') etr_tvsz = strtoul(e2 + 1, NULL, 0); }
    atexit(etr_flush); signal(SIGTERM, etr_sig); signal(SIGINT, etr_sig);
    const char *fr = getenv("FRN_ETRACE_FROM"); etr_from = fr ? strtoull(fr, NULL, 0) : 0;
    etr_on = etr_from ? -2 : 1;
}
static inline uint8_t *etr_room(size_t n) { if (etr_len + n > ETR_CAP) { fwrite(etr_buf, 1, etr_len, etr_fp); etr_len = 0; }
    uint8_t *q = etr_buf + etr_len; etr_len += n; return q; }
static inline void etr_u32(uint8_t *q, uint32_t v) { memcpy(q, &v, 4); }
static inline void etr_tsk(CPUFRNState *e) {
    uint32_t t = e->regs[15] & ~0x3fffu;
    if (t != etr_task) { etr_task = t; uint8_t *q = etr_room(5); q[0] = 0x30; etr_u32(q + 1, t); }
}
void frn_etr_frame(int n, uint32_t h) {
    if (etr_on <= 0) return;
    uint8_t *q = etr_room(9); q[0] = 0x27; etr_u32(q + 1, (uint32_t)n); etr_u32(q + 5, h);
}
void frn_etr_hw(int w, uint32_t a, uint32_t v) {
    if (etr_on <= 0) return;
    uint8_t *q = etr_room(10); q[0] = 0x26; q[1] = (uint8_t)w; etr_u32(q + 2, a); etr_u32(q + 6, v);
}
static inline void etr_mem(CPUFRNState *e, int store, int w, uint32_t a, uint32_t v) {
    etr_tsk(e); uint8_t *q = etr_room(9); q[0] = (store ? 0x10 : 0) | w; etr_u32(q + 1, a); etr_u32(q + 5, v);
}
static inline void etr_ev5(CPUFRNState *e, uint8_t t, uint32_t a) { if (!frn_main_active) return; etr_tsk(e); uint8_t *q = etr_room(5); q[0] = t; etr_u32(q + 1, a); }
static inline void etr_ev6(CPUFRNState *e, uint8_t t, uint8_t b, uint32_t a) { if (!frn_main_active) return; etr_tsk(e); uint8_t *q = etr_room(6); q[0] = t; q[1] = b; etr_u32(q + 2, a); }
/* called at the top of every instruction: resolve a pending CALL/RET once control ARRIVES */
static inline void etr_step(CPUFRNState *e) {
    if (etr_pkind && e->pc == etr_ptgt) {
        etr_tsk(e);
        if (etr_pkind == 1) { uint8_t *q = etr_room(25); q[0] = 0x20; etr_u32(q + 1, etr_ptgt); etr_u32(q + 5, etr_pret);
            for (int k = 0; k < 4; k++) etr_u32(q + 9 + 4 * k, e->regs[4 + k]); }
        else { uint8_t *q = etr_room(9); q[0] = 0x21; etr_u32(q + 1, etr_ptgt); etr_u32(q + 5, e->regs[4]); }
        if (etr_regs) { uint8_t *q = etr_room(17); q[0] = 0x25;
            for (int k = 0; k < 4; k++) etr_u32(q + 1 + 4 * k, e->regs[8 + k]); }
        if (etr_stka && etr_pkind == 1) { uint8_t *q = etr_room(21); q[0] = 0x28; etr_u32(q + 1, e->regs[15]);
            for (int k = 0; k < 4; k++) etr_u32(q + 5 + 4 * k, rd32_raw(e, e->regs[15] + 4 * k)); }
        etr_pkind = 0;
    }
    static long etr_lastic = -1;
    if (((uint32_t)frn_ic & 0xffffu) == 0 && frn_ic != etr_lastic) { etr_lastic = frn_ic; uint8_t *q = etr_room(9); q[0] = 0x31; uint64_t c = frn_ic; memcpy(q + 1, &c, 8);
        if (etr_maxinsn && frn_ic >= etr_maxinsn) { etr_flush(); fprintf(stderr, "[etrace] max insns reached\n"); exit(0); } }
}
static inline void etr_pend(int kind, uint32_t tgt, uint32_t ret) { if (etr_on > 0 && frn_main_active) { etr_pkind = kind; etr_ptgt = tgt; etr_pret = ret; } }

/* ---- FRN_ARITY=<file> (with FRN_ETRACE): observed argument arity of every executed function ----
 * Each call frame keeps `pend`: which of r4..r7 still hold the value they had when the frame was
 * entered. Any WRITE of rK clears K in every frame (down to an interrupt barrier); a READ of rK marks K
 * as an argument of every frame where it is still pending -- so a register forwarded untouched into a
 * nested (e.g. virtual) call counts for the forwarder too. Frame stacks are kept per 16K stack page
 * (tasks, system stack); interrupt entry pushes a barrier (ISRs save/restore registers), RETI pops it.
 * At exit:  <va> <arity> <used mask r4..r7> <calls>  per function. */
typedef struct { uint32_t va; uint8_t pend; } ar_frame_t;
#define AR_PAGES 64
#define AR_DEPTH 512
#define AR_HASH (1u << 16)
typedef struct { uint32_t page; int sp; ar_frame_t f[AR_DEPTH]; } ar_stack_t;
static ar_stack_t ar_stk[AR_PAGES];
static struct { uint32_t va; uint8_t used; uint32_t calls; } ar_tab[AR_HASH];
static int ar_on = -1;
static FILE *ar_out;
static void ar_dump(void) {
    if (!ar_out) return;
    for (unsigned i = 0; i < AR_HASH; i++) if (ar_tab[i].va) {
        int a = 0; for (int k = 0; k < 4; k++) if (ar_tab[i].used & (1 << k)) a = k + 1;
        fprintf(ar_out, "%08x %d %x %u\n", ar_tab[i].va, a, ar_tab[i].used, ar_tab[i].calls);
    }
    fclose(ar_out); ar_out = NULL;
}
static void ar_init(void) {
    const char *f = getenv("FRN_ARITY"); ar_on = 0;
    if (!f || !f[0]) return;
    ar_out = fopen(f, "w"); if (!ar_out) { perror("FRN_ARITY"); return; }
    atexit(ar_dump); ar_on = 1;
}
static inline int ar_slot(uint32_t va) {
    uint32_t h = (va * 2654435761u) >> 16;
    for (unsigned n = 0; n < AR_HASH; n++, h = (h + 1) & (AR_HASH - 1))
        if (ar_tab[h].va == va || ar_tab[h].va == 0) { ar_tab[h].va = va; return h; }
    return -1;
}
static inline ar_stack_t *ar_cur(CPUFRNState *e) {
    uint32_t pg = e->regs[15] & ~0x3fffu;
    for (int i = 0; i < AR_PAGES; i++) if (ar_stk[i].page == pg) return &ar_stk[i];
    for (int i = 0; i < AR_PAGES; i++) if (ar_stk[i].page == 0) { ar_stk[i].page = pg; ar_stk[i].sp = 0; return &ar_stk[i]; }
    return NULL;
}
static inline void ar_push(CPUFRNState *e, uint32_t va) {      /* va == 0: interrupt barrier */
    ar_stack_t *s = ar_cur(e); if (!s || s->sp >= AR_DEPTH) return;
    s->f[s->sp].va = va; s->f[s->sp].pend = va ? 0xf : 0; s->sp++;
    if (va) { int h = ar_slot(va); if (h >= 0) ar_tab[h].calls++; }
}
static inline void ar_pop(CPUFRNState *e, int to_barrier) { if (!frn_main_active) return;
    ar_stack_t *s = ar_cur(e); if (!s) return;
    while (s->sp > 0) { uint32_t va = s->f[--s->sp].va; if (!to_barrier || va == 0) break; }
}
static void ar_read(CPUFRNState *e, int k) {
    ar_stack_t *s = ar_cur(e); if (!s) return;
    uint8_t b = 1u << (k - 4);
    for (int i = s->sp - 1; i >= 0 && s->f[i].va; i--) {
        if (!(s->f[i].pend & b)) break;
        int h = ar_slot(s->f[i].va); if (h >= 0) ar_tab[h].used |= b;
    }
}
static void ar_write(CPUFRNState *e, int k) {
    ar_stack_t *s = ar_cur(e); if (!s) return;
    uint8_t b = 1u << (k - 4);
    for (int i = s->sp - 1; i >= 0 && s->f[i].va; i--) s->f[i].pend &= ~b;
}
static inline uint32_t ar_rd(CPUFRNState *e, int k) {
    if (unlikely(ar_on > 0) && frn_main_active && (unsigned)(k - 4) < 4) ar_read(e, k);
    return e->regs[k];
}
static inline void ar_wr(CPUFRNState *e, int k, uint32_t v) {
    if (unlikely(ar_on > 0) && frn_main_active && (unsigned)(k - 4) < 4) ar_write(e, k);
    e->regs[k] = v;
}
#define AR_R(k) ar_rd(env, (k))
#define AR_W(k, v) ar_wr(env, (k), (v))
static inline uint32_t rd8_raw(CPUFRNState *e, uint32_t a);
static inline uint32_t rd16_raw(CPUFRNState *e, uint32_t a);
static inline uint32_t rd32_raw(CPUFRNState *e, uint32_t a);
static inline void wr8_raw(CPUFRNState *e, uint32_t a, uint32_t v);
static inline void wr16_raw(CPUFRNState *e, uint32_t a, uint32_t v);
static inline void wr32_raw(CPUFRNState *e, uint32_t a, uint32_t v);
/* FR data accesses ignore the low address bits below the access size (halfword: bit 0, word: bits
 * 1-0) -- an sth to an odd address writes the aligned halfword. Instruction-stream reads (IFETCH,
 * etr_nest raised: ldi:32's immediate sits at pc+2) are not aligned. */
/* The main flash chip while it is out of read-array mode (command / status / CFI): read through the
 * address space, not the softmmu TLB. Leaving romd mode flushes the TLB only when the CPU next leaves
 * its execution loop (tcg_commit is deferred), and the interpreter can run long before that -- a page
 * read just before an erase then keeps returning the (already erased) backing store instead of the
 * chip's status, so a DQ7 poll sees "done" at once and the erase is aborted by the next command. */
static uint32_t frn_flash_dev_rd(CPUFRNState *e, uint32_t a, int w)
{
    AddressSpace *as = env_cpu(e)->as;
    if (w == 32 && (a & 3)) {
        /* 16-bit flash bus: an ldi:32 immediate at pc+2 with (pc+2)%4==2 must be
         * split into two 16-bit reads, as pflash_cfi02_ops rejects unaligned 32-bit
         * accesses (returning 0) while rom_mode is false (lazy ROMD threshold = 42). */
        uint32_t hi = address_space_lduw_be(as, a, MEMTXATTRS_UNSPECIFIED, NULL);
        uint32_t lo = address_space_lduw_be(as, a + 2, MEMTXATTRS_UNSPECIFIED, NULL);
        return (hi << 16) | lo;
    }
    return w == 8 ? address_space_ldub(as, a, MEMTXATTRS_UNSPECIFIED, NULL)
         : w == 16 ? address_space_lduw_be(as, a, MEMTXATTRS_UNSPECIFIED, NULL)
         : address_space_ldl_be(as, a, MEMTXATTRS_UNSPECIFIED, NULL);
}
#define ETR_RD(W) static inline uint32_t rd##W(CPUFRNState *e, uint32_t a) { \
    if (!etr_nest) a &= ~(uint32_t)(W / 8 - 1); \
    etr_nest++; uint32_t v = unlikely(a - 0x10000000u < 0x00800000u) && e->board_main && !k10d_flash_array_mode() \
        ? frn_flash_dev_rd(e, a, W) : rd##W##_raw(e, a); etr_nest--; \
    if (unlikely(etr_on > 0) && frn_main_active && !etr_nest) etr_mem(e, 0, W / 8, a, v); \
    return v; }
static void etr_taskvar(CPUFRNState *e) {
    uint32_t cur = etr_tvsz == 1 ? cpu_ldub_data(e, etr_tv) : etr_tvsz == 2 ? cpu_lduw_be_data(e, etr_tv)
                                                            : cpu_ldl_be_data(e, etr_tv);
    if (cur == etr_tvcur) return;
    etr_tvcur = cur;
    /* an exact ICNT before every task switch: the periodic one is every 2^16 instructions, too coarse to
     * order two tasks that both run inside one such step -- and the order of tasks is what a wake-up
     * race turns on */
    { uint8_t *qi = etr_room(9); qi[0] = 0x31; uint64_t c = frn_ic; memcpy(qi + 1, &c, 8); }
    uint8_t *q = etr_room(3); q[0] = 0x32; uint16_t c16 = cur; memcpy(q + 1, &c16, 2);
}
#define ETR_WR(W) static inline void wr##W(CPUFRNState *e, uint32_t a, uint32_t v) { \
    if (!etr_nest) a &= ~(uint32_t)(W / 8 - 1); \
    if (unlikely(etr_on > 0) && frn_main_active && !etr_nest) etr_mem(e, 1, W / 8, a, W == 32 ? v : v & ((1u << W) - 1)); \
    etr_nest++; wr##W##_raw(e, a, v); etr_nest--; \
    if (unlikely(etr_on > 0) && frn_main_active && !etr_nest && a < etr_tv + etr_tvsz && a + W / 8 > etr_tv) etr_taskvar(e); }
ETR_RD(8) ETR_RD(16) ETR_RD(32) ETR_WR(8) ETR_WR(16) ETR_WR(32)
/* instruction-stream reads: not effects */
#define IFETCH(expr) ({ etr_nest++; uint32_t _v = (expr); etr_nest--; _v; })
static inline void frn_ft_mem(char kind, uint32_t a, uint32_t v, int sz)
{
    fa_mem(a);
    frn_ui_init();
    if (kind == 'W') frn_ui_mark(a, sz);
    if (!frn_ft_active) return;
    if (kind == 'W') fprintf(frn_ft_fp, "  W%d @0x%08x =0x%08x\n", sz, a, v);
    else             fprintf(frn_ft_fp, "  R%d @0x%08x\n", sz, a);
}
/* --- Reload-timer bank at 0x5c002000-0x5c00203f (4 channels, stride 0x10) --------
 * Semantics come from the firmware's own timer driver (vtable 0x105a05a0; objects
 * at 0x805520b4/8c/64/3c, ctrl ptr at +0x18, count ptr at +0x1c):
 *   +0 ctrl (16-bit): bit0 EN (start/run), bit1 set by every configure (0x1002),
 *     bit2 UF (expired; writing 1 keeps it, writing 0 clears it), bit3 INTE,
 *     bit4 reload/periodic, bit11 prescale (set = /16: 2.0625 MHz, ms units via
 *     n*0x80e-1; clear = 33 MHz, us units via n*0x21-1), bit12 held during load.
 *   +8 count/reload (32-bit).
 * The delay routine FUN_1043c7b8 starts a channel and spins until UF; the timer
 * interrupt (vec56, ISR 0x1043ce50) posts event 0x2c+ch for each channel with
 * INTE|UF set and the ISR rewrites ctrl to clear UF.
 * Time base: instructions. FRN_TMR_IPT = instructions per 33 MHz tick (default 1). */
#define FRN_TMR_BASE 0x5c002000u
#define FRN_TMR_VEC  56
static long frn_tmr_deadline[4];
static uint8_t frn_tmr_run[4], frn_tmr_uf[4];
static long frn_tmr_ipt = -1;
/* Nanoseconds of emulated time (frn_now: the call clock by default, instructions under FRN_CLOCK=insns;
 * 1 unit = FRN_TMR_IPT^-1 ticks of 33 MHz). The main flash chip times erase/program on it (hw/frn/k10d.c),
 * so it runs on the same clock as every other time consumer and runs stay deterministic. */
int64_t frn_clock_ns(void)
{
    if (frn_tmr_ipt < 0) { const char *s = getenv("FRN_TMR_IPT"); frn_tmr_ipt = s ? strtol(s, NULL, 0) : 1;
                           if (frn_tmr_ipt < 1) frn_tmr_ipt = 1; }
    return (int64_t)frn_now() * 1000 / (33 * frn_tmr_ipt);   /* emulated time: the call clock by default */
}
static void __attribute__((noinline)) frn_tmr_poll_slow(CPUFRNState *e, int ch)
{
    if (!frn_tmr_run[ch] || frn_now() < frn_tmr_deadline[ch]) return;
    frn_tmr_uf[ch] = 1;
    uint32_t ctrl = cpu_lduw_be_data(e, FRN_TMR_BASE + ch * 0x10);
    if (ctrl & 0x10) {             /* reload mode: next period */
        uint32_t rl = cpu_ldl_be_data(e, FRN_TMR_BASE + ch * 0x10 + 8);
        long per = ((long)rl + 1) * ((ctrl & 0x800) ? 16 : 1) * frn_tmr_ipt;
        frn_tmr_deadline[ch] += per > 0 ? per : 1;
    } else {
        frn_tmr_run[ch] = 0;
    }
}
static inline __attribute__((always_inline)) void frn_tmr_poll(CPUFRNState *e, int ch)
{
    if (likely(!frn_tmr_run[ch] || frn_now() < frn_tmr_deadline[ch])) return;
    frn_tmr_poll_slow(e, ch);
}

static int frn_tmr_ch(uint32_t a)
{
    return (a >= FRN_TMR_BASE && a < FRN_TMR_BASE + 0x40 && (a & 0xf) == 0) ? (int)((a - FRN_TMR_BASE) >> 4) : -1;
}
/* After the firmware's ctrl write has been stored. */
static void frn_tmr_ctrl_written(CPUFRNState *e, int ch, uint32_t v)
{
    if (frn_tmr_ipt < 0) { const char *s = getenv("FRN_TMR_IPT"); frn_tmr_ipt = s ? strtol(s, NULL, 0) : 1;
                           if (frn_tmr_ipt < 1) frn_tmr_ipt = 1; }
    frn_tmr_poll(e, ch);
    if (!(v & 0x4)) frn_tmr_uf[ch] = 0;
    /* Fujitsu reload timer TMCSR: bit1 CNTE (count enable), bit0 TRG (software trigger, reads 0).
     * The firmware clears UF with a read-modify-write; if TRG read back as 1 that write retriggered
     * the one-shot forever (release sequencer 0x1040fbc8 never finished). FRN_TMR_OLD=1: old rule. */
    static int old = -1; if (old < 0) old = getenv("FRN_TMR_OLD") != NULL;
    if (!old) {
        if (!(v & 0x2)) { frn_tmr_run[ch] = 0; return; }
        if (!(v & 0x1) || (v & 0x1000)) return;
        uint32_t rl = cpu_ldl_be_data(e, FRN_TMR_BASE + ch * 0x10 + 8);
        frn_tmr_deadline[ch] = frn_now() + ((long)rl + 1) * ((v & 0x800) ? 16 : 1) * frn_tmr_ipt;
        frn_tmr_run[ch] = 1;
        cpu_stw_be_data(e, FRN_TMR_BASE + ch * 0x10, v & ~0x1u);   /* TRG is write-only */
        return;
    }
    if (!(v & 0x1)) { frn_tmr_run[ch] = 0; return; }
    if (!frn_tmr_run[ch] && !(v & 0x1000)) {
        uint32_t rl = cpu_ldl_be_data(e, FRN_TMR_BASE + ch * 0x10 + 8);
        frn_tmr_deadline[ch] = frn_now() + ((long)rl + 1) * ((v & 0x800) ? 16 : 1) * frn_tmr_ipt;
        frn_tmr_run[ch] = 1;
    }
}
static uint32_t frn_tmr_ctrl_read(CPUFRNState *e, int ch, uint32_t stored)
{
    frn_tmr_poll(e, ch);
    return (stored & ~0x4u) | (frn_tmr_uf[ch] ? 0x4u : 0);
}
/* vec56 level: any channel with INTE and UF. */
/* always_inline: frn_deliver is inlined into both interpreter loops; left to itself GCC outlines this
 * per-instruction poll once it has two callers. */
/* --- Main-CPU on-chip base timers, channels 0/1 at 0x50/0x58 ------------------------------------------
 * Semantics from the firmware's own driver (base_timer_channel.c; reload_timer_subsys_mgr builds both
 * channels: TMRLR +0, TMR +2, TMCSR +6, services 0x8a/0x8b, IRQs 9/10 = vectors 25/26, ICR 0x449/0x44a):
 * TMCSR bit0 TRG (start, reads 0), bit1 CNTE, bit2 UF (write 0 clears), bit3 INTE, bit4 RELD, bits 11-9
 * the count-clock select.  The driver's own constants give the clock: base_timer_channel_delay_us
 * loads us*0x21-1 with select 0 (33 counts/us = 33 MHz) and delay_ms loads ms*0x407-1 with select
 * 0xa00 (= field 5, 1031 counts/ms = 33 MHz / 32); poll_delay (0x1043c166) starts the channel and spins
 * on UF.  Those are the only two selects the firmware uses; any other is reported once and counted at
 * 33 MHz.  Time base: the same as the 0x5c002000 bank (frn_now, FRN_TMR_IPT). */
static long frn_btm_deadline[2];
static uint8_t frn_btm_run[2], frn_btm_uf[2];
static int frn_btm_ch(uint32_t a) { return (a >= 0x50u && a < 0x60u) ? (int)((a - 0x50u) >> 3) : -1; }
static long frn_btm_div(uint32_t csr)
{
    uint32_t sel = (csr >> 9) & 7;
    if (sel == 0) return 1;
    if (sel == 4) return 16;   /* 33 MHz / 16 = 1.000 ms/tick. Stock boot-block reload timer
                                * 0x100f1c5e (TMCSR sel=4) -- recovery-only, never on the stock
                                * 1.31 normal-boot path. Fujitsu FR60Lite divider is 1<<sel;
                                * without this, 0x100f1c5e(20) ran 16x fast (1.25 ms vs 20 ms). */
    if (sel == 5) return 32;
    static int warned; if (!warned) { warned = 1; fprintf(stderr, "[btm] TMCSR count-clock select %u not used by stock; counting at 33 MHz\n", sel); }
    return 1;
}
static void frn_btm_poll(CPUFRNState *e, int ch)
{
    if (!frn_btm_run[ch] || frn_now() < frn_btm_deadline[ch]) return;
    frn_btm_uf[ch] = 1;
    uint32_t csr = cpu_lduw_be_data(e, 0x56u + ch * 8);
    if (csr & 0x10) {                                   /* RELD: next period from TMRLR */
        long per = ((long)cpu_lduw_be_data(e, 0x50u + ch * 8) + 1) * frn_btm_div(csr) * frn_tmr_ipt;
        frn_btm_deadline[ch] += per > 0 ? per : 1;
    } else frn_btm_run[ch] = 0;
}
/* after the firmware's TMCSR store */
static void frn_btm_csr_written(CPUFRNState *e, int ch, uint32_t v)
{
    if (frn_tmr_ipt < 0) { const char *s = getenv("FRN_TMR_IPT"); frn_tmr_ipt = s ? strtol(s, NULL, 0) : 1;
                           if (frn_tmr_ipt < 1) frn_tmr_ipt = 1; }
    frn_btm_poll(e, ch);
    if (!(v & 0x4)) frn_btm_uf[ch] = 0;
    if (!(v & 0x2)) { frn_btm_run[ch] = 0; }
    else if (v & 0x1) {
        long per = ((long)cpu_lduw_be_data(e, 0x50u + ch * 8) + 1) * frn_btm_div(v) * frn_tmr_ipt;
        frn_btm_deadline[ch] = frn_now() + (per > 0 ? per : 1);
        frn_btm_run[ch] = 1;
    }
    cpu_stw_be_data(e, 0x56u + ch * 8, (v & ~0x5u) | (frn_btm_uf[ch] ? 0x4u : 0));   /* TRG reads 0 */
    k10d_dev_irq_set(ch ? K10D_DEV_IRQ_BTM1 : K10D_DEV_IRQ_BTM0,
                     (frn_btm_run[ch] || frn_btm_uf[ch]) && ((v & 0x8u) != 0));
}
static uint32_t frn_btm_read(CPUFRNState *e, int ch, uint32_t off, uint32_t stored)
{
    frn_btm_poll(e, ch);
    if (off == 6) return (stored & ~0x5u) | (frn_btm_uf[ch] ? 0x4u : 0);
    if (off == 2) {                                     /* TMR: counts left in the current period */
        if (!frn_btm_run[ch]) return stored;
        uint32_t csr = cpu_lduw_be_data(e, 0x56u + ch * 8);
        long left = (frn_btm_deadline[ch] - frn_now()) / (frn_btm_div(csr) * frn_tmr_ipt);
        return left < 0 ? 0 : (uint32_t)(left > 0xffff ? 0xffff : left);
    }
    return stored;
}
static inline __attribute__((always_inline)) int frn_btm_irq(CPUFRNState *e, int ch)
{
    if (likely(!frn_btm_run[ch] && !frn_btm_uf[ch])) return 0;
    frn_btm_poll(e, ch);
    return frn_btm_uf[ch] && (cpu_lduw_be_data(e, 0x56u + ch * 8) & 0x8);
}
static inline __attribute__((always_inline)) int frn_tmr_irq(CPUFRNState *e)
{
    int any = 0;
    for (int ch = 0; ch < 4; ch++) {
        frn_tmr_poll(e, ch);
        /* the timer bank is plain RAM in blk5c (hw/frn/k10d.c): read it directly, as the softmmu load would */
        if (frn_tmr_uf[ch] && ((k10d_host_blk5c ? lduw_be_p(k10d_host_blk5c + (FRN_TMR_BASE - 0x5c000000u) + ch * 0x10)
                                                : cpu_lduw_be_data(e, FRN_TMR_BASE + ch * 0x10)) & 0x8)) any = 1;
    }
    return any;
}

/* FRN_IOCENSUS=file: every I/O address either CPU touches -- main on-chip I/O (< 0x1000) and 0x40000000-0x7fffffff,
 * companion on-chip I/O (< 0x1000) -- with read and write counts, the access widths seen, the first PC of each
 * kind and the number of distinct written low bytes; written as TSV at exit (cpu, address, reads, writes,
 * widths, first-read PC, first-write PC, distinct values) for the peripheral map. */
#define IOC_N 131072
static struct ioc { uint32_t a; uint8_t comp, widths; uint64_t r, w; uint32_t rpc, wpc; uint8_t seen[32]; } *ioc;
static const char *ioc_path;
static void ioc_dump(void)
{
    FILE *f = fopen(ioc_path, "w");
    if (!f) return;
    fprintf(f, "cpu\taddr\treads\twrites\twidths\tfirst_read_pc\tfirst_write_pc\tdistinct_written\n");
    for (int i = 0; i < IOC_N; i++) {
        struct ioc *c = &ioc[i];
        if (!c->r && !c->w) continue;
        int d = 0;
        for (int b = 0; b < 256; b++) d += (c->seen[b >> 3] >> (b & 7)) & 1;
        fprintf(f, "%s\t0x%08x\t%llu\t%llu\t%s%s%s\t0x%08x\t0x%08x\t%d\n", c->comp ? "comp" : "main", c->a,
                (unsigned long long)c->r, (unsigned long long)c->w, c->widths & 1 ? "8," : "", c->widths & 2 ? "16," : "",
                c->widths & 4 ? "32," : "", c->rpc, c->wpc, d);
    }
    fclose(f);
}
static int ioc_on = -1;
static void __attribute__((noinline)) ioc_note_slow(CPUFRNState *e, uint32_t a, int wr, int width, uint32_t v)
{
    int on = ioc_on;
    if (on < 0) { ioc_path = getenv("FRN_IOCENSUS"); on = ioc_on = ioc_path != NULL;
                  if (on) { ioc = calloc(IOC_N, sizeof *ioc); atexit(ioc_dump); } }
    if (!on) return;
    uint8_t comp = !e->board_main;
    if (comp ? a >= 0x1000u : (a >= 0x1000u && (a < 0x40000000u || a >= 0x80000000u))) return;
    uint32_t h = ((a * 2654435761u) ^ comp) >> 15;
    for (int p = 0; p < IOC_N; p++, h = (h + 1) & (IOC_N - 1)) {
        struct ioc *c = &ioc[h];
        if ((c->r || c->w) && (c->a != a || c->comp != comp)) continue;
        c->a = a; c->comp = comp; c->widths |= width == 8 ? 1 : width == 16 ? 2 : 4;
        if (wr) { if (!c->w++) c->wpc = e->pc; c->seen[(v & 0xff) >> 3] |= 1u << (v & 7); }
        else if (!c->r++) c->rpc = e->pc;
        return;
    }
}
static inline __attribute__((always_inline)) void ioc_note(CPUFRNState *e, uint32_t a, int wr, int width, uint32_t v)
{
    if (likely(ioc_on == 0)) return;
    ioc_note_slow(e, a, wr, width, v);
}


/* The companion CPU's plain memory (RAM, flash in read-array mode, extra ROM) through host pointers -- the
 * same bytes cpu_ld*_data would return; everything else (on-chip I/O, the flash in command mode) goes through
 * the address space as before.  Only for !board_main: frn_host maps the MAIN CPU's memory. */
static inline const uint8_t *frn_comp_host(uint32_t a, unsigned n)
{
    if (a - K10D_COMP_RAM_BASE <= K10D_COMP_RAM_SIZE - n) return k10d_comp_ram_host ? k10d_comp_ram_host + (a - K10D_COMP_RAM_BASE) : NULL;
    if (a - K10D_COMP_FLASH_BASE <= K10D_COMP_FLASH_SIZE - n)
        return k10d_comp_flash_host && memory_region_is_romd(k10d_comp_flash_mr) ? k10d_comp_flash_host + (a - K10D_COMP_FLASH_BASE) : NULL;
    if (k10d_comp_xrom_size && a - K10D_COMP_XROM_BASE <= k10d_comp_xrom_size - n) return k10d_comp_xrom_host + (a - K10D_COMP_XROM_BASE);
    return NULL;
}

static inline uint32_t rd8_raw(CPUFRNState *e, uint32_t a)
{
    ioc_note(e, a, 0, 8, 0);
    if (e->board_main) frn_sdram_cpu(a, 0, 1, e->pc);
    if (!e->board_main) { const uint8_t *h = frn_comp_host(a, 1); return h ? h[0] : cpu_ldub_data(e, a); }
    if (a == 0x5c004023u || a == 0x5c004024u) return 0xffu;      /* serial channel 2 RX (idle bus) */
    /* 0x5c004000..0x5c004007 (CSIO ch0 rear LCD panel SPI) is modeled by hw/frn/k10d_lcd.c. */

    frn_ft_mem('R', a, 0, 1);
    frn_ui_check(e, a, 1);
    frn_rd_hist(a);
    frn_rd_watch(e, a);
    { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read8(a, &cv)) return cv & 0xffu; }
    /* Black-box DSP GPIO handshake at 0x50000106: the firmware sets bit 0x40 ("byte
     * ready" req to DSP) and polls bit 0x01 ("DSP ready" ack). Model the DSP acking:
     * bit 0x01 mirrors bit 0x40 (ack follows req), so the per-byte handshake proceeds. */
    /* 0x5c005000..0x5c00500f (Fujitsu I2C + Ricoh R2025S RTC) is modeled by hw/frn/k10d_rtc.c. */
    /* FRN_GPIO107=hex: main-CPU input pins on port 0x50000107, ORed into reads. Bits 0x20 /
     * 0x80 / 0x40 are the active-low inputs the screen manager reports as status items
     * 0x2b / 0x2c / 0x2d (flag objects at screen manager +0x68/+0x6c/+0x70); the port is
     * RAM-backed and reads 0 (= all asserted) without this. Default 0x80: item 0x2c released.
     * With it asserted, every companion status update sends the mode controller to mode 0
     * (rear display off) instead of passing keys to the UI. 0x40 is left asserted (with it
     * released the key messages are not processed). 0x20 is the video-out cable detect, active
     * low (k10d-firmware-c issue #7: item 0x2b -> event 30/230 -> 0x1048fbb6 programs the
     * 0x4004xxxx video block, PAL or NTSC by setting 0xaa); the default leaves it asserted, i.e.
     * the firmware sees a TV cable plugged in -- FRN_GPIO107=a0 is a camera without one.
     * FRN_GPIO107=0 = old behaviour. */
    if (a == 0x50000107u) { static int g = -2;
        if (g == -2) { const char *gv = getenv("FRN_GPIO107"); g = gv ? (int)strtol(gv, NULL, 16) : 0x80; }
        if (g) return cpu_ldub_data(e, a) | (uint32_t)g; }
    if (a == 0x50000106u) { frn_spi_init();
        if (k10d_companion_env) {
            /* FRN_STRAP_BITS / FRN_RECOVERY_STRAPS containing 3: force bit 3 (the companion's P3.0)
             * high -- a test override for the boot block's recovery gate, which samples it at reset,
             * before the companion first drives it (when the main leaves reset after the companion
             * enables it is not known) */
            static int s3 = -1;
            if (s3 < 0) { const char *sb = getenv("FRN_STRAP_BITS");
                if (!sb && getenv("FRN_RECOVERY_STRAPS")) sb = "36";
                s3 = sb && strchr(sb, '3'); }
            return k10d_companion_link_lines(cpu_ldub_data(e, a)) | (s3 ? 0x08u : 0);
        }
        if (frn_spi_on) { uint32_t b = cpu_ldub_data(e, a);
            /* Companion handshake lines (code-derived): the main CPU drives request bits
             * 0x20/0x40/0x80; the companion answers on 0x01/0x02/0x04. A transfer step is
             * req up -> wait ack clear, req down -> wait ack set. Line 0x01 is idle clear with a
             * short busy pulse after request 0x20 falls: the capture task's start-up
             * (0x10506bc0 -> 0x10466f00, no timeout) waits for 0x01 to be clear, and with the
             * old inverse-of-request rule it never was. FRN_HS_OLD=1: the old rule for all lines. */
            static int old = -1; if (old < 0) old = getenv("FRN_HS_OLD") ? 1 : 0;
            if (old) return (b & 0xf8u) | (((~b) >> 5) & 0x07u);
            /* Only line 0x01 changes: busy pulse after request 0x20 falls, idle clear.
             * Lines 0x02/0x04 keep the inverse-of-request rule (boot handshake depends on it). */
            uint32_t ack = ((~b) >> 5) & 0x06u;
            if (frn_hs_busy[0] > 0) { ack |= 0x01; frn_hs_busy[0]--; }
            if (getenv("FRN_HS_DBG")) { static int hn; if (hn++ < 400)
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[hsdbg] rd 0x50000106 stored=0x%02x -> ret 0x%02x (busy=%d) pc~0x%08x\n",
                    b & 0xff, (b & 0xf8u) | ack, frn_hs_busy[0], e->pc); }
            return (b & 0xf8u) | ack; } }
    if (a == SPI_DATA) { frn_spi_init();
        if (frn_spi_on) {
            /* Select the reply by the captured command byte (frn_spi_tx[0]). Cmd:01 is
             * the periodic status poll and needs a real in-size + payload; everything
             * else keeps the flat default (ack 0x01 then 0xff), which the tolerant
             * Cmd:04 POST accepts. */
            uint8_t b;
            uint8_t cmd = (frn_spi_txlen > 0) ? frn_spi_tx[0] : 0xff;
            /* Companion-CPU model (k10d_cpucom.c) unless a legacy probe is configured. */
            static int use_model = -1;
            if (use_model < 0) use_model = k10d_cpucom_enabled() && !getenv("FRN_SPI_INJ")
                                           && !getenv("FRN_SPI_R01") && !getenv("FRN_SPI_REPLY");
            if (k10d_companion_env) {
                b = k10d_companion_link_rx();
            } else if (use_model) {
                b = k10d_cpucom_rx(frn_tr_out ? frn_tr_out : stderr);
            } else if (cmd == 0x01) {
                /* FRN_SPI_INJ=N:hexbytes[;N:hexbytes...] — answer the N-th Cmd:01 poll (1-based)
                 * with this full RX stream instead: a message the DSP originates, routed by its
                 * first byte through the response registry (e.g. 41 09 ... = command 'A'). */
                static int inj_k = -1, txn = 0; static int inj_n[8], inj_len[8]; static uint8_t inj[8][80];
                if (inj_k < 0) {
                    inj_k = 0; const char *q = getenv("FRN_SPI_INJ");
                    while (q && *q && inj_k < 8) {
                        inj_n[inj_k] = (int)strtol(q, (char **)&q, 0); if (*q == ':') q++;
                        inj_len[inj_k] = 0;
                        while (*q && *q != ';' && inj_len[inj_k] < 80) { while (*q == ' ' || *q == ',') q++;
                            char hb[3] = {0}; int k = 0; while (k < 2 && isxdigit((unsigned char)*q)) hb[k++] = *q++;
                            if (!k) break;
                            inj[inj_k][inj_len[inj_k]++] = (uint8_t)strtoul(hb, NULL, 16); }
                        inj_k++; if (*q == ';') q++;
                    }
                }
                if (frn_spi_pos == 0) txn++;
                int hit = -1;
                for (int k = 0; k < inj_k; k++) if (inj_n[k] == txn) hit = k;
                if (hit >= 0) {
                    b = (frn_spi_pos < inj_len[hit]) ? inj[hit][frn_spi_pos] : 0xff;
                    if (frn_spi_pos == 0) fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[spi] injected DSP message on Cmd:01 poll #%d (resp0=0x%02x, %d bytes)\n", txn, inj[hit][0], inj_len[hit]);
                } else
                b = (frn_spi_pos < frn_spi_r01_len) ? frn_spi_r01[frn_spi_pos] : 0xff;
            } else {
                b = (frn_spi_pos < frn_spi_reply_len) ? frn_spi_reply[frn_spi_pos] : 0xff;
            }
            if (getenv("FRN_SPI_LOG")) fprintf(frn_tr_out?frn_tr_out:stderr,
                "[spi] RX byte[%d]=0x%02x (cmd=0x%02x) pc=0x%08x\n", frn_spi_pos, b, cmd, e->pc);
            frn_spi_pos++;
            return b;
        }
    }
    { uint32_t fv; if (frn_force_lookup(a, &fv)) return fv & 0xff; }
    if (a == 0x4A) return (e->tmr_count >> 8) & 0xff;
    if (a == 0x4B) return e->tmr_count & 0xff;
    /* Debug UART status reg at 0x60: bit3 (0x08) = TX buffer ready/empty. The
     * firmware's serial puts() (FUN_103b764c) busy-waits on this before writing
     * the TX data reg 0x61. Unmodeled -> infinite wait. Report TX always ready. */
    if (a == 0x60) return 0x08;
    { uint32_t r = cpu_ldub_data(e, a); frn_rbw_check(e, a, 1, r); return r; }
}
/* Write-watchpoint (FRN_WRWATCH=hex[,FRN_WRWATCH_LEN]): log PC+value on writes
 * into the window — to find the code that populates a struct (e.g. the settings
 * load that reveals the persistent-store interface). */
static uint32_t frn_wrwatch = 0; static long frn_wrwatch_len = 0; static int frn_wrwatch_init = 0;
static inline void frn_wr_watch(CPUFRNState *e, uint32_t a, uint32_t v)
{
    if (!frn_wrwatch_init) {
        frn_wrwatch_init = 1;
        const char *s = getenv("FRN_WRWATCH");
        if (s) frn_wrwatch = (uint32_t)strtoul(s, NULL, 16);
        const char *l = getenv("FRN_WRWATCH_LEN"); frn_wrwatch_len = l ? strtol(l, NULL, 0) : 4;
    }
    if (frn_wrwatch && a >= frn_wrwatch && a < frn_wrwatch + frn_wrwatch_len) {
        static int nzinit = 0, nzonly = 0;
        if (!nzinit) { nzinit = 1; nzonly = getenv("FRN_WRWATCH_NZ") ? 1 : 0; }
        if (nzonly && v == 0) return;
        static int n;
        if (n++ < 2000000) {
            fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[wrwatch] %s write 0x%08x (+0x%lx) = 0x%08x from pc~0x%08x rp 0x%08x ic %llu\n",
                    e->board_main ? "main" : "companion", a, (long)(a - frn_wrwatch), v, e->pc, e->rp,
                    (unsigned long long)e->icount);
            fflush(frn_tr_out ? frn_tr_out : stderr);
        }
    }
    /* FRN_WRVAL=hex: log any store whose VALUE equals this (find where a pointer is bound). */
    {
        static int vinit = 0; static uint32_t wval = 0;
        if (!vinit) { vinit = 1; const char *s = getenv("FRN_WRVAL"); if (s) wval = (uint32_t)strtoul(s, NULL, 16); }
        if (wval && v == wval) {
            static int vn;
            if (vn++ < 2000)
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[wrval] 0x%08x stored to 0x%08x from pc~0x%08x rp 0x%08x\n", v, a, e->pc, e->rp);
        }
    }
    /* FRN_WRAT_PC=hex[,len]: when PC is within [pc, pc+len) (default 0x40), log
     * the distinct addresses this code window WRITES — finds a rasterizer's
     * pixel target. Histograms targets into 0x10000-granular buckets. */
    {
        static int init = 0; static uint32_t wrat_pc = 0; static long wrat_len = 0x40;
        if (!init) { init = 1; const char *s = getenv("FRN_WRAT_PC");
            if (s) { char *e2; wrat_pc = (uint32_t)strtoul(s, &e2, 16);
                     if (e2 && *e2==',') wrat_len = strtol(e2+1, NULL, 0); } }
        if (wrat_pc && e->pc >= wrat_pc && e->pc < wrat_pc + wrat_len) {
            static uint32_t bk[64]; static uint32_t cnt[64]; static int nb = 0;
            uint32_t b = a & 0xffff0000u; int i;
            for (i = 0; i < nb; i++) if (bk[i] == b) { cnt[i]++; break; }
            if (i == nb && nb < 64) { bk[nb] = b; cnt[nb] = 1; nb++;
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                        "[wrat] pc-window writes region 0x%08x (first val 0x%08x from pc 0x%08x)\n",
                        b, v, e->pc); }
        }
    }
}

/* FRN_MMIO_HIST=1: the MAIN CPU's writes to its on-chip I/O and peripheral space 0x40000000-0x7fffffff, and the
 * companion CPU's writes to its on-chip I/O (listed as 0xc0000000 + address), per address: count,
 * distinct low-byte values, last value, PC of the last write -- printed at exit, most-written first. The census of
 * the main CPU's output devices (LED/GPIO registers, display-driver serial, PWM) the emulator doesn't show. */
#define MMIOH_N 65536
static struct { uint32_t a; uint64_t n; uint32_t last, pc; uint8_t seen[32]; } *mmioh;
static void mmioh_dump(void)
{
    if (!mmioh) return;
    int k = 0; static int idx[MMIOH_N];
    for (int i = 0; i < MMIOH_N; i++) if (mmioh[i].n) idx[k++] = i;
    for (int i = 1; i < k; i++) for (int j = i; j > 0 && mmioh[idx[j]].n > mmioh[idx[j - 1]].n; j--) {
        int x = idx[j]; idx[j] = idx[j - 1]; idx[j - 1] = x; }
    fprintf(stderr, "[mmio-hist] %d peripheral addresses written\n", k);
    for (int i = 0; i < k; i++) {
        int s = idx[i], d = 0;
        for (int b = 0; b < 256; b++) d += (mmioh[s].seen[b >> 3] >> (b & 7)) & 1;
        fprintf(stderr, "[mmio-hist] 0x%08x writes %llu distinct %d last 0x%08x pc 0x%08x\n", mmioh[s].a,
                (unsigned long long)mmioh[s].n, d, mmioh[s].last, mmioh[s].pc);
    }
}
static inline void mmioh_note(CPUFRNState *e, uint32_t a, uint32_t v)
{
    static int on = -1;
    if (on < 0) { on = (getenv("FRN_MMIO_HIST") || getenv("FRN_IOLOG_WIN")) ? 1 : 0; if (on) { mmioh = calloc(MMIOH_N, sizeof *mmioh); atexit(mmioh_dump); } }
    if (!on) return;
    {   /* FRN_IOLOG_WIN=start:end (instruction counts): also log each such write inside the window */
        static int w = -1; static uint64_t w0, w1;
        if (w < 0) { const char *s = getenv("FRN_IOLOG_WIN"); w = s && sscanf(s, "%" SCNu64 ":%" SCNu64, &w0, &w1) == 2; }
        if (w && (e->board_main || a < 0x1000u) && (!e->board_main || a < 0x1000u || (a >= 0x40000000u && a < 0x80000000u))) {
            uint64_t n = frn_now();
            if (n >= w0 && n < w1)
                fprintf(stderr, "[iolog] %" PRIu64 " %s 0x%08x <- 0x%08x pc 0x%08x\n", n, e->board_main ? "main" : "comp", a, v, e->pc);
        }
    }
    if (!e->board_main) {                     /* the companion CPU: its on-chip I/O, listed as 0xc000xxxx */
        if (a >= 0x1000u) return;
        a |= 0xc0000000u;
    } else if (a >= 0x1000u && (a < 0x40000000u || a >= 0x80000000u)) return;   /* on-chip I/O + external peripherals */
    uint32_t h = (a * 2654435761u) >> 16;
    for (int p = 0; p < MMIOH_N; p++, h = (h + 1) & (MMIOH_N - 1)) {
        if (mmioh[h].n && mmioh[h].a != a) continue;
        mmioh[h].a = a; mmioh[h].n++; mmioh[h].last = v; mmioh[h].pc = e->pc;
        mmioh[h].seen[(v & 0xff) >> 3] |= 1u << (v & 7);
        return;
    }
}

static inline void wr8_raw(CPUFRNState *e, uint32_t a, uint32_t v)
{
    ioc_note(e, a, 1, 8, v);
    if (e->board_main) frn_sdram_cpu(a, 1, 1, e->pc);
    mmioh_note(e, a, v);
    if (!e->board_main) { frn_wr_watch(e, a, v); cpu_stb_data(e, a, v); return; }
    if ((a == 0x5c004023u || a == 0x5c004024u)) { static int lg = -1, n; if (lg < 0) lg = getenv("FRN_CH2_LOG") ? 1 : 0;
        if (lg && n++ < 400) fprintf(stderr, "[ch2] tx 0x%02x (reg %x) pc~0x%08x\n", v & 0xff, a & 0xff, e->pc); }

    if ((a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) k10d_img_write8(a, v);   /* converter LUT bytes */
    if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
        k10d_img_env = e; k10d_cap_set_mem(k10d_img_ld8, k10d_img_st8);
        k10d_cap_write8(a, v & 0xffu, e->pc, frn_tr_out ? frn_tr_out : stderr);
    }
    frn_ft_mem('W', a, v, 1);
    frn_wr_hist(a);
    frn_wr_watch(e, a, v);
    cpu_stb_data(e, a, v & 0xff); frn_rbw_mark(a, 1);
    if (a == 0x44) {
        e->dicr_pending = v & 1;
    } else if (a >= 0x48 && a <= 0x4F) {
        frn_timer_reg_written(e);
    } else if (a == 0x50000106u) {
        if (k10d_companion_env) {
            k10d_companion_link_main_write(v & 0xff);
        } else {
        /* DSP handshake: a req bit (0x20/0x40/0x80) rising schedules one ack pulse
         * (req>>5) that the next read of this reg will deliver then consume. */
        frn_spi_init();
        if (frn_spi_on) { uint8_t nv = v & 0xff;
            uint8_t rising = (uint8_t)(nv & 0xe0) & (uint8_t)~frn_hs_reqprev;
            uint8_t falling = frn_hs_reqprev & (uint8_t)~(nv & 0xe0);
            frn_hs_pendack |= (uint8_t)((rising >> 5) & 0x07u);
            for (int k = 0; k < 3; k++) {
                if (falling & (0x20 << k)) frn_hs_busy[k] = 4;     /* busy pulse after req falls */
                if (nv & (0x20 << k)) frn_hs_busy[k] = 0;          /* req up: ack clear */
            }
            frn_hs_reqprev = nv & 0xe0; }
        }
    } else if (a == SPI_DATA) {
        /* CPUCOM TX byte: record it so the per-command responder can see which
         * command the firmware is sending. [0]=Cmd, [1]=OutSize, [2..]=data. */
        frn_spi_init();
        if (k10d_companion_env) {
            k10d_companion_link_tx(v & 0xff, e->pc, e->rp, e->icount);
        } else if (frn_spi_on && frn_spi_txlen < (int)sizeof frn_spi_tx) {
            frn_spi_tx[frn_spi_txlen++] = v & 0xff;
            k10d_cpucom_tx(v & 0xff);
            if (getenv("FRN_SPI_LOG")) fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[spi] TX byte[%d]=0x%02x pc=0x%08x\n", frn_spi_txlen - 1, v & 0xff, e->pc);
        }
    } else if (a == 0x61) {
        /* Debug UART TX data reg: capture the firmware's serial output so boot
         * progress / debug banners are visible. Gated by FRN_UART (default on). */
        static int uinit = -1; if (uinit < 0) uinit = getenv("FRN_UART_OFF") ? 0 : 1;
        if (uinit) { fputc(v & 0xff, frn_tr_out ? frn_tr_out : stderr);
                     fflush(frn_tr_out ? frn_tr_out : stderr); }
    }
}
static inline uint32_t rd16_raw(CPUFRNState *e, uint32_t a)
{
    ioc_note(e, a, 0, 16, 0);
    if (e->board_main) frn_sdram_cpu(a, 0, 2, e->pc);
    if (!e->board_main) { const uint8_t *h = frn_comp_host(a, 2); return h ? (uint32_t)(h[0] << 8 | h[1]) : cpu_lduw_be_data(e, a); }
    /* Serial channel 2 at 0x5c004020 (same layout as the companion link at 0x5c004040:
     * +0 control/status, bit 0x100 start, bit 0x800 transfer done; data +3). The capture
     * task's start-up (0x1041dc02 -> 0x104115ec) talks to a device on it and busy-waits on
     * bit 0x800 with no timeout. Model: transfers complete at once (device not identified;
     * received bytes read 0xff). FRN_CH2_LOG=1 logs the bytes sent. */
    if (a == 0x5c004020u) return cpu_lduw_be_data(e, a) | 0x0800u;
    /* 0x5c004000..0x5c004007 (CSIO ch0 rear LCD panel SPI) is modeled by hw/frn/k10d_lcd.c. */

    if (a < 0x50) return (rd8(e, a) << 8) | rd8(e, a + 1);
    frn_ft_mem('R', a, 0, 2);
    frn_ui_check(e, a, 2);
    frn_rd_hist(a); frn_rd_watch(e, a);
    { uint32_t fv; if (frn_force_lookup(a, &fv)) return fv & 0xffff; }
    { uint32_t iv; if (k10d_img_read16(a, &iv)) return iv & 0xffff; }   /* image-processor model */
    { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read16(a, &cv)) return cv & 0xffff; }
    { int ch = frn_tmr_ch(a); if (ch >= 0) {
        uint32_t r = frn_tmr_ctrl_read(e, ch, cpu_lduw_be_data(e, a));
        if (frn_ft_active) fprintf(frn_ft_fp, "  R2 @0x%08x =0x%08x\n", a, r);
        return r; } }
    if (a == SPI_STATUS) { frn_spi_init();
        uint32_t r = cpu_lduw_be_data(e, a);
        if (k10d_companion_env) return (r & ~0x0400u) | (k10d_companion_link_busy() ? 0x0400u : 0);   /* BUSY until the companion clocks */
        if (frn_spi_on) r &= ~0x0400u;   /* black-box DSP: transfer completes instantly (busy clear) */
        /* Hold BUSY for N status reads after each start (FRN_SPI_BUSY=N, default 20;
         * 0 = instant completion). Real transfers take time; while BUSY the firmware
         * polls its 50 ms timeout timer (FUN_10466234 -> timer channel 0). */
        { static int hold = -1; if (hold < 0) { const char *h = getenv("FRN_SPI_BUSY"); hold = h ? atoi(h) : 20; }
          if (frn_spi_on && hold > 0 && frn_spi_busy > 0) {
              if (frn_spi_busy++ <= hold) r |= 0x0400u; else frn_spi_busy = 0; } }
        return r; }
    { int bc = frn_btm_ch(a); if (bc >= 0) return frn_btm_read(e, bc, a & 7, cpu_lduw_be_data(e, a)); }
    { uint32_t r = frn_ld16(e, a); frn_rbw_check(e, a, 2, r); return r; }
}
static inline uint32_t rd32_raw(CPUFRNState *e, uint32_t a)
{
    ioc_note(e, a, 0, 32, 0);
    if (e->board_main) frn_sdram_cpu(a, 0, 4, e->pc);
    if (!e->board_main) { const uint8_t *h = frn_comp_host(a, 4); return h ? ((uint32_t)h[0] << 24 | h[1] << 16 | h[2] << 8 | h[3]) : cpu_ldl_be_data(e, a); }
    if (a < 0x50) return (rd8(e, a) << 24) | (rd8(e, a + 1) << 16)
                       | (rd8(e, a + 2) << 8) | rd8(e, a + 3);
    fa_mem(a);
    frn_ui_check(e, a, 4);
    frn_rd_hist(a); frn_rd_watch(e, a);
    { uint32_t iv; if (k10d_img_read32(a, &iv)) return iv; }   /* image-processor model */
    { uint32_t cv; if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_read32(a, &cv)) return cv; }
    { uint32_t fv; if (frn_force_lookup(a, &fv)) {
        if (frn_ft_active) fprintf(frn_ft_fp, "  R4 @0x%08x =0x%08x\n", a, fv);
        return fv; } }
    { uint32_t r = frn_ld32(e, a); frn_rbw_check(e, a, 4, r);
      if (frn_ft_active) fprintf(frn_ft_fp, "  R4 @0x%08x =0x%08x\n", a, r);
      return r; }
}
/* DMA channel at 0xd60 (the SD driver's block mover, class vtable 0x105c1218, start
 * 0x104e6920): +0 config (0x813), +2 status (bit 15 busy, bit 8 done, 0x800/0x1000
 * error), +4 control (bit 15 start), +8 source, +0xc destination, +0x18 byte count.
 * The SD read path copies from the host's buffer port 0x67000020 (fixed address) into
 * memory. Model: the copy happens at once in 32-bit units through the normal memory
 * path (so device models see the port accesses); an address inside 0x67000000-0x67000fff
 * is held fixed, others increment; then status = done. */
/* Pending SD-port DMA that was armed before its command (see frn_dma_d60_start):
 * 0 = none, 1 = read (src = port), 2 = write (dst = port). */
static int frn_dma_pending;
static uint32_t frn_dma_p_src, frn_dma_p_dst, frn_dma_p_n;

static void frn_dma_d60_xfer(CPUFRNState *e, uint32_t src, uint32_t dst, uint32_t n)
{
    int sfix = (src >> 12) == 0x67000, dfix = (dst >> 12) == 0x67000;
    static int lg = -1; if (lg < 0) lg = getenv("FRN_DMA_LOG") ? 1 : 0;
    if (lg) fprintf(stderr, "[dma d60] 0x%08x -> 0x%08x  %u bytes\n", src, dst, n);
    { static int pc = -1; if (pc < 0) pc = getenv("FRN_DMA_PC") ? 1 : 0;
      if (pc) { fprintf(stderr, "[dma d60]   pc 0x%08x rp 0x%08x stack:", e->pc, e->rp);
          for (int k = 0; k < 160; k++) {
              uint32_t sv = cpu_ldl_be_data(e, e->regs[15] + k*4);
              if (sv >= 0x10000000u && sv < 0x11000000u) fprintf(stderr, " 0x%08x", sv);
          }
          fprintf(stderr, "\n"); } }
    if (n > 0x1000000) n = 0;
    for (uint32_t i = 0; i < n; i += 4) {      /* the DMA's own reads/writes: hardware, not the running task */
        uint32_t da = dfix ? dst : dst + i;
        etr_nest++; frn_hw_xfer++; uint32_t v = rd32(e, sfix ? src : src + i); wr32(e, da, v); frn_hw_xfer--; etr_nest--;
        frn_etr_hw(4, da, v);
    }
    cpu_stw_be_data(e, 0xd62, 0x0100); frn_etr_hw(2, 0xd62, 0x0100);
}

/* Run a DMA that was deferred until the card was positioned by its command. Called from the
 * SDHC command path (hw/frn/k10d.c): flush_read after a CMD17/18, flush_write after a
 * CMD24/25. No-op unless a pending DMA of the matching direction is held. */
static void frn_dma_run_pending(CPUFRNState *e)
{
    int dir = frn_dma_pending;
    frn_dma_pending = 0;
    if (dir == 1) k10d_sd_clear_read_fresh(); else if (dir == 2) k10d_sd_clear_write_fresh();
    frn_dma_d60_xfer(e, frn_dma_p_src, frn_dma_p_dst, frn_dma_p_n);
}
void frn_dma_d60_flush_read(CPUFRNState *e)  { if (frn_dma_pending == 1) frn_dma_run_pending(e); }
void frn_dma_d60_flush_write(CPUFRNState *e) { if (frn_dma_pending == 2) frn_dma_run_pending(e); }

static void frn_dma_d60_start(CPUFRNState *e)
{
    uint32_t src = cpu_ldl_be_data(e, 0xd68), dst = cpu_ldl_be_data(e, 0xd6c), n = cpu_ldl_be_data(e, 0xd78);
    int sfix = (src >> 12) == 0x67000, dfix = (dst >> 12) == 0x67000;
    /* A still-pending deferred DMA when a new one is armed is flushed first, against the
     * current card state, as a safety net. */
    if (frn_dma_pending) frn_dma_run_pending(e);
    cpu_stw_be_data(e, 0xd64, cpu_lduw_be_data(e, 0xd64) & 0x7fff);
    /* A port DMA must transfer the data of the SD command that positions the card. The
     * multi-block / RMW transfer engines ARM the DMA before issuing their command
     * (process_sdhc_transfer_request 0x10449658; write_two_blocks_via_vtable 0x1053e0b0), so
     * running it now would hit the PREVIOUS command's stale card position - for a read it
     * copies stale data, for a write it is dropped (no active write command). The single-block
     * paths issue the command FIRST. Distinguish by whether a command of this direction is
     * already outstanding (read_cmd_fresh / write_cmd_fresh): run now if so, else defer until
     * the following command positions the card (frn_dma_d60_flush_read / _write). */
    if (sfix) {
        cpu_stw_be_data(e, 0xd62, 0x0100);
        if (k10d_sd_read_cmd_fresh()) { k10d_sd_clear_read_fresh(); frn_dma_d60_xfer(e, src, dst, n); }
        else { frn_dma_pending = 1; frn_dma_p_src = src; frn_dma_p_dst = dst; frn_dma_p_n = n; }
        return;
    }
    if (dfix) {
        cpu_stw_be_data(e, 0xd62, 0x0100);
        if (k10d_sd_write_cmd_fresh()) { k10d_sd_clear_write_fresh(); frn_dma_d60_xfer(e, src, dst, n); }
        else { frn_dma_pending = 2; frn_dma_p_src = src; frn_dma_p_dst = dst; frn_dma_p_n = n; }
        return;
    }
    frn_dma_d60_xfer(e, src, dst, n);
}
/* DMA channels 0-2 (0xd00/0xd20/0xd40; channel 3 at 0xd60 is the SD block mover above).
 * dma_ctrl_subsys_mgr builds all four from one driver (dma_channel_driver.c): +0 ctrl0, +2 status
 * (bit 15 busy, bit 8 done; dma_channel_ack_status keeps only bit 7), +4 ctrl1 (bits 2-0 dst width,
 * bit 3 dst increment, bits 7-5 src width, bit 8 src increment, bit 14 interrupt enable, bit 15
 * start), +8 source, +0xc destination, +0x18 byte count.  Width 0/1/2 = 8/16/32-bit, 5 = 32-byte
 * bursts (dma_channel_start_async picks it for 32-byte-aligned copies; moved here as words).
 * Stock starts these channels only from dma_channel_run_sync (polls busy, then tests done) - the
 * service-menu memory test uses channel 0 (svc 0x9c) - and never sets bit 14; the interrupt
 * (vectors 58-60, ICR 0x46a-0x46c, level while done and enabled) is modelled for completeness. */
static uint8_t frn_gdma_irq_en;   /* bit ch: interrupt enabled on the last start */
static void frn_gdma_start(CPUFRNState *e, int ch, uint32_t c1)
{
    uint32_t b = 0xd00u + ch * 0x20u;
    uint32_t src = cpu_ldl_be_data(e, b + 8), dst = cpu_ldl_be_data(e, b + 0xc), n = cpu_ldl_be_data(e, b + 0x18);
    uint32_t sw = (c1 >> 5) & 7, dw = c1 & 7;
    int sinc = (c1 >> 8) & 1, dinc = (c1 >> 3) & 1;
    static int lg = -1; if (lg < 0) lg = getenv("FRN_DMA_LOG") ? 1 : 0;
    uint32_t es = (sw == 0 || dw == 0) ? 1 : (sw == 1 || dw == 1) ? 2 : 4;
    if ((sw > 2 && sw != 5) || (dw > 2 && dw != 5) || sw != dw) {
        static int warned; if (!warned) { warned = 1; fprintf(stderr, "[dma] ch%d ctrl1 0x%04x: width src %u dst %u not used by stock; copying in %u-byte units\n", ch, c1, sw, dw, es); }
    }
    if (lg) fprintf(stderr, "[dma ch%d] 0x%08x%s -> 0x%08x%s  %u bytes  unit %u%s\n", ch, src, sinc ? "+" : "",
                    dst, dinc ? "+" : "", n, es, (c1 & 0x4000) ? "  irq" : "");
    if (n > 0x1000000) n = 0;
    for (uint32_t i = 0; i + es <= n; i += es) {   /* the DMA's own reads/writes: hardware, not the running task */
        uint32_t sa = sinc ? src + i : src, da = dinc ? dst + i : dst, v;
        etr_nest++;
        frn_hw_xfer++;
        if (es == 4)      { v = rd32(e, sa); wr32(e, da, v); }
        else if (es == 2) { v = rd16(e, sa); wr16(e, da, v); }
        else              { v = rd8(e, sa);  wr8(e, da, v); }
        frn_hw_xfer--;
        etr_nest--;
        frn_etr_hw(es, da, v);
    }
    cpu_stw_be_data(e, b + 4, c1 & 0x7fff);        /* start bit reads back clear once the transfer is over */
    cpu_stw_be_data(e, b + 2, (cpu_lduw_be_data(e, b + 2) & 0x0080) | 0x0100); frn_etr_hw(2, b + 2, 0x0100);
    if (c1 & 0x4000) frn_gdma_irq_en |= 1u << ch; else frn_gdma_irq_en &= ~(1u << ch);
    k10d_dev_irq_set(K10D_DEV_IRQ_GDMA, frn_gdma_irq_en != 0);
}
static inline int frn_gdma_irq(CPUFRNState *e, int ch)
{
    if (likely(!(frn_gdma_irq_en & (1u << ch)))) return 0;
    uint32_t b = 0xd00u + ch * 0x20u;
    if ((cpu_lduw_be_data(e, b + 2) & 0x0100) && (cpu_lduw_be_data(e, b + 4) & 0x4000)) return 1;
    frn_gdma_irq_en &= ~(1u << ch);                /* acked or disabled: line drops */
    k10d_dev_irq_set(K10D_DEV_IRQ_GDMA, frn_gdma_irq_en != 0);
    return 0;
}
static inline void wr16_raw(CPUFRNState *e, uint32_t a, uint32_t v)
{
    ioc_note(e, a, 1, 16, v);
    if (e->board_main) frn_sdram_cpu(a, 1, 2, e->pc);
    mmioh_note(e, a, v);
    if (unlikely(a - 0x10000000u < 0x00800000u) && e->board_main) {     /* FRN_FLASH_WRLOG: main flash writes */
        static int fl = -1; if (fl < 0) fl = getenv("FRN_FLASH_WRLOG") ? 1 : 0;
        if (fl) fprintf(stderr, "[flashwr] 0x%06x = 0x%04x pc 0x%08x ic %llu\n", a - 0x10000000u, v & 0xffff, e->pc,
                        (unsigned long long)e->icount);
    }
    if (!e->board_main) { frn_wr_watch(e, a, v); cpu_stw_be_data(e, a, v); return; }
    if (a < 0x50) { wr8(e, a, v >> 8); wr8(e, a + 1, v); return; }
    frn_ft_mem('W', a, v, 2);
    frn_wr_hist(a); frn_wr_watch(e, a, v);
    cpu_stw_be_data(e, a, v & 0xffff); frn_rbw_mark(a, 2);
    if (a == 0xd64 && (v & 0x8000)) frn_dma_d60_start(e);
    else if ((a == 0xd04 || a == 0xd24 || a == 0xd44) && (v & 0x8000)) frn_gdma_start(e, (int)((a - 0xd04) >> 5), v & 0xffff);
    if ((a & 0xffff0000u) == 0x40060000u || (a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) {   /* image-processor model */
        k10d_img_env = e; k10d_img_set_store(k10d_img_st8); k10d_img_set_load(k10d_img_ld8);
        k10d_img_write16(a, v & 0xffff, frn_tr_out ? frn_tr_out : stderr, k10d_img_ram16, k10d_img_ram32);
    } else if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
        k10d_img_env = e; k10d_cap_set_mem(k10d_img_ld8, k10d_img_st8);
        k10d_cap_write16(a, v & 0xffff, e->pc, frn_tr_out ? frn_tr_out : stderr);
    }
    { int ch = frn_tmr_ch(a); if (ch >= 0) frn_tmr_ctrl_written(e, ch, v & 0xffff); }
    { int bc = frn_btm_ch(a); if (bc >= 0 && (a & 7) == 6) frn_btm_csr_written(e, bc, v & 0xffff); }
    /* CPUCOM SPI black-box: status write with config bit 0x200 = a new transaction
     * is being set up -> reset the per-byte response position. */
    if (a == SPI_STATUS) { frn_spi_init(); if (frn_spi_on) {
        if (v & 0x200) { if (getenv("FRN_SPI_LOG")) fprintf(frn_tr_out?frn_tr_out:stderr,
                "[spi] txn start (status<-0x%04x) reset pos\n", v & 0xffff);
            frn_spi_pos = 0; frn_spi_txlen = 0;
            if (k10d_companion_env) k10d_companion_link_txn_start();
            else k10d_cpucom_txn_start(frn_tr_out ? frn_tr_out : stderr); }
        if (v & 0x100) {
            if (k10d_companion_env) k10d_companion_link_clock();
            else frn_spi_busy = 1;   /* bit8 start -> transfer in progress */
        }
    } }
}
uint64_t frn_lcd_writes;      /* debug: count of LCD-reg writes */
uint32_t frn_lcd_scanout;     /* debug: scanout base once programmed */
static inline void wr32_raw(CPUFRNState *e, uint32_t a, uint32_t v)
{
    ioc_note(e, a, 1, 32, v);
    if (e->board_main) frn_sdram_cpu(a, 1, 4, e->pc);
    mmioh_note(e, a, v);
    if (!e->board_main) { frn_wr_watch(e, a, v); cpu_stl_be_data(e, a, v); return; }
    /* the main flash chip (hw/frn/k10d.c) has a 16-bit bus: a word store is two bus cycles */
    if (a - 0x10000000u < 0x00800000u) { wr16_raw(e, a, v >> 16); wr16_raw(e, a + 2, v & 0xffff); return; }
    if (a < 0x50) { wr8(e, a, v >> 24); wr8(e, a + 1, v >> 16);
                    wr8(e, a + 2, v >> 8); wr8(e, a + 3, v); return; }
    frn_ft_mem('W', a, v, 4);
    frn_wr_hist(a); frn_wr_watch(e, a, v);
    if ((a & 0xffff0000u) == 0x40060000u || (a - 0x40020000u) < 0x2000u || (a - 0x400f0000u) < 0x2000u) {   /* image-processor model: two halfwords */
        k10d_img_env = e; k10d_img_set_store(k10d_img_st8); k10d_img_set_load(k10d_img_ld8);
        k10d_img_write16(a, v >> 16, frn_tr_out ? frn_tr_out : stderr, k10d_img_ram16, k10d_img_ram32);
        k10d_img_write16(a + 2, v & 0xffff, frn_tr_out ? frn_tr_out : stderr, k10d_img_ram16, k10d_img_ram32);
    } else if (((a >> 20) == 0x400u || (a >> 20) == 0x401u) && k10d_cap_enabled()) {
        k10d_img_env = e; k10d_cap_set_mem(k10d_img_ld8, k10d_img_st8);
        k10d_cap_write32(a, v, e->pc, frn_tr_out ? frn_tr_out : stderr);
    }
    if (a >= 0x40100000 && a < 0x40101000) {
        frn_lcd_writes++;
        if (a == 0x40100800 && v && !frn_lcd_scanout) {
            frn_lcd_scanout = v;
            fprintf(stderr, "[LCD] *** scanout base programmed: 0x40100800 <- %08x (lcd_writes=%llu) ***\n",
                    v, (unsigned long long)frn_lcd_writes);
        }
    }
    cpu_stl_be_data(e, a, v); frn_rbw_mark(a, 4);
}

/* ---- arithmetic helpers (match fremu free helpers) ---- */
static inline int32_t  s32(uint32_t v) { return (int32_t)v; }
static inline int carry32(uint32_t a, uint32_t b)  { return ((uint64_t)a + (uint64_t)b) > M32; }
static inline int scarry32(uint32_t a, uint32_t b) { int64_t r = (int64_t)s32(a) + (int64_t)s32(b); return r < -2147483648LL || r > 2147483647LL; }
static inline int sborrow32(uint32_t a, uint32_t b){ int64_t r = (int64_t)s32(a) - (int64_t)s32(b); return r < -2147483648LL || r > 2147483647LL; }
static inline uint32_t sx8(uint32_t v)  { v &= 0xff; return (v & 0x80) ? v - 0x100 : v; }
static inline uint32_t sext(uint32_t v, int bits) {
    uint32_t m = (bits == 32) ? M32 : ((1u << bits) - 1);
    v &= m;
    if (v & (1u << (bits - 1))) { v |= ~m; }
    return v;
}

static inline void resflags(CPUFRNState *e, uint64_t res, int width) {
    uint64_t m = (width >= 64) ? ~0ULL : ((1ULL << width) - 1);
    e->cc_n = (res >> (width - 1)) & 1;
    e->cc_z = (res & m) == 0;
}

static uint32_t lsr_op(CPUFRNState *e, uint32_t val, int sh) {
    uint32_t mask = (sh == 0) ? 0 : (1u << (sh - 1));
    e->cc_c = (mask & val) != 0;
    uint32_t res = (sh >= 32) ? 0 : (val >> sh);
    resflags(e, res, 32); return res;
}
static uint32_t asr_op(CPUFRNState *e, uint32_t val, int sh) {
    uint32_t mask = (sh == 0) ? 0 : (1u << (sh - 1));
    e->cc_c = (mask & val) != 0;
    uint32_t res = (uint32_t)(s32(val) >> (sh >= 32 ? 31 : sh));
    resflags(e, res, 32); return res;
}
static uint32_t addc_op(CPUFRNState *e, uint32_t a, uint32_t b) {
    uint32_t cf = e->cc_c;
    e->cc_c = carry32(a, b); e->cc_v = scarry32(a, b);
    uint32_t r = a + b;
    e->cc_c = e->cc_c | carry32(r, cf);
    e->cc_v = e->cc_v ^ scarry32(r, cf);
    return r + cf;
}
static uint32_t subc_op(CPUFRNState *e, uint32_t a, uint32_t b) {
    uint32_t cf = e->cc_c;
    e->cc_c = (a < b); e->cc_v = sborrow32(a, b);
    uint32_t r = a - b;
    e->cc_c = e->cc_c | (r < cf);
    e->cc_v = e->cc_v ^ sborrow32(r, cf);
    return r - cf;
}

static int cond(CPUFRNState *e, int op_b) {
    switch (op_b) {
    case 2:  return e->cc_z == 1;
    case 3:  return e->cc_z == 0;
    case 4:  return e->cc_c == 1;
    case 5:  return e->cc_c == 0;
    case 6:  return e->cc_n == 1;
    case 7:  return e->cc_n == 0;
    case 8:  return e->cc_v == 1;
    case 9:  return e->cc_v == 0;
    case 10: return (e->cc_v ^ e->cc_n) == 1;
    case 11: return (e->cc_v ^ e->cc_n) == 0;
    case 12: return ((e->cc_v ^ e->cc_n) | e->cc_z) == 1;
    case 13: return ((e->cc_v ^ e->cc_n) | e->cc_z) == 0;
    case 14: return (e->cc_c | e->cc_z) == 1;
    case 15: return (e->cc_c | e->cc_z) == 0;
    default: return 0;
    }
}

static uint32_t pack_ccr(CPUFRNState *e) {
    return ((e->sf & 1) << 5) | ((e->i_flag & 1) << 4) | ((e->cc_n & 1) << 3)
         | ((e->cc_z & 1) << 2) | ((e->cc_v & 1) << 1) | (e->cc_c & 1);
}
static void set_sflag(CPUFRNState *e, int new_s) {
    new_s &= 1;
    if (new_s != (int)e->sf) {
        if (e->sf == 0) { e->ssp = e->regs[15]; e->regs[15] = e->usp; }
        else            { e->usp = e->regs[15]; e->regs[15] = e->ssp; }
    }
    e->sf = new_s;
}
static void unpack_ccr(CPUFRNState *e, uint32_t v) {
    set_sflag(e, (v >> 5) & 1);
    e->i_flag = (v >> 4) & 1;
    e->cc_n = (v >> 3) & 1; e->cc_z = (v >> 2) & 1;
    e->cc_v = (v >> 1) & 1; e->cc_c = v & 1;
}
static uint32_t pack_ps(CPUFRNState *e) { return (e->ilm << 16) | ((e->d1 & 1) << 10) | ((e->d0 & 1) << 9) | pack_ccr(e); }
static void unpack_ps(CPUFRNState *e, uint32_t v) {
    uint32_t new_ilm = (v >> 16) & 0x1f;
    if ((e->ilm >> 4) & 1) { new_ilm |= 0x10; }  /* FR ilm4-sticky */
    e->ilm = new_ilm;
    e->d0 = (v >> 9) & 1; e->d1 = (v >> 10) & 1;
    unpack_ccr(e, v & 0x3f);
}

/* FR step division, exactly as binutils cpu/fr30.cpu defines it (MDH = h-dr 4, MDL = h-dr 5): DIV0S/DIV0U set
   up D0/D1 and MDH, each DIV1 is one shift-and-subtract step of the 64-bit MDH:MDL register, DIV2 / DIV3 / DIV4S
   correct the remainder / quotient. Firmware relies on the steps, not just on a complete 32-step sequence: lib911's
   float divide runs DIV1 24 times over a mantissa it loads into MDH itself. */
static void div1_op(CPUFRNState *e, uint32_t ri) {
    e->mdh = (e->mdh << 1) | ((e->mdl >> 31) & 1);
    e->mdl <<= 1;
    uint32_t tmp, c;
    if (e->d1) { tmp = e->mdh + ri; c = tmp < e->mdh; }        /* add-cflag: carry out */
    else       { tmp = e->mdh - ri; c = e->mdh < ri; }         /* sub-cflag: borrow */
    e->cc_c = c;
    if (!((e->d0 ^ e->d1) ^ c)) { e->mdh = tmp; e->mdl |= 1; }
    e->cc_z = e->mdh == 0;
}
static void div2_op(CPUFRNState *e, uint32_t ri) {
    uint32_t tmp;
    if (e->d1) { tmp = e->mdh + ri; e->cc_c = tmp < e->mdh; }
    else       { tmp = e->mdh - ri; e->cc_c = e->mdh < ri; }
    if (tmp == 0) { e->cc_z = 1; e->mdh = 0; } else e->cc_z = 0;
}

static uint32_t get_sr(CPUFRNState *e, int idx) {
    switch (idx) {
    case 0: return e->tbr;
    case 1: return e->rp;
    case 2: return (e->sf == 0) ? e->regs[15] : e->ssp;
    case 3: return (e->sf == 1) ? e->regs[15] : e->usp;
    case 4: return e->mdh;  case 5: return e->mdl;
    case 6: return e->bp;   case 7: return e->fcr;
    case 8: return e->esr;  case 15: return e->dbr;
    default: return 0;
    }
}
static void set_sr(CPUFRNState *e, int idx, uint32_t val) {
    switch (idx) {
    case 0: e->tbr = val; break;
    case 1: e->rp = val; break;
    case 2: if (e->sf == 0) e->regs[15] = val; else e->ssp = val; break;
    case 3: if (e->sf == 1) e->regs[15] = val; else e->usp = val; break;
    case 4: e->mdh = val; break;  case 5: e->mdl = val; break;
    case 6: e->bp = val; break;   case 7: e->fcr = val; break;
    case 8: e->esr = val; break;  case 15: e->dbr = val; break;
    default: break;
    }
}

static inline void push32(CPUFRNState *e, uint32_t v) {
    e->regs[15] -= 4; wr32(e, e->regs[15], v);
}
/* arm a transfer: delayed => fire after next insn; else immediate */
/* FRN_BADPC: a SOFTWARE control transfer (call/jmp/ret/reti) to an address BELOW the firmware
 * base (0x10000000) is always a defect — a NULL or wild function pointer / vtable slot, or a
 * corrupted return address. All real code lives at >=0x10000000; everything below is RAM, MMIO
 * or the EIT vector table (which is reached only by HARDWARE vectoring, not by these software
 * transfers, so it is never a false positive here). A jump to null should be GLARING, so this is
 * ON BY DEFAULT and halts at the first one. FRN_BADPC_NOHALT=1 logs and keeps going;
 * FRN_BADPC_OFF=1 disables it entirely. */
static inline void frn_badpc_check(CPUFRNState *e, uint32_t target, const char *kind) {
    if (likely(target >= 0x10000000u) || !frn_main_active) return;
    static int cfg = -1;   /* -1 unset, 0 off, 1 log-only, 2 halt */
    if (cfg < 0) cfg = getenv("FRN_BADPC_OFF") ? 0 : getenv("FRN_BADPC_NOHALT") ? 1 : 2;
    if (cfg == 0) return;
    fprintf(stderr,
        "\n[BADPC] *** %s -> 0x%08x  (below firmware base 0x10000000 = NULL / wild pointer) ***\n"
        "        FROM pc=0x%08x  rp=0x%08x  sp=0x%08x\n"
        "        r4=%08x r5=%08x r6=%08x r7=%08x r8=%08x\n",
        kind, target, e->pc, e->rp, e->regs[15],
        e->regs[4], e->regs[5], e->regs[6], e->regs[7], e->regs[8]);
    if (fa_on == 1 && fa_sp > 0) {
        fprintf(stderr, "        --- fa backtrace (ret @ sp) ---\n");
        for (int k = fa_sp - 1; k >= 0 && k >= fa_sp - 14; k--)
            fprintf(stderr, "        [%2d] ret=0x%08x  sp@call=0x%08x\n", k, fa_stack[k].ret, fa_stack[k].sp);
    }
    fflush(NULL);
    if (cfg == 2) exit(0);
}
static inline void go(CPUFRNState *e, uint32_t target, int delayed) {
    if (delayed) { e->delay_armed = 1; e->delay_pc = target; }
    else { e->pc = target; }
}
static inline void frn_clk_call(CPUFRNState *e, uint32_t target)
{
    if (frn_clk_mode != 1) return;
    /* frn_ld16 reads the MAIN CPU's memory; the companion CPU also calls through here and must read its own
     * address space (nothing is mapped there for it), as before */
    if ((e->board_main ? frn_ld16(e, frn_clk_taskvar) : cpu_lduw_be_data(e, frn_clk_taskvar)) == 0) return;
    if (frn_clk_nskip && bsearch(&target, frn_clk_skip, frn_clk_nskip, sizeof(uint32_t), frn_clk_cmp)) return;
    frn_clk_owed += frn_clk_k;
}
static inline void do_call(CPUFRNState *e, uint32_t target, uint32_t ret, int delayed) {
    frn_badpc_check(e, target, "call");
    frn_clk_call(e, target);
    e->rp = ret; fa_call(target, ret); etr_pend(1, target, ret); go(e, target, delayed);
    frn_new_fn(target);
}

/* FRN_INPLACE: a jump/call FROM recompiled (packed, >=0x10622400) code INTO the original
 * in-place code region (<0x10622400) is, per the recompile contract, a DEFECT: either a
 * callee that was never decompiled/redirected, or a function pointer / vtable slot the fnptr
 * scanners missed (so it still holds the ORIGINAL address). Enumerate each distinct target
 * (deduped) with the source PC + transfer kind. FRN_INPLACE_HALT=1 stops at the first one. */
#define FRN_IP_CODEBASE 0x10622400u
static void frn_inplace_check(CPUFRNState *e, uint32_t src, uint32_t target, const char *kind)
{
    if (!frn_main_active) return;
    static int ip_init = 0, ip_on = 0, ip_halt = 0;
    if (!ip_init) { ip_init = 1; ip_on = getenv("FRN_INPLACE") != NULL;
                    ip_halt = getenv("FRN_INPLACE_HALT") != NULL; }
    if (!ip_on) return;
    if (!(src >= FRN_IP_CODEBASE && src < FW_END)) return;        /* source must be recompiled code */
    if (!(target >= 0x10008000u && target < FRN_IP_CODEBASE)) return; /* target in original code */
    if (target >= 0x100f0000u && target < 0x100f1800u) return;    /* crt0: intentionally in-place */
    static uint32_t seen[2048]; static int nseen = 0;
    for (int i = 0; i < nseen; i++) if (seen[i] == target) return;
    if (nseen < 2048) seen[nseen++] = target;
    fprintf(stderr, "[inplace] %-7s src=0x%08x -> ORIGINAL 0x%08x  (missing decompile or undetected fnptr) #%d\n",
            kind, src, target, nseen);
    if (ip_halt) { fflush(NULL); exit(0); }
}

/* ---- Milbeaut reload timer + FR interrupt delivery (fremu port) ---- */
static void frn_timer_reg_written(CPUFRNState *e)
{
    uint32_t csr = (cpu_ldub_data(e, 0x4E) << 8) | cpu_ldub_data(e, 0x4F);
    e->tmr_reload = (cpu_ldub_data(e, 0x48) << 8) | cpu_ldub_data(e, 0x49);
    int cnte = (csr >> 1) & 1, trg = csr & 1;
    if (cnte && trg) { e->tmr_count = e->tmr_reload; e->tmr_running = 1; e->tmr_div = 0; }
    else if (!cnte) { e->tmr_running = 0; }
}

static void __attribute__((noinline)) frn_timer_tick_slow(CPUFRNState *e)
{
    if (!e->tmr_running) return;
    uint32_t csr = (frn_icr(e, 0x4E) << 8) | frn_icr(e, 0x4F);
    /* Reload-timer CH0 (0x48 TMRLR / 0x4e TMCSR, used by boot-block delay 0x100f0a1e) honours the
     * same FR60Lite count-clock prescaler as CH1: divider = 1<<sel (TMCSR sel bits 9-11; sel=4 -> /16
     * = 33 MHz/16 = 1.000 ms/tick). Without it 0x100f0a1e(20) ran ~16x fast (1.26 ms vs 20 ms). CH1
     * (frn_btm) applies this unconditionally because it is recovery-path-only; CH0 is on the HOT
     * normal-boot path (stock polls it heavily at 0x100080e0), so the accurate /16 is a FIDELITY
     * knob on its OWN opt-in flag FRN_CH0_TIMING=1 -- it is NOT part of strict-by-default (which is
     * only the cheap bug-detectors), because /16 makes every normal boot ~16x slower. Enable it for
     * FRN_BOOT_MENU / the 80ms-loop timing checks; default (even under strict) keeps CH0 fast. */
    static int ch0_acc = -1;
    if (ch0_acc < 0) { const char *se = getenv("FRN_CH0_TIMING"); ch0_acc = (se && se[0] && se[0] != '0') ? 1 : 0; }
    long presc = ch0_acc ? frn_btm_div(csr) : 1;
    if (++e->tmr_div < presc) return;
    e->tmr_div = 0;
    int inte = (csr >> 3) & 1, reld = (csr >> 4) & 1;
    if (e->tmr_count == 0) {
        cpu_stb_data(e, 0x4F, frn_icr(e, 0x4F) | 0x04);   /* UF, raw */
        if (inte && !e->pending_valid) {
            e->pending_vec = TIMER_VECTOR;
            e->pending_level = frn_icr(e, TIMER_ICR) & 0x1F;
            e->pending_valid = 1;
        }
        e->tmr_count = reld ? e->tmr_reload : 0xFFFF;
    } else {
        e->tmr_count = (e->tmr_count - 1) & 0xFFFF;
    }
}
static inline __attribute__((always_inline)) void frn_timer_tick(CPUFRNState *e)
{
    if (likely(!e->tmr_running)) return;
    frn_timer_tick_slow(e);
}


/*
 * Legacy frn_watch_tick (vec 41) RETIRED: stock ROM 0x1049122e -> 0x104fae06 ->
 * 0x1045281c/32/48 and PrimeIspSub27a8Driver / prime_huff_sched_on_irq @ 0x10503b58
 * prove 0x40090000 (irq_idx 0x19, vec 41, ICR25 0x459) is the PRIME RAW lossless
 * Huffman (PEF) codec — NOT a watch-counter/RTC (real RTC is Ricoh R2025S I2C at
 * 0x5c005000). Real vec 41 delivery is driven by DS_C41 (k10d_cap_irq41).
 */

/* Generic periodic-IRQ firer (FRN_FIRE_VECS="43,46,47,..."): fire each listed
 * vector periodically once the firmware has enabled its ICR (level != 0x1f).
 * This is RE-from-firmware: the K10D's imaging peripherals have no datasheet, so
 * we discover which autonomous interrupts advance the boot by firing the armed
 * ones (exactly how the watch-counter/vec41 was found) and watching the effect. */
#define FRN_FIRE_MAX 16
static uint32_t frn_fire_vec[FRN_FIRE_MAX], frn_fire_div[FRN_FIRE_MAX];
static uint8_t  frn_fire_pending[FRN_FIRE_MAX];
static int frn_fire_n = -1;
static long frn_fire_period = 200000;
static void __attribute__((noinline)) frn_fire_tick_slow(CPUFRNState *e)
{
    if (frn_fire_n < 0) {
        frn_fire_n = 0;
        const char *s = getenv("FRN_FIRE_VECS");
        const char *p = getenv("FRN_FIRE_PERIOD"); if (p) frn_fire_period = strtol(p, NULL, 0);
        while (s && *s && frn_fire_n < FRN_FIRE_MAX) {
            char *end; long v = strtol(s, &end, 0);
            if (end == s) break;
            frn_fire_vec[frn_fire_n++] = (uint32_t)v;
            s = (*end == ',') ? end + 1 : end;
        }
    }
    for (int i = 0; i < frn_fire_n; i++) {
        uint32_t icr = frn_icr(e, 0x440 + (frn_fire_vec[i] - 16)) & 0x1F;
        if (icr == 0x1F) continue;            /* not enabled yet */
        if (++frn_fire_div[i] < (uint32_t)frn_fire_period) continue;
        frn_fire_div[i] = 0;
        frn_fire_pending[i] = 1;
    }
}
static inline __attribute__((always_inline)) void frn_fire_tick(CPUFRNState *e)
{
    if (likely(frn_fire_n == 0)) return;
    frn_fire_tick_slow(e);
}


/*
 * Legacy frn_autotimer_vec[] RETIRED: all 5 vectors that previously fired
 * synthetic periodic IRQs now have real hardware peripheral sources:
 *   - vec 43 (0x1b, ICR 0x45b): PRIME ASIC 0x401c0000 (k10d_prime_irq43)
 *   - vec 48 (0x1d, ICR 0x460): MB86S02 USB 2.0 HDC 0x68000000 (k10d_usb_irq48)
 *   - vec 49 (0x1e, ICR 0x461): SDHCI Slot 1 0x67000000 (k10d_sd_irq49)
 *   - vec 50 (0x1f, ICR 0x462): PRIME 0x4004/4005/4007 (k10d_prime_irq50)
 *   - vec 53 (0x22, ICR 0x465): CSIO ch0-2 mux 0x5c004000/20/40 (k10d_csio_irq53)
 */

/* Interrupt delivery, split in two.  frn_deliver (inline, runs at every instruction boundary) evaluates every
 * source exactly once, in the original order -- several have side effects (frn_tmr_irq polls the reload
 * timers, the companion attention lines latch) -- and records which are pending in a mask.  Only when one is
 * pending does frn_deliver_slow build the priority list and take the trap; it re-reads only pure state
 * (pending flags, ICR levels), which the source checks do not modify.  The common nothing-pending case used to
 * pay a large function's prologue/epilogue at every instruction. */
enum {
    DS_TIMER = 1u << 0, DS_DICR = 1u << 1, DS_FIRE = 1u << 3,
    DS_TMR = 1u << 5, DS_CPUCOM = 1u << 6, DS_SUBCPU = 1u << 7, DS_IMG = 1u << 8, DS_RC0 = 1u << 9,
    DS_RC1 = 1u << 10, DS_C34 = 1u << 11, DS_C36 = 1u << 12, DS_C37 = 1u << 13, DS_C38 = 1u << 14,
    DS_C41 = 1u << 15, DS_C42 = 1u << 16, DS_C44 = 1u << 17, DS_C47 = 1u << 18,
    DS_USB = 1u << 19, DS_SD = 1u << 20, DS_P43 = 1u << 21, DS_P50 = 1u << 22, DS_CSIO = 1u << 23,
    DS_BTM = 1u << 24, DS_GDMA = 1u << 25, DS_VD = 1u << 26,
};
static int cpucom_attn = 0;      /* companion-CPU attention line (vector 31), latched until delivered */
/* Sensor frame-done edge -> external interrupt bank 2 channel 2 (EIRR 0x38 / ENIR 0x39 bit 2, falling edge per
 * ELVR 0x3b = 0xfa; IRQ 0x10 = vector 32, ICR 0x450; no GPIO pin).  Stock enables it around each exposure
 * (capture_seq_ctrl via aeev_set_irq_enable_bit 0x104f9596 case -0x7fffffe6); its ISR posts AE event 0x8000001a ->
 * capture_seq_ctrl_on_frame_done 0x1041d9ea, which capture_seq_ctrl_wait_with_timeout 0x1041daea waits up to
 * 500 ticks for.  The source is the CCD timing generator's frame signal, whose period is not in anything
 * decompiled, so it is OFF unless FRN_VD_US=<period in microseconds> is given: then, while ENIR bit 2 is set, EIRR
 * bit 2 is set once per period and vector 32 is raised while EIRR & ENIR bit 2 (the ISR clears EIRR).  Without it
 * every such wait times out, as before. */
static long frn_vd_period = -1, frn_vd_next;   /* frn_now units; <= 0: off */
static void frn_vd_init(void)
{
    const char *s = getenv("FRN_VD_US");
    long us = s ? strtol(s, NULL, 0) : 0;
    if (frn_tmr_ipt < 0) { const char *t = getenv("FRN_TMR_IPT"); frn_tmr_ipt = t ? strtol(t, NULL, 0) : 1;
                           if (frn_tmr_ipt < 1) frn_tmr_ipt = 1; }
    frn_vd_period = us > 0 ? us * 33 * frn_tmr_ipt : 0;   /* 33 counts per us, as the timers */
    if (frn_vd_period > 0) fprintf(stderr, "[vd] FRN_VD_US=%ld: sensor frame edge on vector 32 every %ld us while enabled\n", us, us);
}
static inline __attribute__((always_inline)) int frn_vd_irq(void)
{
    if (likely(frn_vd_period == 0)) return 0;
    if (unlikely(frn_vd_period < 0)) { frn_vd_init(); if (frn_vd_period == 0) return 0; }
    if (!k10d_host_lowram) return 0;
    uint8_t *eirr = k10d_host_lowram + 0x38, enir = k10d_host_lowram[0x39];
    if (enir & 0x04) {
        long now = frn_now();
        if (frn_vd_next == 0) frn_vd_next = now + frn_vd_period;
        if (now >= frn_vd_next) {
            *eirr |= 0x04;
            frn_vd_next += frn_vd_period;
            if (frn_vd_next <= now) frn_vd_next = now + frn_vd_period;
        }
    } else frn_vd_next = 0;
    return (*eirr & enir & 0x04) != 0;
}
static int subcpu_rel_irq = 0;   /* companion capture sync line (vector 30), latched until delivered */

static void __attribute__((noinline)) frn_deliver_slow(CPUFRNState *e, uint32_t m)
{
    /* static: QEMU builds with -ftrivial-auto-var-init=zero, which zero-filled these locals on
     * every call. One vCPU thread uses them. */
    static uint32_t lev[32 + FRN_FIRE_MAX], vec[32 + FRN_FIRE_MAX];   /* one entry per source and channel */
    static int kind[32 + FRN_FIRE_MAX];
    int n = 0;
    if (m & DS_TIMER) { lev[n] = e->pending_level; vec[n] = e->pending_vec; kind[n] = 0; n++; }
    if (m & DS_DICR)  { lev[n] = frn_icr(e, 0x46f) & 0x1F; vec[n] = DELAYED_VEC; kind[n] = 1; n++; }
    if (m & DS_FIRE)
        for (int i = 0; i < frn_fire_n; i++)
            if (frn_fire_pending[i]) {
                lev[n] = frn_icr(e, 0x440 + (frn_fire_vec[i] - 16)) & 0x1F;
                vec[n] = frn_fire_vec[i]; kind[n] = 40 + i; n++;
            }
    if (m & DS_TMR)    { lev[n] = frn_icr(e, 0x440 + (FRN_TMR_VEC - 16)) & 0x1F; vec[n] = FRN_TMR_VEC; kind[n] = 3; n++; }
    if (m & DS_BTM)    for (int ch = 0; ch < 2; ch++) if (frn_btm_irq(e, ch)) {
        lev[n] = frn_icr(e, 0x449 + ch) & 0x1F; vec[n] = 25 + ch; kind[n] = 14; n++; }
    if (m & DS_VD)     { lev[n] = frn_icr(e, 0x450) & 0x1F; vec[n] = 32; kind[n] = 16; n++; }
    if (m & DS_GDMA)   for (int ch = 0; ch < 3; ch++) if (frn_gdma_irq(e, ch)) {
        lev[n] = frn_icr(e, 0x46a + ch) & 0x1F; vec[n] = 58 + ch; kind[n] = 15; n++; }
    if (m & DS_CPUCOM) { lev[n] = frn_icr(e, 0x44f) & 0x1F; vec[n] = 31; kind[n] = 4; n++; }
    if (m & DS_SUBCPU) { lev[n] = frn_icr(e, 0x44e) & 0x1F; vec[n] = 30; kind[n] = 7; n++; }
    if (m & DS_IMG)    { lev[n] = frn_icr(e, 0x453) & 0x1F; vec[n] = 35; kind[n] = 5; n++; }
    if (m & DS_RC0)    { lev[n] = frn_icr(e, 0x457) & 0x1F; vec[n] = 39; kind[n] = 6; n++; }
    if (m & DS_RC1)    { lev[n] = frn_icr(e, 0x458) & 0x1F; vec[n] = 40; kind[n] = 6; n++; }
    if (m & DS_C34)    { lev[n] = frn_icr(e, 0x452) & 0x1F; vec[n] = 34; kind[n] = 8; n++; }
    if (m & DS_C36)    { lev[n] = frn_icr(e, 0x454) & 0x1F; vec[n] = 36; kind[n] = 8; n++; }
    if (m & DS_C37)    { lev[n] = frn_icr(e, 0x455) & 0x1F; vec[n] = 37; kind[n] = 8; n++; }
    if (m & DS_C38)    { lev[n] = frn_icr(e, 0x456) & 0x1F; vec[n] = 38; kind[n] = 8; n++; }
    if (m & DS_C41)    { lev[n] = frn_icr(e, 0x459) & 0x1F; vec[n] = 41; kind[n] = 8; n++; }
    if (m & DS_C42)    { lev[n] = frn_icr(e, 0x45a) & 0x1F; vec[n] = 42; kind[n] = 8; n++; }
    if (m & DS_C44)    { lev[n] = frn_icr(e, 0x45c) & 0x1F; vec[n] = 44; kind[n] = 8; n++; }
    if (m & DS_C47)    { lev[n] = frn_icr(e, 0x45f) & 0x1F; vec[n] = 47; kind[n] = 8; n++; }
    if (m & DS_USB)    { lev[n] = frn_icr(e, 0x460) & 0x1F; vec[n] = 48; kind[n] = 9; n++; }
    if (m & DS_SD)     { lev[n] = frn_icr(e, 0x461) & 0x1F; vec[n] = 49; kind[n] = 10; n++; }
    if (m & DS_P43)    { lev[n] = frn_icr(e, 0x45b) & 0x1F; vec[n] = 43; kind[n] = 11; n++; }
    if (m & DS_P50)    { lev[n] = frn_icr(e, 0x462) & 0x1F; vec[n] = 50; kind[n] = 12; n++; }
    if (m & DS_CSIO)   { lev[n] = frn_icr(e, 0x465) & 0x1F; vec[n] = 53; kind[n] = 13; n++; }
    if (n == 0) return;
    /* insertion sort ascending by level (highest priority = lowest number first) */
    for (int i = 1; i < n; i++) {
        uint32_t tl = lev[i], tv = vec[i]; int tk = kind[i];
        int j = i - 1;
        while (j >= 0 && lev[j] > tl) {
            lev[j+1] = lev[j]; vec[j+1] = vec[j]; kind[j+1] = kind[j]; j--;
        }
        lev[j+1] = tl; vec[j+1] = tv; kind[j+1] = tk;
    }
    for (int i = 0; i < n; i++) {
        if (!(e->ilm > lev[i])) {
            continue;
        }
        uint32_t handler = rd32(e, e->tbr + 0x3FC - vec[i] * 4);
        if (!(handler >= FW_BASE && handler < FW_END)) {
            continue;
        }
        if (kind[i] == 0) e->pending_valid = 0;  /* DICR stays until FW clears 0x44 */
        if (kind[i] == 4) cpucom_attn = 0;
        if (kind[i] == 7) subcpu_rel_irq = 0;
        if (kind[i] >= 40 && kind[i] < 40 + FRN_FIRE_MAX) frn_fire_pending[kind[i] - 40] = 0;
        uint32_t saved_ps = pack_ps(e);  /* FR: save pre-trap PS (user S=1) BEFORE entering system mode */
        set_sflag(e, 0);
        push32(e, saved_ps);
        push32(e, e->pc);
        e->ilm = lev[i];
        e->pc = handler;
        if (etr_on > 0) { etr_ev6(e, 0x23, vec[i], handler); if (ar_on > 0) ar_push(e, 0); }
        if (frn_ft_active && frn_ft_fp) fprintf(frn_ft_fp, "[FTIRQ] vec%u ->0x%08x\n", vec[i], handler);
        if (frn_tr_irq) {
            fprintf(frn_tr_out, "[irq] vec%-2u %-9s -> 0x%08x  ilm->%-2u  "
                    "from 0x%08x\n", vec[i],
                    kind[i]==0?"timer":kind[i]==3?"tmrbank":kind[i]==1?"dicr":kind[i]==4?"cpucom":kind[i]==5?"imgproc":kind[i]==6?"rescon":kind[i]==7?"subcpu":kind[i]==8?"cap":kind[i]==9?"usb":kind[i]==10?"sdhc":kind[i]==11?"prime43":kind[i]==12?"prime50":kind[i]==13?"csio":kind[i]==14?"btimer":kind[i]==15?"dma":kind[i]==16?"vd":"fire",
                    handler, lev[i], rd32(e, e->regs[15]));
        }
        return;
    }
}

static inline __attribute__((always_inline)) void frn_deliver_impl(CPUFRNState *e, const int lean)
{
    if (!e->i_flag) return;
    uint32_t m = 0;
    if (e->pending_valid) m |= DS_TIMER;
    if (e->dicr_pending)  m |= DS_DICR;
    for (int i = 0; i < frn_fire_n; i++) if (frn_fire_pending[i]) { m |= DS_FIRE; break; }
    if (frn_tmr_irq(e)) m |= DS_TMR;
    /* Companion-CPU attention line (k10d_companion.c, or the k10d_cpucom.c message model): vector 31,
     * level from ICR15. */
    if (!cpucom_attn) {
        if (k10d_companion_env) { if (k10d_companion_link_irq31()) cpucom_attn = 1; }
        else if (k10d_cpucom_enabled() && k10d_cpucom_attention()) cpucom_attn = 1;
    }
    if (cpucom_attn) m |= DS_CPUCOM;
    /* Companion-CPU capture sync line (P0A.7 -> 0x50000106 bit 0): vector 30, ICR14 (0x44e). */
    if (k10d_companion_env) {
        if (k10d_companion_link_irq30() && (frn_icr(e, 0x44e) & 0x1F) < 0x1F) subcpu_rel_irq = 1;
        if (subcpu_rel_irq) m |= DS_SUBCPU;
    }
    /* Image-processor operation engine (k10d_imgproc.c): vector 35, level-triggered. */
    if (lean ? k10d_img_irq_fast() : k10d_img_irq()) m |= DS_IMG;
    /* Resolution converters (k10d_imgproc.c): vectors 39 / 40. */
    if (k10d_rc_irq_fast(0)) m |= DS_RC0;
    if (k10d_rc_irq_fast(1)) m |= DS_RC1;
    /* Milbeaut M-4 capture/develop/codec blocks (k10d_capture.c): opt-in (FRN_CAP_MODEL=1). */
    if (k10d_cap_enabled()) {
        if (lean) {
            /* FRN_JIT: the same eight pure bank reads in one call (k10d_cap_irq_mask bit order) */
            uint32_t c = k10d_cap_irq_mask();
            if (c & 0x01) m |= DS_C34;
            if (c & 0x02) m |= DS_C36;
            if (c & 0x04) m |= DS_C37;
            if (c & 0x08) m |= DS_C38;
            if (c & 0x10) m |= DS_C41;
            if (c & 0x20) m |= DS_C42;
            if (c & 0x40) m |= DS_C44;
        } else {
            if (k10d_cap_irq34()) m |= DS_C34;
            if (k10d_cap_irq36()) m |= DS_C36;
            if (k10d_cap_irq37()) m |= DS_C37;
            if (k10d_cap_irq38()) m |= DS_C38;
            if (k10d_cap_irq41()) m |= DS_C41;
            if (k10d_cap_irq42()) m |= DS_C42;
            if (k10d_cap_irq44()) m |= DS_C44;
            if (k10d_cap_irq47()) m |= DS_C47;
        }
    }
    /* Unified event-driven level-IRQ summary (USB vec48, SDHCI vec49, PRIME vec43/50,
     * CSIO vec53, base timers vec25/26, DMA ch0-2 vec58-60): single global load on the
     * hot path; zero out-of-line calls and zero per-channel checks when idle. */
    uint32_t db = k10d_dev_irq_bits;
    if (unlikely(db)) {
        if (db & K10D_DEV_IRQ_USB)  m |= DS_USB;
        if (db & K10D_DEV_IRQ_SD)   m |= DS_SD;
        if (db & K10D_DEV_IRQ_P43)  m |= DS_P43;
        if (db & K10D_DEV_IRQ_P50)  m |= DS_P50;
        if ((db & K10D_DEV_IRQ_CSIO_ANY) && k10d_csio_irq53()) m |= DS_CSIO;
        if ((db & K10D_DEV_IRQ_BTM_ANY) && (frn_btm_irq(e, 0) || frn_btm_irq(e, 1))) m |= DS_BTM;
        if ((db & K10D_DEV_IRQ_GDMA) && (frn_gdma_irq(e, 0) || frn_gdma_irq(e, 1) || frn_gdma_irq(e, 2))) m |= DS_GDMA;
    }
    if (unlikely(frn_vd_period != 0) && frn_vd_irq()) m |= DS_VD;
    if (unlikely(m)) frn_deliver_slow(e, m);
}
static inline __attribute__((always_inline)) void frn_deliver(CPUFRNState *e) { frn_deliver_impl(e, 0); }

/* UI-wake diagnostic (FRN_WAKE=flagobj_hex[,FRN_WAKE_PAT=pattern][,FRN_WAKE_AT=idle-hits]):
 * once the firmware has settled into the idle task (pc=0x10491512), inject a call to
 * the set_flg wrapper FUN_10459708(flagobj, pattern, 0, 0) to wake a task blocked on
 * that eventflag. Breaks the circular init cascade (no peripheral events -> no task
 * runs -> nothing gets wired) by posting the first event by hand, to discover which
 * eventflag drives the UI/compositor. Returns to idle after (rp=idle). */
#define FRN_IDLE_PC 0x10491512u
#define FRN_SETFLG  0x104596ccu   /* real set_flg wrapper (d309 Sable): set_flg(short* idptr, pat). NOT 0x10459708=wai_flg */
#define FRN_WAKE_SCRATCH 0x8ff00000u   /* unused high SDRAM: holds the injected flag id */
static int frn_wake_dead;
static void __attribute__((noinline)) frn_wake_inject_slow(CPUFRNState *e)
{
    static int init = 0, done = 0; static uint32_t flagobj = 0, pattern = 0xffffffff;
    static long delay = 2000, cnt = 0, next_fire = 0, period = 0, fires = 0, maxfires = 0;
    static long flagid = -1, call_fn = -1, call_arg = 0;
    static long call_fn2 = -1, call_arg2 = 0, gap2 = 3000;  /* optional 2nd sequential call after the 1st returns to idle */
    static uint32_t setflg_addr = FRN_SETFLG;
    if (!init) { init = 1;
        const char *s = getenv("FRN_WAKE"); if (s) flagobj = (uint32_t)strtoul(s, NULL, 16);
        const char *i = getenv("FRN_WAKE_ID"); if (i) flagid = strtol(i, NULL, 0);
        const char *p = getenv("FRN_WAKE_PAT"); if (p) pattern = (uint32_t)strtoul(p, NULL, 16);
        const char *d = getenv("FRN_WAKE_AT"); if (d) delay = strtol(d, NULL, 0);
        const char *pe = getenv("FRN_WAKE_PERIOD"); if (pe) period = strtol(pe, NULL, 0);   /* re-fire every N idle hits (emulate the key-scan timer tick) */
        const char *mf = getenv("FRN_WAKE_MAXFIRES"); if (mf) maxfires = strtol(mf, NULL, 0);
        const char *sf = getenv("FRN_SETFLG"); if (sf) setflg_addr = (uint32_t)strtoul(sf, NULL, 16);
        const char *c = getenv("FRN_CALL");
        if (c) { char *e2; call_fn = strtol(c, &e2, 16); if (*e2==':') call_arg = strtol(e2+1, NULL, 16); }
        const char *c2 = getenv("FRN_CALL2");
        if (c2) { char *e2; call_fn2 = strtol(c2, &e2, 16); if (*e2==':') call_arg2 = strtol(e2+1, NULL, 16); }
        const char *g2 = getenv("FRN_CALL2_GAP"); if (g2) gap2 = strtol(g2, NULL, 0);
        next_fire = delay;
    }
    if ((!flagobj && flagid < 0 && call_fn < 0) || done) { frn_wake_dead = 1; return; }
    { static uint32_t idle_pc = 0; if (!idle_pc) { const char *ip = getenv("FRN_IDLE_PC");
        idle_pc = ip ? (uint32_t)strtoul(ip, NULL, 16) : FRN_IDLE_PC; }
      if (e->pc != idle_pc) return; }       /* only from the settled idle task (FRN_IDLE_PC overridable) */
    if (cnt++ < next_fire) return;          /* wait until the next scheduled fire */
    /* schedule next fire: periodic (if period>0 and under maxfires) else one-shot */
    if (call_fn2 > 0 && fires == 0) next_fire = cnt + gap2;   /* schedule the 2nd sequential call */
    else if (period > 0 && (maxfires == 0 || fires + 1 < maxfires)) next_fire = cnt + period;
    else done = 1;
    fires++;
    if (call_fn > 0) {                       /* call an arbitrary func(arg) from idle */
        long cfn = (fires == 2 && call_fn2 > 0) ? call_fn2 : call_fn;
        long carg = (fires == 2 && call_fn2 > 0) ? call_arg2 : call_arg;
        e->regs[4] = (uint32_t)carg; e->regs[5] = 0; e->regs[6] = 0; e->regs[7] = 0;
        /* optional extra register args for non-standard ABIs (e.g. TA_ACT uses r8/r9) */
        { const char *s5=getenv("FRN_CALL_R5"); if(s5) e->regs[5]=(uint32_t)strtoul(s5,NULL,16);
          const char *s8=getenv("FRN_CALL_R8"); if(s8) e->regs[8]=(uint32_t)strtoul(s8,NULL,16);
          const char *s9=getenv("FRN_CALL_R9"); if(s9) e->regs[9]=(uint32_t)strtoul(s9,NULL,16);
          const char *s12=getenv("FRN_CALL_R12"); if(s12) e->regs[12]=(uint32_t)strtoul(s12,NULL,16);
          const char *ssp=getenv("FRN_CALL_SP"); if(ssp) e->regs[15]=(uint32_t)strtoul(ssp,NULL,16); }
        e->rp = FRN_IDLE_PC; e->pc = (uint32_t)cfn;
        fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[wake] inject CALL 0x%08lx(r4=0x%08lx r8=0x%08x r9=0x%08x) from idle (fire %ld)\n",
                cfn, carg, e->regs[8], e->regs[9], fires);
        return;
    }
    uint32_t pobj = flagobj;
    if (flagid >= 0) {                      /* raw id: stash as 32-bit word (set_flg does ld @r4,r4 then extsh = low16), point param_1 there */
        cpu_stl_be_data(e, FRN_WAKE_SCRATCH, (uint32_t)(flagid & 0xffff));
        pobj = FRN_WAKE_SCRATCH;
    }
    e->regs[4] = pobj; e->regs[5] = pattern; e->regs[6] = 0; e->regs[7] = 0;
    e->rp = FRN_IDLE_PC;                     /* return to idle after set_flg */
    e->pc = setflg_addr;
    fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[wake] inject set_flg@0x%08x(param1=0x%08x id=%ld pat=0x%08x) fire %ld\n",
            setflg_addr, pobj, flagid, pattern, fires);
}
static inline __attribute__((always_inline)) void frn_wake_inject(CPUFRNState *e)
{
    if (likely(frn_wake_dead)) return;
    frn_wake_inject_slow(e);
}


/* FRN_POKE="addr:val[,addr:val]" : one-shot (or periodic via FRN_POKE_PERIOD) memory writes,
 * applied from the settled idle task. Used to feed the RTOS operational-phase trigger, e.g.
 * FRN_POKE=6a0036c4:1 writes task-id 1 into the act_tsk trigger slot so the tick handler
 * activates it through the firmware's own path. FRN_POKE_AT=idle-hits delay, FRN_POKE_SZ=1/2/4. */
static int frn_poke_dead;
static void __attribute__((noinline)) frn_poke_tick_slow(CPUFRNState *e)
{
    static int init = 0; static int n = 0; static uint32_t pa[32], pv[32];
    static long delay = 1500, cnt = 0, next = 0, period = 0, fires = 0, maxf = 0; static int sz = 4;
    if (!init) { init = 1;
        const char *s = getenv("FRN_POKE");
        while (s && *s && n < 32) { char *e2; uint32_t a=(uint32_t)strtoul(s,&e2,16);
            if (e2==s||*e2!=':') break;
            uint32_t v=(uint32_t)strtoul(e2+1,&e2,16);
            pa[n]=a; pv[n]=v; n++; s=(*e2==',')?e2+1:e2; }
        const char *d=getenv("FRN_POKE_AT"); if(d) delay=strtol(d,NULL,0);
        const char *p=getenv("FRN_POKE_PERIOD"); if(p) period=strtol(p,NULL,0);
        const char *m=getenv("FRN_POKE_MAXFIRES"); if(m) maxf=strtol(m,NULL,0);
        const char *z=getenv("FRN_POKE_SZ"); if(z) sz=atoi(z);
        next=delay;
    }
    if (n==0) { frn_poke_dead = 1; return; }
    static int anypc = -1; if (anypc < 0) anypc = getenv("FRN_POKE_ANYPC") ? 1 : 0;
    if (!anypc) {
        static uint32_t poke_pc = 0; if (!poke_pc) { const char *ip=getenv("FRN_IDLE_PC");
            poke_pc = ip ? (uint32_t)strtoul(ip,NULL,16) : 0x1000f530u; }  /* real idle = bra-self 0x1000f530 */
        if (e->pc != poke_pc) return;
    }  /* FRN_POKE_ANYPC: fire by instruction-boundary count (FRN_POKE_AT), not gated on a specific PC */
    if (cnt++ < next) return;
    if (period>0 && (maxf==0 || fires+1<maxf)) next=cnt+period; else next=0x7fffffffffffffffL;
    fires++;
    for (int i=0;i<n;i++){
        if (sz==1) cpu_stb_data(e,pa[i],(uint8_t)pv[i]);
        else if (sz==2) cpu_stw_be_data(e,pa[i],(uint16_t)pv[i]);
        else cpu_stl_be_data(e,pa[i],pv[i]);
        frn_etr_hw(sz, pa[i], sz==1 ? (uint8_t)pv[i] : sz==2 ? (uint16_t)pv[i] : pv[i]);
    }
    fprintf(frn_tr_out?frn_tr_out:stderr,"[poke] fire %ld: wrote %d pair(s) sz%d (e.g. 0x%08x=0x%08x)\n",
            fires,n,sz,pa[0],pv[0]);
}
static inline __attribute__((always_inline)) void frn_poke_tick(CPUFRNState *e)
{
    if (likely(frn_poke_dead)) return;
    frn_poke_tick_slow(e);
}


/* ---- FRN_INPUT: rear-button input driven by FIRMWARE STATE ----
 * Never wall clock and never a fixed instruction count: the recompiled firmware executes more
 * instructions than stock (register spills) to reach the same point, so only a state trigger
 * presses the key at the same point in both.
 *   FRN_INPUT=<step>;<step>;...      step = <trigger>:<action>, run in order
 *   trigger  idle=N          the RTOS current-task variable has not changed for N instructions
 *                            (the firmware has settled), counted from the previous step
 *            pc=0xADDR[*K]   execution arrives at ADDR for the K-th time (default 1) after the
 *                            previous step (a function entry: the Nth call)
 *            quiet=N         no function has been called for the FIRST time in N instructions:
 *                            the firmware only re-runs code it has run before (booted / settled).
 *                            Must exceed the longest boot sleep (K10D stock: three timed waits of
 *                            33M instructions each). Counted from the previous step.
 *            led=K           the SD access LED (0x5000010E bit 0) turns on for the K-th time since the
 *                            previous step (the update flasher blinks it once the update is done)
 *            insns=N         N instructions after the previous step (a hold time: relative to a
 *                            firmware state, never an absolute point)
 *   action   key=NAME        press, then release, a rear button by qcode name (up down left right
 *                            ret m s a e g w c d z u r x i v f delete)
 *            down=NAME       press and hold
 *            up=NAME         release
 *                            The companion-CPU model sends button records at least FRN_KEY_GAP
 *                            (default 6M) instructions apart: a shorter hold is stretched to that.
 *            pause           stop the VM (QMP STOP event): screendump, then `cont`
 *            exit            flush the effect trace and exit
 *            mark            log only
 * Deadline: a step whose trigger has not happened within FRN_INPUT_TIMEOUT instructions (default
 * 1e9) of the previous step FAILS the run: "[input] FAIL step <i> ..." and exit status 3. A
 * trigger suffix ~N sets that step's own limit (fn=x~200000000:pause). It is a deadline, never a
 * range: insns=0~N fires at once, and is rejected.
 * Every step logs "[input] step <i> <trigger>:<action> ic=<n>" on stderr.
 * FRN_INPUT_TASKVAR=addr (default 0x6a003758, halfword) is the variable idle= watches.
 * FRN_INPUT_IDLE_IGNORE=<id,id,...> lists RTOS task IDs whose switches into and out of do not
 * reset idle='s counter (e.g. companion-CPU CPUCOM tasks woken periodically with the companion CPU modelled). */
bool k10d_key_inject(const char *name, bool down);       /* hw/frn/k10d_display.c */
typedef struct { int pc_trig; uint32_t pc; long n, limit; char trig[48], act[32]; } FrnInStep;
static FrnInStep frn_in[64];
static int frn_in_n = -1, frn_in_i;
static long frn_in_hits, frn_in_since, frn_in_start;
static uint32_t frn_in_tv = 0x6a003758u, frn_in_tvlast = 0xffffffffu;
static uint32_t frn_in_ign[32];
static int frn_in_ign_n;

static inline int frn_in_is_ignored(uint32_t v)
{
    for (int i = 0; i < frn_in_ign_n; i++) {
        if (frn_in_ign[i] == v) return 1;
    }
    return 0;
}

static void frn_input_init(void)
{
    frn_in_n = 0;
    const char *s = getenv("FRN_INPUT"); if (!s) return;
    const char *tv = getenv("FRN_INPUT_TASKVAR"); if (tv) frn_in_tv = strtoul(tv, NULL, 0);
    const char *ig = getenv("FRN_INPUT_IDLE_IGNORE");
    if (ig && *ig) {
        char *ib = g_strdup(ig), *isave = NULL;
        for (char *tok = strtok_r(ib, ", ", &isave); tok && frn_in_ign_n < 32; tok = strtok_r(NULL, ", ", &isave)) {
            if (*tok == 't' || *tok == 'T') tok++;
            char *end = NULL;
            unsigned long v = strtoul(tok, &end, 0);
            if (end && end != tok) frn_in_ign[frn_in_ign_n++] = (uint32_t)v;
        }
        g_free(ib);
    }
    const char *to = getenv("FRN_INPUT_TIMEOUT"); long deflimit = to ? strtol(to, NULL, 0) : 1000000000L;
    char *buf = g_strdup(s), *save = NULL;
    for (char *st = strtok_r(buf, ";", &save); st && frn_in_n < 64; st = strtok_r(NULL, ";", &save)) {
        FrnInStep *x = &frn_in[frn_in_n];
        char *c = strchr(st, ':');
        if (!c) { fprintf(stderr, "[input] bad step '%s' (want trigger:action)\n", st); exit(2); }
        *c = 0; g_strlcpy(x->trig, st, sizeof x->trig); g_strlcpy(x->act, c + 1, sizeof x->act);
        char *tl = strchr(st, '~'); x->limit = tl ? strtol(tl + 1, NULL, 0) : deflimit;
        if (!strncmp(st, "idle=", 5)) { x->pc_trig = 0; x->n = strtol(st + 5, NULL, 0); }
        else if (!strncmp(st, "insns=", 6)) {
            x->pc_trig = 2; x->n = strtol(st + 6, NULL, 0);
            /* "insns=0~N" reads like a range but means: fire immediately (insns=0), deadline N. As an
             * exit step the run executes nothing. (~ on insns=N>0 only raises the deadline: legitimate.) */
            if (tl && x->n == 0) { fprintf(stderr, "[input] bad trigger '%s': insns=0 fires immediately and ~ is "
                                   "only a deadline, not a range end. To run N instructions and stop, write "
                                   "insns=N:%s\n", st, x->act); exit(2); }
        }
        else if (!strncmp(st, "quiet=", 6)) { x->pc_trig = 3; x->n = strtol(st + 6, NULL, 0); }
        else if (!strncmp(st, "led=", 4)) { x->pc_trig = 4; x->n = strtol(st + 4, NULL, 0); x->pc = UINT32_MAX; }
        else if (!strncmp(st, "pc=", 3)) {
            char *k = strchr(st, '*'); x->pc_trig = 1; x->pc = strtoul(st + 3, NULL, 0);
            x->n = k ? strtol(k + 1, NULL, 0) : 1;
        } else { fprintf(stderr, "[input] bad trigger '%s'\n", st); exit(2); }
        if (strncmp(x->act, "key=", 4) && strncmp(x->act, "down=", 5) && strncmp(x->act, "up=", 3)
            && strcmp(x->act, "pause") && strcmp(x->act, "exit")
            && strcmp(x->act, "mark")) { fprintf(stderr, "[input] bad action '%s'\n", x->act); exit(2); }
        frn_in_n++;
    }
    g_free(buf);
    fprintf(stderr, "[input] %d step(s)\n", frn_in_n);
}

static void __attribute__((noinline)) frn_input_step_slow(CPUFRNState *env, uint32_t pc)
{
    if (likely(frn_in_n == 0)) return;
    if (unlikely(frn_in_n < 0)) { frn_input_init(); frn_in_since = frn_in_start = frn_now(); if (!frn_in_n) return; }
    if (frn_in_i >= frn_in_n) return;
    FrnInStep *x = &frn_in[frn_in_i];
    if (unlikely(frn_now() - frn_in_start > x->limit)) {
        fprintf(stderr, "[input] FAIL step %d %s:%s not reached within %ld instructions ic=%ld\n",
                frn_in_i, x->trig, x->act, x->limit, frn_ic);
        etr_flush(); fflush(NULL); exit(3);
    }
    if (x->pc_trig == 1) {
        if (pc != x->pc || ++frn_in_hits < x->n) return;
    } else if (x->pc_trig == 2) {
        if (frn_now() - frn_in_since < x->n) return;
    } else if (x->pc_trig == 4) {            /* led=K: the K-th time the SD access LED turns on since the step began */
        if (x->pc == UINT32_MAX) x->pc = k10d_sd_led_ons();
        if (k10d_sd_led_ons() - x->pc < (unsigned long)x->n) return;
    } else if (x->pc_trig == 3) {
        long q = frn_last_new_fn > frn_in_since ? frn_last_new_fn : frn_in_since;
        if (frn_now() - q < x->n) return;
    } else {
        if ((frn_ic & 0xfff) != 0) return;
        uint32_t v = cpu_lduw_be_data(env, frn_in_tv);
        if (frn_in_ign_n && frn_in_is_ignored(v)) return;
        if (v != frn_in_tvlast) { frn_in_tvlast = v; frn_in_since = frn_now(); return; }
        if (frn_now() - frn_in_since < x->n) return;
    }
    fprintf(stderr, "[input] step %d %s:%s ic=%ld\n", frn_in_i, x->trig, x->act, frn_ic);
    frn_in_i++; frn_in_hits = 0; frn_in_since = frn_in_start = frn_now();
    if (!strncmp(x->act, "key=", 4)) {
        if (!k10d_key_inject(x->act + 4, true) || !k10d_key_inject(x->act + 4, false)) {
            fprintf(stderr, "[input] unknown key '%s'\n", x->act + 4); exit(2);
        }
    } else if (!strncmp(x->act, "down=", 5) || !strncmp(x->act, "up=", 3)) {
        bool dn = x->act[0] == 'd'; const char *k = strchr(x->act, '=') + 1;
        if (!k10d_key_inject(k, dn)) { fprintf(stderr, "[input] unknown key '%s'\n", k); exit(2); }
    } else if (!strcmp(x->act, "pause")) {
        qemu_system_vmstop_request_prepare(); qemu_system_vmstop_request(RUN_STATE_PAUSED);
    } else if (!strcmp(x->act, "exit")) {
        if (frn_ic == 0) {   /* a run that executed nothing cannot pass any check */
            fprintf(stderr, "[input] FAIL step %d %s:%s exits before any instruction ran (ic=0)\n",
                    frn_in_i - 1, x->trig, x->act);   /* frn_in_i already advanced past this step */
            etr_flush(); fflush(NULL); exit(3);
        }
        { uint64_t fh; int fn = k10d_frames_final(frn_now(), &fh); if (fn >= 0) frn_etr_frame(fn, (uint32_t)fh); }
        etr_flush(); fflush(NULL); exit(0);
    }
}
static inline __attribute__((always_inline)) void frn_input_step(CPUFRNState *env, uint32_t pc)
{
    if (likely(frn_in_n == 0)) return;
    frn_input_step_slow(env, pc);
}


static void frn_exec_insn(CPUFRNState *env);
static void frn_exec_insn_jit(CPUFRNState *env);
/* one tick of device time: image-processor and capture engine countdowns, the timed companion-CPU messages */
static void frn_dev_tick(CPUFRNState *env)
{
    k10d_img_tick_fast();                             /* image-processor operation timing */
    if (k10d_cap_enabled()) {
        k10d_img_env = env; k10d_cap_set_mem(k10d_img_ld8, k10d_img_st8);
        k10d_cap_tick();
    }
    k10d_cpucom_tick();                               /* timed companion-CPU messages */
    if (unlikely(k10d_usb_active)) k10d_usb_tick();   /* opt-in MB86S02 USB socket poll */
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick(); /* opt-in SDHCI card-eject poll */
}
/* FRN_JIT: frn_dev_tick with the capture model's no-op ticks skipped (k10d_cap_tick_lean) */
static void frn_dev_tick_lean(CPUFRNState *env)
{
    k10d_img_tick_fast();
    if (k10d_cap_enabled()) {
        k10d_img_env = env; k10d_cap_set_mem(k10d_img_ld8, k10d_img_st8);
        k10d_cap_tick_lean();
    }
    k10d_cpucom_tick();
    if (unlikely(k10d_usb_active)) k10d_usb_tick();
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick();
}

/* FRN_ENDSTATE=path: at the FRN_MAXINSN stop, write both CPUs' registers and an FNV-1a hash of every
 * host-backed memory region, so two runs (e.g. FRN_JIT=1 against the default path) can be compared at a
 * fixed instruction count without tracing.  Read only at exit; costs nothing per instruction. */
static CPUFRNState *frn_main_env_p;
static uint64_t frn_fnv(const uint8_t *p, size_t n)
{
    uint64_t h = 1469598103934665603ull;
    if (!p) return 0;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}
static void frn_endstate_cpu(FILE *f, const char *tag, CPUFRNState *e)
{
    if (!e) return;
    fprintf(f, "%s pc=%08x ps=%08x tbr=%08x rp=%08x mdh=%08x mdl=%08x ilm=%u delay=%d:%08x icount=%llu\n", tag,
            e->pc, pack_ps(e), e->tbr, e->rp, e->mdh, e->mdl, e->ilm, e->delay_armed, e->delay_pc,
            (unsigned long long)e->icount);
    for (int i = 0; i < 16; i++) fprintf(f, "%s r%d=%08x\n", tag, i, e->regs[i]);
}
static void frn_endstate_dump(void)
{
    const char *path = getenv("FRN_ENDSTATE");
    if (!path) return;
    FILE *f = fopen(path, "w");
    if (!f) return;
    fprintf(f, "frn_ic=%ld clk=%ld\n", frn_ic, (long)frn_now());
    frn_endstate_cpu(f, "main", frn_main_env_p);
    frn_endstate_cpu(f, "comp", k10d_companion_env);
    fprintf(f, "lowram=%016llx\n", (unsigned long long)frn_fnv(k10d_host_lowram, 0x01000000));
    fprintf(f, "sdram=%016llx\n",  (unsigned long long)frn_fnv(k10d_host_sdram, k10d_sdram_size));
    fprintf(f, "wram=%016llx\n",   (unsigned long long)frn_fnv(k10d_host_wram, 0x00100000));
    fprintf(f, "rom=%016llx\n",    (unsigned long long)frn_fnv(k10d_host_rom, 0x00800000));
    fprintf(f, "rom_hi=%016llx\n", (unsigned long long)frn_fnv(k10d_host_rom_hi, 0x00800000));
    fclose(f);
}

/* FRN_FRAMES sampling + FRN_MAXINSN stop, shared by frn_interp_one and the FRN_JIT lean loop. */
static inline __attribute__((always_inline)) void frn_frames_step(void)
{
    /* FRN_FRAMES: screens sampled every 2^20 units of EMULATED time (frn_now: the instruction count by
     * default -- every 2^20th instruction exactly as before -- or the call clock under FRN_CLOCK=calls), so
     * a build that runs more instructions for the same work is not sampled more often mid-draw */
    static long frn_frames_next = 1L << 20;
    if (unlikely(frn_now() >= frn_frames_next)) {
        frn_frames_next += 1L << 20;
        /* FRN_MAXINSN=n: exit after n instructions (checked here, every 2^20, so it costs nothing per
         * instruction; the stop point is the first 2^20 boundary at or after n).  For benchmarks: a
         * fixed amount of guest work without the tracing that FRN_ETRACE_MAXINSN needs. */
        static long frn_maxinsn = -1;
        if (unlikely(frn_maxinsn < 0)) { const char *m = getenv("FRN_MAXINSN"); frn_maxinsn = m ? strtol(m, NULL, 0) : 0; }
        if (frn_maxinsn && frn_ic >= frn_maxinsn) { fprintf(stderr, "[frn] FRN_MAXINSN reached at %ld\n", frn_ic);
                                                      frn_endstate_dump(); exit(0); }
        uint64_t fh; int fn = k10d_frames_tick(frn_now(), &fh);
        if (fn >= 0) frn_etr_frame(fn, (uint32_t)fh);
    }
}

static void frn_interp_one(CPUFRNState *env)
{
    uint32_t *r = env->regs;
    /* A recompiled companion (FRN_COMPANION_XROM) runs only from its extra ROM: fetching an instruction from
     * the stock companion flash below it means stock code is running -- a hybrid. Halt, loudly. */
    if (unlikely(!env->board_main && k10d_companion_xrom_base && env->pc < k10d_companion_xrom_base
                 && !k10d_companion_ours_in_ram(env->pc))) {
        fprintf(stderr, "\n[companion] *** STOCK CODE EXECUTED at 0x%05x (rp 0x%05x, ic %llu): the recompiled "
                "companion must not run stock code ***\n", env->pc, env->rp, (unsigned long long)env->icount);
        exit(3);
    }
    if (unlikely(etr_on != 0)) {
        if (etr_on == -2) { if (frn_ic >= etr_from) etr_on = 1; }
        else if (etr_on < 0) etr_init();
        if (etr_on > 0) {
            if (unlikely(ar_on < 0)) ar_init();
            if (ar_on > 0 && etr_pkind && env->pc == etr_ptgt) { if (etr_pkind == 1) ar_push(env, etr_ptgt); else ar_pop(env, 0); }
            etr_step(env); } }
    /* A wild jump = execution leaving the firmware flash image [0x10000000, 0x10900000). The
     * firmware is XIP from flash (original code + packed code + kernel); it never executes from
     * SDRAM (0x8xxxxxxx is data) or anywhere else, so ANY pc outside that window is a derail — a
     * corrupted return/jump/vtable. This catches null/low jumps (<0x1000), SDRAM jumps, and wild
     * high-address jumps (e.g. a popped-garbage rp) alike.
     * FRN_DERAIL=1: on the first such jump, dump the last 64 PCs (with r4/rp) to see where it went.
     * FRN_NO_REBOOT=1: halt at the first such jump instead of boot-looping — so a trace captures
     * exactly ONE boot cycle up to the crash. */
    { static int dr = -1, nrb = -1; static uint32_t ring[64][3]; static unsigned ri; static int dumped;
      if (dr < 0) { dr = getenv("FRN_DERAIL") ? 1 : 0; nrb = getenv("FRN_NO_REBOOT") ? 1 : 0; }
      if (dr || nrb) {
          /* A derail is (a) pc leaving the flash image, OR (b) re-entry to the reset vector
           * 0x10008000 after boot has started — a REBOOT (watchdog / panic / wild jump into crt0).
           * The reset vector is in-range, so the range check alone silently loops the reboot
           * forever; trap it so a single-cycle trace stops AT the first reboot and the ring shows
           * what triggered it. frn_ic > 64 skips the ONE legitimate reset entry at power-on. */
          int oor = (env->pc < FW_BASE || env->pc >= FW_END);
          int reboot = (env->pc == 0x10008000 && frn_ic > 64);
          if ((oor || reboot) && !dumped) { dumped = 1;
              const char *why = reboot ? "reboot (reset-vector re-entry)" : "derail";
              if (dr) { fprintf(stderr, "[derail] %s pc=0x%08x; last PCs (oldest first):\n", why, env->pc);
                  for (unsigned k = 0; k < 64; k++) { unsigned j = (ri + k) % 64;
                      fprintf(stderr, "  0x%08x r4=%08x rp=%08x\n", ring[j][0], ring[j][1], ring[j][2]); }
                  fprintf(stderr, "[derail] regs @fault:");
                  for (int k = 0; k < 16; k++) fprintf(stderr, " r%d=%08x", k, env->regs[k]);
                  fprintf(stderr, " rp=%08x tbr=%08x\n", env->rp, env->tbr); }
              if (nrb) { fprintf(stderr, "[no-reboot] halting at first %s pc=0x%08x (ic=%ld)\n", why, env->pc, frn_ic);
                  fflush(NULL); exit(0); } }
          ring[ri % 64][0] = env->pc; ring[ri % 64][1] = r[4]; ring[ri % 64][2] = env->rp; ri++;
      } }
    /* FRN_EXIT_PC=<hex>[,<hex>...]: exit cleanly (atexit handlers run: FRN_FLASH_SAVE, traces) when
     * PC reaches one of them -- e.g. 0x100F089E, the boot block's final halt after a raw-SD
     * reflash (or a failed stage 2), so a test does not have to wait for a timeout. */
    { static int xi = 0, xn = 0; static uint32_t xpc[8];
      if (!xi) { xi = 1; const char *s = getenv("FRN_EXIT_PC");
                 while (s && *s && xn < 8) { char *e; xpc[xn++] = (uint32_t)strtoul(s, &e, 16);
                                             s = (*e == ',') ? e + 1 : NULL; } }
      for (int i = 0; i < xn; i++) if (env->pc == xpc[i]) {
          fprintf(stderr, "[exit] pc 0x%08x reached at ic=%ld\n", env->pc, frn_ic); exit(0); } }
    /* FRN_CODE_RANGES=<file>: one "lo hi" (hex, inclusive) per line -- the flash ranges that hold the
     * candidate's own code (an in-place layout's CODE sections). Report each distinct point where the main
     * CPU starts executing main flash (0x10000000-0x107FFFFF) OUTSIDE those ranges: stale stock code, data,
     * or erased flash reached by a pointer the build did not convert. Execution from RAM is not reported. */
    if (env->board_main) {
        static int ci = 0, cn = 0; static uint32_t *clo, *chi; static uint32_t cprev, cseen[1 << 12]; static int cns;
        if (!ci) {
            ci = 1; const char *p = getenv("FRN_CODE_RANGES"); FILE *f = p ? fopen(p, "r") : NULL;
            if (p && !f) { fprintf(stderr, "FRN_CODE_RANGES: cannot open %s\n", p); exit(1); }
            if (f) {
                unsigned a, b; int cap = 1 << 16; clo = g_new(uint32_t, cap); chi = g_new(uint32_t, cap);
                while (cn < cap && fscanf(f, "%x %x", &a, &b) == 2) { clo[cn] = a; chi[cn] = b; cn++; }
                fclose(f); fprintf(stderr, "[code-ranges] %d ranges loaded from %s\n", cn, p);
            }
        }
        if (cn) {
            uint32_t pc = env->pc;
            if (pc - 0x10000000u < 0x00800000u) {
                int lo = 0, hi = cn - 1, in = 0;              /* ranges are sorted: binary search */
                while (lo <= hi) { int m = (lo + hi) / 2; if (pc < clo[m]) hi = m - 1; else if (pc > chi[m]) lo = m + 1; else { in = 1; break; } }
                if (!in) {
                    uint32_t h = (pc * 2654435761u) >> 20;
                    while (cseen[h] && cseen[h] != pc) h = (h + 1) & 0xfff;
                    if (!cseen[h] && cns < 4000) {
                        cseen[h] = pc; cns++;
                        fprintf(stderr, "[outside-code] pc 0x%08x from 0x%08x rp 0x%08x ic %ld\n", pc, cprev, env->rp, frn_ic);
                    }
                }
            }
            cprev = pc;
        }
    }
    /* FRN_STOCK_EXEC=1 | lo-hi[,lo-hi...] (hex): report each distinct point where the main CPU
     * starts executing inside the given code ranges, coming from outside them (a call, jump or
     * return into stock code). "1" = the stock image's code outside the boot block:
     * 0x10008000-0x100F0000 and 0x10100000-0x10622400 (the recompiled firmware links above). For the
     * recompiled firmware this lists the stock code it still runs; data reads are not reported. */
    if (env->board_main) {
        static int si = 0, sn = 0; static uint32_t slo[8], shi[8], sprev;
        static uint32_t seen[1 << 16]; static int nseen;
        if (!si) {
            si = 1; const char *s = getenv("FRN_STOCK_EXEC");
            if (s && !strcmp(s, "1")) {
                slo[0] = 0x10008000u; shi[0] = 0x100F0000u; slo[1] = 0x10100000u; shi[1] = 0x10622400u; sn = 2;
            } else while (s && *s && sn < 8) {
                char *e; slo[sn] = (uint32_t)strtoul(s, &e, 16);
                if (*e != '-') break;
                shi[sn++] = (uint32_t)strtoul(e + 1, &e, 16);
                s = (*e == ',') ? e + 1 : NULL;
            }
        }
        if (sn) {
            uint32_t pc = env->pc; int in = 0, was = 0;
            for (int i = 0; i < sn; i++) {
                in |= pc - slo[i] < shi[i] - slo[i];
                was |= sprev - slo[i] < shi[i] - slo[i];
            }
            if (in && !was) {
                uint32_t h = (pc * 2654435761u) >> 16;
                while (seen[h] && seen[h] != pc) h = (h + 1) & 0xffff;
                if (!seen[h] && nseen < 60000) {
                    seen[h] = pc; nseen++;
                    fprintf(stderr, "[stock-exec] enter 0x%08x from 0x%08x rp 0x%08x ic %ld\n", pc, sprev, env->rp, frn_ic);
                }
            }
            sprev = pc;
        }
    }
    /* FRN_PCLOG=<hex>: print ic + r4..r7 every time PC hits <hex> (function entry logger).
     * The LAST line before a derail is the fatal invocation's incoming args. */
    { static int pl=0; static uint32_t plpc=0;
      if (!pl){ pl=1; const char*s=getenv("FRN_PCLOG"); if(s) plpc=(uint32_t)strtoul(s,NULL,16); }
      if (plpc && env->pc==plpc){
        fprintf(stderr,"[pclog] ic=%ld pc=%08x r4=%08x r5=%08x r6=%08x r7=%08x rp=%08x r0=%08x r1=%08x r11=%08x",
                frn_ic, env->pc, env->regs[4], env->regs[5], env->regs[6], env->regs[7], env->rp,
                env->regs[0], env->regs[1], env->regs[11]);
        if (getenv("FRN_PCLOG_R11")) fprintf(stderr, " *r11=%08x", rd32(env, env->regs[11]));
        /* FRN_PCLOG_MEM=off[,off...]: also dump *(r4+off) for each (hex offsets, may be signed). */
        const char *mm=getenv("FRN_PCLOG_MEM");
        while(mm&&*mm){ char*e; long off=strtol(mm,&e,16); if(e==mm)break;
          uint32_t a=env->regs[4]+(uint32_t)off; fprintf(stderr," [r4+%lx=@%08x]=%08x",off,a,rd32(env,a));
          mm=(*e==',')?e+1:e; }
        /* FRN_PCLOG_ABS=hexaddr[,hexaddr...]: dump absolute memory words too. */
        const char *ma=getenv("FRN_PCLOG_ABS");
        while(ma&&*ma){ char*e; uint32_t a=(uint32_t)strtoul(ma,&e,16); if(e==ma)break;
          fprintf(stderr," [@%08x]=%08x",a,rd32(env,a)); ma=(*e==',')?e+1:e; }
        fprintf(stderr,"\n"); } }
    if (!frn_tr_ready) {
        frn_trace_setup();
    }
    if (!env->delay_armed) {       /* instruction boundary (not a delay slot) */
        if (frn_clk_mode == 1) {   /* FRN_CLOCK=calls: run every time consumer once per tick owed */
            long n_ = frn_clk_owed; frn_clk_owed = 0;
            for (long t_ = 0; t_ < n_; t_++) {
                frn_clk++;
                frn_timer_tick(env); frn_fire_tick(env);
                frn_dev_tick(env);
            }
        } else {
            frn_timer_tick(env);
            frn_fire_tick(env);
        }
        frn_deliver(env);          /* may set env->pc to an ISR handler */
        frn_wake_inject(env);      /* diagnostic: post a chosen eventflag from idle */
        frn_poke_tick(env);        /* diagnostic: one-shot/periodic memory writes from idle */
        /* FRN_TCB_DUMP=<file>: once settled in the idle task, dump the uITRON TCB array
         * (0x6a001be8, stride 0x44) so stock-vs-cand task states can be diffed to find a deadlock. */
        { static int td=0; static long tc=0; const char *tf; static long ic_gate=-1;
          if (ic_gate<0) { const char *g=getenv("FRN_TCB_DUMP_IC"); ic_gate = g?strtol(g,NULL,0):0; }
          /* if FRN_TCB_DUMP_IC is set: fire at ic>=gate at ANY pc (system may be stuck
           * spinning outside the idle task). Else: old idle-pc + tc>3000 behavior. */
          int at_idle = (env->pc==0x10491512u || env->pc==0x1000f530u);
          int fire = (ic_gate>0) ? ((uint64_t)frn_ic >= (uint64_t)ic_gate)
                                 : (at_idle && (tc++ > 3000));
          if (!td && (tf=getenv("FRN_TCB_DUMP")) && fire) { td=1;
              FILE *tfp=fopen(tf,"wb");
              /* dump from the flag-CB region (0x6a000fb0) through the TCB array so flag CBs
               * AND TCBs are captured in one snapshot. */
              if (tfp){ for (uint32_t a=0x6a000fb0u; a<0x6a001be8u+0x3100u; a+=4){ uint32_t v=rd32(env,a); uint8_t b[4]={v>>24,v>>16,v>>8,v}; fwrite(b,1,4,tfp);} fclose(tfp);
                fprintf(stderr,"[tcb] dumped flagCB+TCB (base 0x6a000fb0) to %s at ic=%lld pc=%08x\n", tf, (long long)frn_ic, env->pc); }
              fflush(NULL); exit(0); } }
    }
    frn_snapshot(env);
    uint32_t pc = env->pc;
    /* FRN_POKE=pc:reg:val[,pc:reg:val...] — force register `reg` to `val` just BEFORE the
     * instruction at `pc` executes. Used to prove whether a specific register value is
     * load-bearing (e.g. simulate a recompiled callee's lost live-out in the stock firmware). */
    {
        static int fp_n = -2; static uint32_t fp_pc[8], fp_val[8]; static int fp_reg[8];
        if (fp_n == -2) {
            fp_n = 0; const char *s = getenv("FRN_POKE");
            while (s && *s && fp_n < 8) {
                unsigned long a, rg, v;
                if (sscanf(s, "%lx:%lu:%lx", &a, &rg, &v) == 3) {
                    fp_pc[fp_n] = (uint32_t)a; fp_reg[fp_n] = (int)rg; fp_val[fp_n] = (uint32_t)v; fp_n++;
                }
                s = strchr(s, ','); if (s) s++;
            }
        }
        for (int i = 0; i < fp_n; i++)
            if (pc == fp_pc[i]) r[fp_reg[i]] = fp_val[i];
    }
    { /* FRN_SPWATCH=1: halt the instant sp goes wild (>=0xa0000000, above RAM), printing the LIVE pc
       * + regs + the fa backtrace if available. Catches the exact instruction that corrupts sp. */
      static int spw = -1; if (spw < 0) spw = getenv("FRN_SPWATCH") ? 1 : 0;
      if (spw && r[15] >= 0xa0000000u) {
        fprintf(stderr, "\n[SPWATCH] *** sp went wild: sp=0x%08x at LIVE pc=0x%08x rp=0x%08x ***\n"
          "          r4=%08x r5=%08x r6=%08x r7=%08x r8=%08x r14=%08x\n",
          r[15], pc, env->rp, r[4],r[5],r[6],r[7],r[8],r[14]);
        if (fa_on == 1 && fa_sp > 0)
          for (int k = fa_sp - 1; k >= 0 && k >= fa_sp - 14; k--)
            fprintf(stderr, "          [%2d] ret=0x%08x sp@call=0x%08x\n", k, fa_stack[k].ret, fa_stack[k].sp);
        fflush(NULL); exit(0);
      }
    }
    /* FRN_JMPIN=lo-hi (hex): catch the control transfer that first enters [lo,hi) from
     * outside it — the wild-jump source. Logs prev pc/rp/regs + the fa backtrace, then exits. */
    { static long ji=-1; static uint32_t jlo,jhi,prev; static uint32_t last_ivar3;
      if (ji<0){ const char *s=getenv("FRN_JMPIN"); if(s){ unsigned long a,b; if(sscanf(s,"%lx-%lx",&a,&b)==2){jlo=a;jhi=b;ji=1;} else ji=0;} else ji=0; }
      /* FRN_IVAR3PC=hex: track r4 (=cls_105b7994_new return / iVar3) at this pc each time */
      { static long ip=-1; static uint32_t ipc; if(ip<0){const char*s=getenv("FRN_IVAR3PC"); ipc=s?strtoul(s,NULL,16):0; ip=ipc?1:0;}
        if(ip==1 && pc==ipc) last_ivar3=r[4]; }
      if (ji==1){
        int in = (pc>=jlo && pc<jhi), pin = (prev>=jlo && prev<jhi);
        int nonadj = (prev > pc ? prev-pc : pc-prev) > 16;  /* real jump, not linear fall-through */
        if (in && !pin && prev!=0 && nonadj){
          fprintf(stderr,"\n[JMPIN] *** entered [%08x,%08x): from prev pc=0x%08x -> pc=0x%08x rp=0x%08x ***\n"
            "   r0=%08x r1=%08x r2=%08x r4=%08x r5=%08x r8=%08x r12=%08x r13=%08x r14=%08x r15=%08x\n",
            jlo,jhi,prev,pc,env->rp,r[0],r[1],r[2],r[4],r[5],r[8],r[12],r[13],r[14],r[15]);
          if (fa_on==1 && fa_sp>0) for(int k=fa_sp-1;k>=0 && k>=fa_sp-16;k--)
            fprintf(stderr,"   [%2d] ret=0x%08x sp@call=0x%08x\n",k,fa_stack[k].ret,fa_stack[k].sp);
          /* dump 0x40 bytes of stack at sp (r15) to recover caller locals like iVar3 */
          { uint32_t sp0=env->regs[15]; fprintf(stderr,"   stack@sp:");
            for(int w=0; w<16; w++){ uint32_t a=sp0+w*4;
              if(a>=0x80000000u && a<0x90000000u) fprintf(stderr," [%02x]=%08x", w*4, cpu_ldl_be_data(env,a)); }
            fprintf(stderr,"\n"); }
          /* report tracked iVar3 (cls_105b7994_new return) and its vtable field */
          /* dump pool-4 free-block header at 0x80200000 (free-list head): [0]next [4]? [8]idx [c]SIZE */
          { uint32_t fb=0x80200000u; fprintf(stderr,"   pool4 freeblk@0x%08x:", fb);
            for(int w=0; w<6; w++) fprintf(stderr," [%x]=%08x", w*4, cpu_ldl_be_data(env,fb+w*4));
            uint32_t head=cpu_ldl_be_data(env,0x6a0004acu);
            fprintf(stderr,"  ctrl:head=0x%08x size@head+0xc=0x%08x\n", head,
              (head>=0x80000000u&&head<0x90000000u)?cpu_ldl_be_data(env,head+0xc):0); }
          { uint32_t iv=last_ivar3; fprintf(stderr,"   iVar3=0x%08x", iv);
            if(iv>=0x80000000u && iv<0x90000000u){ uint32_t vt=cpu_ldl_be_data(env,iv+0x10);
              fprintf(stderr,"  *(iVar3+0x10)[vtable]=0x%08x", vt);
              if(vt>=0x10000000u && vt<0x10900000u) fprintf(stderr,"  vtable[3].fn=*(vt+0x1c)=0x%08x", cpu_ldl_be_data(env,vt+0x1c)); }
            else fprintf(stderr,"  (NULL or non-SDRAM -> cls_105b7994_new returned bad)");
            fprintf(stderr,"\n"); }
          fflush(NULL); exit(0);
        }
        prev = pc;
      } }
    fa_step(pc, r);
    ft_step(env, pc);
    if (frn_clk_mode != 1) frn_dev_tick(env);         /* image/capture engines, companion messages */
    frn_input_step(env, pc);                          /* FRN_INPUT: state-triggered keys */
    { /* FRN_DUMP_REG: once at ic 120M, dump the companion response registry (0x80048318, 255 ptrs)
       * so candidate vs stock can be diffed for a DROPPED handler registration. */
      static int _rd=-1; if(_rd<0) _rd=getenv("FRN_DUMP_REG")?0:1;
      if(_rd==0 && frn_ic>=120000000){ _rd=1;
        fprintf(stderr,"[reg] companion response registry @0x80048318:\n");
        for(uint32_t i=0;i<256;i++){ uint32_t v=cpu_ldl_be_data(env,0x80048318+i*4);
          if(v) fprintf(stderr,"  [%3u/0x%02x%s] = 0x%08x\n", i, i, (i>=0x40&&i<=0x5a)?"=letter":"", v); }
        fflush(NULL);
      }
    }
    if (pc==0x107F7198u && env->regs[5]==0x16 && getenv("FRN_DUMP_NOTIFY")) {
        uint32_t o=env->regs[4], base=o+0x1ac+0x16*16;
        for(int j=0;j<2;j++){ uint32_t sl=cpu_ldl_be_data(env, base+j*4);
            uint32_t vt=sl?cpu_ldl_be_data(env,sl):0, fn2=vt?cpu_ldl_be_data(env,vt+0x14):0, fn3=vt?cpu_ldl_be_data(env,vt+0x1c):0;
            fprintf(stderr,"[notify] settingsobj=0x%08x slot%d(@0x%08x)=0x%08x vtbl=0x%08x vt[2].fn=0x%08x vt[3].fn=0x%08x\n",o,j,base+j*4,sl,vt,fn2,fn3); }
        fflush(NULL);
    }
    frn_hist_tick(pc);
    /* Full execution + memory trace (windowed). */
    if (unlikely(frn_ft_on < 0)) frn_ft_init();
    if (unlikely(frn_clk_mode < 0)) frn_clk_init();
    frn_ic++;   /* always: also the reload-timer time base (frn_tmr_*) unless FRN_CLOCK=calls */
    if (frn_clk_mode == 1) {                          /* idle runs on instructions; elsewhere 1 per E */
        if (frn_ld16(env, frn_clk_taskvar) == 0) frn_clk_owed++;
        else if (++frn_clk_ecnt >= frn_clk_e) { frn_clk_ecnt = 0; frn_clk_owed++; }
    }
    frn_frames_step();
    if (frn_ft_on) {
        if (frn_ft_pcstart && !frn_ft_started && pc == frn_ft_pcstart) {
            frn_ft_started = 1; frn_ft_from = frn_ic; frn_ft_to = frn_ic + frn_ft_win;
        }
        if (frn_ft_go && !frn_ft_started && (frn_ic & 0xfffff) == 0 && access(frn_ft_go, F_OK) == 0) {
            frn_ft_started = 1; frn_ft_from = frn_ic; frn_ft_to = frn_ic + frn_ft_win;
            fprintf(stderr, "[ft] FRN_FT_GO: window starts at ic %ld\n", frn_ic);
        }
        frn_ft_active = (frn_ic >= frn_ft_from &&
                         (frn_ft_to == 0 || frn_ic <= frn_ft_to) &&
                         (!frn_ft_pcstart || frn_ft_started));
        if (frn_ft_active && frn_ft_fn) {
            if (frn_ft_is_func(pc))
                fprintf(frn_ft_fp, "%ld F=0x%08x r4=%08x r5=%08x r6=%08x rp=%08x\n",
                        frn_ic, pc, r[4], r[5], r[6], env->rp);
            frn_ft_active = 0;   /* function-entry mode: no per-instruction or memory lines */
        } else if (frn_ft_active) {
            if (frn_ft_fullregs)
                fprintf(frn_ft_fp, "%ld PC=0x%08x r0=%08x r1=%08x r2=%08x r3=%08x r4=%08x r5=%08x r6=%08x r7=%08x r8=%08x r9=%08x r10=%08x r11=%08x r12=%08x r13=%08x r14=%08x r15=%08x\n",
                        frn_ic, pc, r[0],r[1],r[2],r[3],r[4],r[5],r[6],r[7],r[8],r[9],r[10],r[11],r[12],r[13],r[14],r[15]);
            else
                fprintf(frn_ft_fp, "%ld PC=0x%08x r4=%08x r5=%08x r8=%08x r13=%08x r15=%08x ilm=%u\n",
                        frn_ic, pc, r[4], r[5], r[8], r[13], r[15], env->ilm);  /* r15=SP: lets wdiff filter stack writes; ilm for dispatch-mask diag */
        }
    }
    /* FRN_LOG_USER: holistic handover map — log every transition of the live S-flag
     * (env->sf): 0->1 = entry to USER mode (userland handover), 1->0 = back to system.
     * If sf never becomes 1, the kernel never hands any task to userland (the root). */
    { static int lu = -1; if (lu < 0) lu = getenv("FRN_LOG_USER") ? 1 : 0;
      if (lu) { static int prev = -1; static int n = 0;
        int cur = (int)(env->sf & 1);
        if (cur != prev) {
            if (n++ < 60) fprintf(frn_tr_out?frn_tr_out:stderr,
                "[user] sf %d->%d at pc=0x%08x curtask=0x%08x\n", prev<0?0:prev, cur, pc,
                cpu_ldl_be_data(env, 0x6a003758u));
            prev = cur;
        }
      } }
    /* FRN_LOG_FLG: log the eventflag id (low16 of *(r4)) at wai_flg/set_flg/clr_flg entry,
     * to discover the REAL ids the firmware waits/sets (e.g. what task23 blocks on). */
    { static int lf = -1; if (lf < 0) lf = getenv("FRN_LOG_FLG") ? 1 : 0;
      /* Kernel semaphore services: twai_sem 0x100113dc (r4 = id, r5 = timeout) and
       * sig_sem 0x10010b38 (r4 = id); rp is the wrapper's caller chain entry. */
      if (lf && (pc == 0x100113dcu || pc == 0x10010b38u))
        fprintf(frn_tr_out ? frn_tr_out : stderr, "[sem] %s id=0x%04x tmo=%d rp~0x%08x\n",
                pc == 0x100113dcu ? "twai" : "sig ", r[4] & 0xffff, pc == 0x100113dcu ? (int)r[5] : 0, env->rp);
      /* Mailbox wrappers: mbx_send_message 0x10459864 (r4 = mailbox object, *r4 low16 = id,
       * r5 = 32-bit message word, r6 = 16-bit tag in its low half) and mbx_receive_message
       * 0x104598e8 (r4 = mailbox object). */
      if (lf && (pc == 0x10459864u || pc == 0x104598e8u)) {
        uint32_t idp = r[4], idw = 0;
        if ((idp >= 0x80000000u && idp < 0x84000000u) || (idp >= 0x6a000000u && idp < 0x6a100000u))
            idw = cpu_ldl_be_data(env, idp);
        if (pc == 0x10459864u)
            fprintf(frn_tr_out ? frn_tr_out : stderr, "[mbx] send id=0x%04x (obj=0x%08x) msg=0x%08x tag=0x%04x from rp~0x%08x\n",
                    (idw >> 16) & 0xffff, idp, r[5], r[6] & 0xffff, env->rp);
        else
            fprintf(frn_tr_out ? frn_tr_out : stderr, "[mbx] recv id=0x%04x (obj=0x%08x) from rp~0x%08x\n",
                    (idw >> 16) & 0xffff, idp, env->rp);
      }
      /* Kernel twai_flg service itself (0x100112a4: r4=flgid, r5=waiptn, r6=wfmode,
       * r7=p_flgptn, timeout on the stack): catches waits that bypass the wrappers. */
      if (lf && pc == 0x100112a4u)
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[flg] twai_flg_svc id=0x%04x pat=0x%08x mode=%u tmo=%d from rp~0x%08x\n",
            r[4] & 0xffff, r[5], r[6], (int)cpu_ldl_be_data(env, r[15]), env->rp);
      if (lf && (pc == 0x10459708u || pc == 0x104596ccu || pc == 0x104596e6u)) {
        uint32_t idp = r[4]; uint32_t idw = 0;
        if (idp >= 0x80000000u && idp < 0x84000000u) idw = cpu_ldl_be_data(env, idp);
        else if (idp >= 0x6a000000u && idp < 0x6a100000u) idw = cpu_ldl_be_data(env, idp);
        const char *nm = pc==0x10459708u?"wai_flg":(pc==0x104596ccu?"set_flg":"clr_flg");
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[flg] %s id=0x%04x (idptr=0x%08x word=0x%08x) pat=0x%08x from rp~0x%08x\n",
            nm, idw & 0xffff, idp, idw, r[5], env->rp);
      } }
    /* FRN_LOG_GATE: log the scheduler-start gate inputs each time rtos_can_dispatch
     * (0x1000e758) or rtos_sched_start_gate (0x1000d208) runs, to see whether the gate
     * ever passes (ret 0) and which term fails. FR is big-endian. */
    { static int lg = -1; if (lg < 0) lg = getenv("FRN_LOG_GATE") ? 1 : 0;
      if (lg && (pc == 0x1000e758u || pc == 0x1000d208u)) {
        /* log ONLY on state change (ctxp/d4d/d4f/aa8), with a repeat count, so the
         * tight idle spin collapses to transitions. Cap distinct prints at 4000. */
        static int np; static uint64_t lastkey = ~0ull; static long reps; static uint32_t lastpc;
        uint32_t ctxp = cpu_ldl_be_data(env, 0x6a003774u);
        uint8_t d4d = 0, d4f = 0;
        if ((ctxp >= 0x6a000000u && ctxp < 0x6a100000u) ||
            (ctxp >= 0x80000000u && ctxp < 0x90000000u) ||
            (ctxp < 0x00100000u)) {          /* also low internal SRAM (0x870c lives here) */
            d4d = cpu_ldub_data(env, ctxp + 0x4d);
            d4f = cpu_ldub_data(env, ctxp + 0x4f);
        }
        uint8_t aa8 = cpu_ldub_data(env, 0x6a003aa8u);
        int d3a2 = (d4d == 0x1f && (d4f & 0x30) == 0x30) ? 0 : 1;
        int gate = (d3a2 != 0 || aa8 != 0) ? 1 : 0;
        uint64_t key = ((uint64_t)ctxp << 24) ^ ((uint64_t)d4d << 16) ^ ((uint64_t)d4f << 8) ^ aa8 ^ ((uint64_t)(pc & 0xffff) << 40);
        if (key != lastkey) {
            if (reps > 1) fprintf(frn_tr_out ? frn_tr_out : stderr, "[gate]   (x%ld repeats of prev)\n", reps);
            lastkey = key; reps = 1; lastpc = pc;
            if (np++ < 4000)
                fprintf(frn_tr_out ? frn_tr_out : stderr,
                    "[gate] %s ctx=0x%08x +0x4d=0x%02x +0x4f=0x%02x aa8=0x%02x d3a2=%d gate=%d %s from rp~0x%08x\n",
                    pc==0x1000e758u?"can_dispatch":"sched_start", ctxp, d4d, d4f, aa8, d3a2, gate,
                    gate? "IDLE":"SCHEDULE", env->rp);
        } else { reps++; (void)lastpc; }
      } }
    /* FRN_SET38=1: at the task frame-builder FUN_1000d3fe(entry=r4, sp=r5), set the
     * task's TCB+0x38 (resume fn, which cre_tsk never sets) = its ENTRY (r4), so the
     * dispatcher chain-walk resumes the sub-task into its body (first-run dispatch)
     * instead of calling NULL. Finds id by matching sp against SP-array 0x6a0018c0.
     * Skips id6 (garbage SP). Build: faithful first-run resume for sub-tasks. */
    { static int s38 = -1; if (s38 < 0) s38 = getenv("FRN_SET38") ? 1 : 0;
      if (s38 && pc == 0x1000d3feu) {
        uint32_t entry = r[4], sp = r[5];
        for (uint32_t id = 0; id < 34; id++) {
            if (id == 6) continue;
            uint32_t slot = cpu_ldl_be_data(env, 0x6a0018c0u + id * 4);
            if (slot == sp && sp >= 0x6a000000u) {
                uint32_t tcb38 = 0x6a001be8u + id * 0x44u + 0x38u;
                cpu_stl_be_data(env, tcb38, entry);
                static int nn; if (nn++ < 40) fprintf(frn_tr_out?frn_tr_out:stderr,
                    "[set38] task%u TCB+0x38 <- entry 0x%08x (sp 0x%08x)\n", id, entry, sp);
                break;
            }
        }
      } }
    /* FRN_LOG_TEXT: dump the string drawn by glyph_draw FUN_10492fde (r5 = char*),
     * to capture the ACTUAL menu text the firmware renders (e.g. "Date Adjust"),
     * independent of whether the pixel composite reaches a scanout surface. */
    { static int lt = -1; if (lt < 0) lt = getenv("FRN_LOG_TEXT") ? 1 : 0;
      if (lt && pc == 0x10492fdeu) {
        static int n;
        if (n++ < 300) {
            uint32_t sp = r[5]; char s[80]; int k = 0;
            if (sp >= 0x10000000u && sp < 0x90000000u) {
                for (; k < 79; k++) { uint8_t c = cpu_ldub_data(env, sp + k); if (!c) break;
                    s[k] = (c >= 0x20 && c < 0x7f) ? (char)c : '.'; }
            }
            s[k] = 0;
            if (k > 0) fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[text] glyph_draw r4=0x%08x str@0x%08x = \"%s\"\n", r[4], sp, s);
        }
      } }
    /* FRN_LOG_DRAW: count the natural-boot render-path milestones to find where the
     * app-main-synchronous draw bails. r4 = first arg (the screen-mgr obj). */
    { static int ld = -1; if (ld < 0) ld = getenv("FRN_LOG_DRAW") ? 1 : 0;
      if (ld) {
        static long c_disp, c_vis, c_mark, c_draw; static int shown;
        if (pc == 0x10467a3eu) c_disp++;
        else if (pc == 0x10448a08u) {
            c_vis++;
            uint32_t mgr = r[4]; uint8_t dc = 0;
            if (mgr >= 0x80000000u && mgr < 0x90000000u) dc = cpu_ldub_data(env, mgr + 0xdc);
            if (c_vis <= 12) fprintf(frn_tr_out?frn_tr_out:stderr,
                "[draw] vis_gate mgr=0x%08x +0xdc=0x%02x (0=>can-mark)\n", mgr, dc);
        }
        else if (pc == 0x1044b346u) c_mark++;
        else if (pc == 0x10481298u) c_draw++;
        if (pc == 0x10491510u && !shown) { shown = 1;   /* reached idle: dump the tally */
            fprintf(frn_tr_out?frn_tr_out:stderr,
                "[draw] TALLY at idle: rear_draw_dispatch=%ld vis_gate=%ld mark_visible=%ld draw_substep=%ld\n",
                c_disp, c_vis, c_mark, c_draw);
        }
      } }
    /* FRN_DUMP_CMDH: at cpucom cmd_handler 0x10430554, dump the transaction struct
     * at r9 (fields per error_print: +0=OutCode,+4=InCmd,+8=InSize,+0xc=OutCmd,
     * +0x10=OutSize) so a PASSING txn (code 0x10003) can be compared to the failing
     * Cmd:04 - revealing exactly which field the black-box DSP must supply. */
    if (pc == 0x10430554u && getenv("FRN_DUMP_CMDH")) {
        uint32_t s = env->regs[9];
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[cmdh] r5(code)=0x%08x r9=0x%08x  struct: OutCode=0x%08x InCmd=0x%02x InSize=0x%08x OutCmd=0x%02x OutSize=0x%08x\n",
            env->regs[5], s, cpu_ldl_be_data(env, s), cpu_ldub_data(env, s+4),
            cpu_ldl_be_data(env, s+8), cpu_ldub_data(env, s+0xc), cpu_ldl_be_data(env, s+0x10));
    }
    /* FRN_DUMP_SPI: at cpucom_spi_xfer 0x10465958 entry, dump the LIVE txn (r4) flag
     * objects so the exact completion-flag memory bit (addr+mask) is known. flag obj
     * layout: +0x10 = byte* to the flag memory, +0x1c = mask byte. */
    /* FRN_DUMP_POLL: at spi_poll_complete entry (cand 0x107F8222 / stock 0x10466234),
     * dump the channel obj (ctx+0x18), its vtable (+4), and vtable[10].fn (+0x50) so a
     * mis-built vtable (dropped-arg ctor) shows as a different target across builds. */
    if ((pc == 0x107F8222u || pc == 0x10466234u) && getenv("FRN_DUMP_POLL")) {
        static int _pn=0; if (_pn++ < 8) {
        uint32_t ctx = env->regs[4];
        uint32_t ch  = cpu_ldl_be_data(env, ctx+0x18);
        uint32_t vt  = ch?cpu_ldl_be_data(env, ch+4):0;
        uint32_t fn10= vt?cpu_ldl_be_data(env, vt+0x50):0;
        fprintf(frn_tr_out?frn_tr_out:stderr,
          "[poll] ctx=0x%08x ch(+0x18)=0x%08x vt=0x%08x vt[10].fn=0x%08x\n", ctx, ch, vt, fn10);
        } }
    /* FRN_WATCHCALL=<hexpc>[,<hexpc>...] : log r4..r7 each time any listed pc is hit. */
    { static int _wc_init=0; static uint32_t _wc[16]; static int _wcn=0;
      if (!_wc_init){ _wc_init=1; const char*e=getenv("FRN_WATCHCALL");
        while(e&&*e&&_wcn<16){ _wc[_wcn++]=(uint32_t)strtoul(e,0,16); const char*c=strchr(e,','); if(!c)break; e=c+1; } }
      for(int _i=0;_i<_wcn;_i++) if(pc==_wc[_i]){
        fprintf(frn_tr_out?frn_tr_out:stderr,"[wc] pc=0x%08x r4=0x%08x r5=0x%08x r6=0x%08x r7=0x%08x rp=0x%08x sp=0x%08x\n",
          pc, env->regs[4],env->regs[5],env->regs[6],env->regs[7], env->rp, env->regs[15]); }
    }
    /* FRN_DUMP_MSG (d329): at cpucom_spi_xfer entry, dump the MESSAGE (r5=param_2):
     * byte0(cmd), +8(size=wire out_size), +4(data ptr) and first 6 data bytes. Ground-truths
     * why candidate out_size=0: is offset8 zero here, and which message object. */
    { const char* _mp = getenv("FRN_DUMP_MSG");
      uint32_t _mpc = (_mp && _mp[0]=='0' && (_mp[1]=='x'||_mp[1]=='X')) ? (uint32_t)strtoul(_mp,0,16) : 0x10465958u;
    if (_mp && pc == _mpc) {
        uint32_t m = env->regs[5];
        uint32_t sz = cpu_ldl_be_data(env, m+8);
        uint32_t dp = cpu_ldl_be_data(env, m+4);
        uint8_t b0 = cpu_ldub_data(env, m);
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[msg] obj=0x%08x cmd(byte0)=0x%02x size(+8)=0x%08x dataptr(+4)=0x%08x data=",
            m, b0, sz, dp);
        for (int i=0;i<6 && dp;i++) fprintf(frn_tr_out?frn_tr_out:stderr," %02x", cpu_ldub_data(env, dp+i));
        fprintf(frn_tr_out?frn_tr_out:stderr,"\n");
    } }
    if (pc == 0x10465958u && getenv("FRN_DUMP_SPI")) {
        uint32_t t = env->regs[4];
        uint32_t fa = cpu_ldl_be_data(env, t+0x10), fb = cpu_ldl_be_data(env, t+0x14);
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[spixfer] txn=0x%08x flagA(+0x10)=0x%08x[addr=0x%08x mask=0x%02x] flagB(+0x14)=0x%08x[addr=0x%08x mask=0x%02x] ch=0x%08x\n",
            t, fa, fa?cpu_ldl_be_data(env,fa+0x10):0, fa?cpu_ldub_data(env,fa+0x1c):0,
            fb, fb?cpu_ldl_be_data(env,fb+0x10):0, fb?cpu_ldub_data(env,fb+0x1c):0,
            cpu_ldl_be_data(env, t+0xc));
    }
    /* FRN_DUMP_FLAG: at the per-byte DSP-ready waiter FUN_10465f24 (0x10465f24),
     * dump the flag object it polls (*(txn+0x14)): active(+0x10c), byte-addr(+0x10),
     * mask(+0x1c), and the live byte value - so the handshake flag is known exactly. */
    if ((pc == 0x10465f24u || pc == 0x107F8290u) && getenv("FRN_DUMP_FLAG")) {
        static int _fn=0; if (_fn++>=6) { /* cap */ } else {
        uint32_t t = env->regs[4];
        uint32_t fb = cpu_ldl_be_data(env, t+0x14);
        uint32_t active = fb?cpu_ldl_be_data(env, fb+0x10c):0;
        uint32_t ba = active?cpu_ldl_be_data(env, active+0x10):0;   /* byteaddr is on the SYNC obj */
        uint32_t mask = active?cpu_ldub_data(env, active+0x1c):0;
        uint32_t val = ba?cpu_ldub_data(env, ba):0;
        fprintf(frn_tr_out ? frn_tr_out : stderr,
            "[flag] txn=0x%08x flagB=0x%08x active(+0x10c)=0x%08x byteaddr(+0x10)=0x%08x mask=0x%02x val@addr=0x%02x\n",
            t, fb, active, ba, mask, val);
    } }
    /* FRN_DUMP_TF: at test_flag_clear/set (0x104398ac/0x104398c0), log the EXACT
     * dereference the firmware does - obj(r4), the byte-pointer *(obj+0x10), the
     * mask *(obj+0x1c), and the live byte - so the handshake flag's real binding is
     * ground-truth (no hand offset math). */
    /* FRN_DUMP_DEV2: at dev2 ready-poll FUN_1043fd24 (0x1043fd24), log its status-reg
     * addr *(obj+0x1c), the live byte, and data-reg addr *(obj+0x34) - the device the
     * firmware spins on after CPUCOM POST (looks like a settings EEPROM: cmd 0xe0/0x65 + 16B read). */
    if (pc == 0x1043fd24u && getenv("FRN_DUMP_DEV2")) {
        static int n; if (n++ < 6) { uint32_t o = env->regs[4];
            uint32_t sa = cpu_ldl_be_data(env, o+0x1c), da = cpu_ldl_be_data(env, o+0x34);
            fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[dev2] obj=0x%08x statusreg=0x%08x byte=0x%02x datareg=0x%08x\n",
                o, sa, (sa>=0x40&&sa<0x90000000u)?cpu_ldub_data(env,sa):0xff, da); }
    }
    /* FRN_DUMP_FLG: log set_flag(0x1043986a)/clear_flag(0x10439822) that target
     * 0x50000106 - the main's req bit (addr+mask), to pair with the poller's ack bit. */
    if ((pc == 0x1043986au || pc == 0x10439822u) && getenv("FRN_DUMP_FLG")) {
        uint32_t o = env->regs[4];
        uint32_t ad = cpu_ldl_be_data(env, o+0x10), mk = cpu_ldub_data(env, o+0x1c);
        if (ad == 0x50000106u) { static int n; if (n++ < 20)
            fprintf(frn_tr_out ? frn_tr_out : stderr, "[flg] %s addr=0x%08x mask=0x%02x\n",
                pc==0x1043986au?"SET  ":"CLEAR", ad, mk); }
    }
    if ((pc == 0x104398acu || pc == 0x104398c0u) && getenv("FRN_DUMP_TF")) {
        static int nn; if (nn++ < 60) {
            uint32_t o = env->regs[4];
            uint32_t bp = cpu_ldl_be_data(env, o+0x10);
            uint32_t mask = cpu_ldub_data(env, o+0x1c);
            uint32_t val = (bp>=0x40 && bp<0x90000000u) ? cpu_ldub_data(env, bp) : 0xdead;
            fprintf(frn_tr_out ? frn_tr_out : stderr,
                "[tf] %s obj=0x%08x byteptr=0x%08x mask=0x%02x byte=0x%02x -> %s\n",
                pc==0x104398c0u?"SET ":"CLR ", o, bp, mask, val,
                (val!=0xdead && (val&mask))?"bit-SET":"bit-clear");
        }
    }
    if (frn_tr_watch_n && frn_tr_watched(pc)) {
        static long minr6 = -1;
        if (minr6 < 0) {
            const char *m = getenv("FRN_TRACE_MINR6");
            minr6 = m ? atol(m) : 0;
        }
        static long maxhits = -1, hits;
        if (maxhits < 0) {
            const char *m = getenv("FRN_TRACE_MAXHITS");
            maxhits = m ? atol(m) : 0;   /* 0 = unlimited */
        }
        if ((long)r[6] >= minr6 && (maxhits == 0 || hits < maxhits)) {
            hits++;
            fprintf(frn_tr_out, "[call] 0x%08x  r4=0x%08x r5=0x%08x r6=0x%08x "
                    "r7=0x%08x r8=0x%08x r9=0x%08x r13=0x%08x r14=0x%08x  rp=0x%08x sp=0x%08x\n",
                    pc, r[4], r[5], r[6], r[7], r[8], r[9], r[13], r[14], env->rp, r[15]);
            /* walk the stack for firmware-range return addresses = call chain */
            fprintf(frn_tr_out, "       stack:");
            for (int k = 0; k < 96; k++) {
                uint32_t sv = cpu_ldl_be_data(env, r[15] + k * 4);
                if (sv >= FW_BASE && sv < FW_END) {
                    fprintf(frn_tr_out, " 0x%08x", sv);
                }
            }
            fprintf(frn_tr_out, "\n");
        }
    }
    frn_exec_insn(env);
}

/* FRN_JIT=1, first step: a lean per-instruction loop.  frn_interp_one evaluates dozens of forensic
 * blocks on every instruction -- each guarded by its own static or by a getenv() call (FRN_TCB_DUMP at every
 * instruction boundary, FRN_DUMP_MSG on every instruction).  With none of their knobs set they change no
 * state, so this loop runs only what has effect: the companion stock-code halt, the timer/watch/fire/autotimer
 * ticks, interrupt delivery, wake/poke injection, snapshot, fa/ft/hist (self-guarded), device ticks, input,
 * the instruction count and clock, the frame/FRN_MAXINSN block, and the instruction itself, in the same order.
 * The FRN_ETRACE/FRN_ARITY block is kept as in frn_interp_one: the execution trace is what proves this loop
 * runs the same instructions with the same effects as the default one (frn-perf/validate.sh).
 * frn_lean_ok() selects it only when FRN_JIT is set and none of the skipped blocks' knobs is; otherwise
 * FRN_JIT=1 runs frn_interp_one exactly as the default does, so every diagnostic keeps working. */
static const char *const frn_lean_knobs[] = {
    "FRN_DERAIL", "FRN_NO_REBOOT", "FRN_EXIT_PC", "FRN_CODE_RANGES",
    "FRN_STOCK_EXEC", "FRN_PCLOG", "FRN_TCB_DUMP", "FRN_POKE", "FRN_SPWATCH", "FRN_JMPIN", "FRN_IVAR3PC",
    "FRN_DUMP_REG", "FRN_DUMP_NOTIFY", "FRN_FT", "FRN_LOG_USER", "FRN_LOG_FLG", "FRN_LOG_GATE", "FRN_SET38",
    "FRN_LOG_TEXT", "FRN_LOG_DRAW", "FRN_DUMP_CMDH", "FRN_DUMP_POLL", "FRN_WATCHCALL", "FRN_DUMP_MSG",
    "FRN_DUMP_SPI", "FRN_DUMP_FLAG", "FRN_DUMP_DEV2", "FRN_DUMP_FLG", "FRN_DUMP_TF",
    /* per-instruction hooks inside frn_exec_insn that the lean idle-spin path below skips */
    "FRN_COMP_FIRSTHIT", "FRN_MAIN_FIRSTHIT", "FRN_DISAS_LO", "FRN_GUARD_LO",
    /* hooks the table-dispatched executor (frn_exec_insn_jit) omits, and knob-gated static state inside the
     * opcode chain (its JIT copy is a separate set of statics, so those runs stay on the default copy) */
    "FRN_ICALL_LO", "FRN_TRACE_IRQ", "FRN_INT40_SVC", "FRN_FIX_SETFLG", "FRN_CPUCOM_ACK", "FRN_LOG_UNK", NULL };

static int frn_lean_ok(void)
{
    static int ok = -1;
    if (ok >= 0) return ok;
    const char *j = getenv("FRN_JIT");
    ok = 0;
    if (!j || !*j || !strcmp(j, "0")) return ok;
    frn_trace_setup();                          /* same lazy initialisations the default path performs */
    if (etr_on < 0) etr_init();
    if (frn_ft_on < 0) frn_ft_init();
    for (int i = 0; frn_lean_knobs[i]; i++)        /* (getenv): the getenv macro caches per call site */
        if ((getenv)(frn_lean_knobs[i])) {
            fprintf(stderr, "[frn] FRN_JIT: %s is set, using the full interpreter loop\n", frn_lean_knobs[i]);
            return ok;
        }
    if (frn_tr_watch_n || frn_ft_on) {
        fprintf(stderr, "[frn] FRN_JIT: a trace is active, using the full interpreter loop\n");
        return ok;
    }
    fprintf(stderr, "[frn] FRN_JIT: lean interpreter loop\n");
    return ok = 1;
}

static void frn_interp_lean(CPUFRNState *env)
{
    if (unlikely(!env->board_main && k10d_companion_xrom_base && env->pc < k10d_companion_xrom_base
                 && !k10d_companion_ours_in_ram(env->pc))) {
        fprintf(stderr, "\n[companion] *** STOCK CODE EXECUTED at 0x%05x (rp 0x%05x, ic %llu): the recompiled "
                "companion must not run stock code ***\n", env->pc, env->rp, (unsigned long long)env->icount);
        exit(3);
    }
    if (unlikely(etr_on != 0)) {
        if (etr_on == -2) { if (frn_ic >= etr_from) etr_on = 1; }
        else if (etr_on < 0) etr_init();
        if (etr_on > 0) {
            if (unlikely(ar_on < 0)) ar_init();
            if (ar_on > 0 && etr_pkind && env->pc == etr_ptgt) { if (etr_pkind == 1) ar_push(env, etr_ptgt); else ar_pop(env, 0); }
            etr_step(env); } }
    if (!env->delay_armed) {
        if (frn_clk_mode == 1) {
            long n_ = frn_clk_owed; frn_clk_owed = 0;
            for (long t_ = 0; t_ < n_; t_++) {
                frn_clk++;
                frn_timer_tick(env); frn_fire_tick(env);
                frn_dev_tick_lean(env);
            }
        } else {
            frn_timer_tick(env);
            frn_fire_tick(env);
        }
        frn_deliver_impl(env, 1);
        frn_wake_inject(env);
        frn_poke_tick(env);
    }
    frn_snapshot(env);
    uint32_t pc = env->pc;
    fa_step(pc, env->regs);
    ft_step(env, pc);
    if (frn_clk_mode != 1) frn_dev_tick_lean(env);
    frn_input_step(env, pc);
    frn_hist_tick(pc);
    if (unlikely(frn_clk_mode < 0)) frn_clk_init();
    frn_ic++;
    if (frn_clk_mode == 1) {
        if (frn_ld16(env, frn_clk_taskvar) == 0) frn_clk_owed++;
        else if (++frn_clk_ecnt >= frn_clk_e) { frn_clk_ecnt = 0; frn_clk_owed++; }
    }
    frn_frames_step();
    /* `bra .` (0xe0ff) is the firmware's idle spin: it only sets pc to itself.  frn_exec_insn would
     * fetch it, run its knob-gated hooks (all off here, frn_lean_knobs) and fall through ~40 decode
     * tests to the branch family; skip all that.  Only outside a delay slot (there it would also take
     * the pending jump) and only for a word read from host RAM/ROM (a device fetch keeps its path).
     * The first pass through a spin runs frn_exec_insn normally; it is the repeat that is skipped. */
    {   /* a self-branch leaves pc unchanged, so only a repeated pc is worth the fetch */
        static uint32_t prev_pc = 0xffffffffu;
        uint32_t cur = env->pc;
        if (cur == prev_pc && likely(!env->delay_armed)) {
            const uint8_t *h = frn_host(cur, 2);
            if (h && h[0] == 0xe0 && h[1] == 0xff) return;
        }
        prev_pc = cur;
    }
    frn_exec_insn_jit(env);
}

/* One FR instruction: fetch, decode, execute, and complete a pending delayed branch. Generic FR;
 * the K10D main-board behaviour is in frn_interp_one (before this) and in the rd*_raw / wr*_raw
 * address hooks, which a CPU without the main-board model (board_main = 0) bypasses. */
/* FRN_COMP_FIRSTHIT=N: per companion code address (0xc0000-0xfffff), the time it first executed; at exit,
 * the addresses first executed at or after time N -- the code an event at N woke (with the time). */
static uint64_t *comp_fh; static uint64_t comp_fh_from;
static void comp_fh_dump(void)
{
    for (uint32_t i = 0; i < 0x20000; i++)
        if (comp_fh[i] && comp_fh[i] - 1 >= comp_fh_from)
            fprintf(stderr, "[firsthit] 0x%05x %" PRIu64 "\n", 0xc0000 + 2 * i, comp_fh[i] - 1);
}
static inline void comp_fh_note(CPUFRNState *env, uint32_t pc)
{
    static int on = -1;
    if (on < 0) {
        const char *s = getenv("FRN_COMP_FIRSTHIT");
        on = s != NULL;
        if (on) { comp_fh_from = strtoull(s, NULL, 0); comp_fh = calloc(0x20000, sizeof *comp_fh); atexit(comp_fh_dump); }
    }
    if (!on || env->board_main || pc - 0xc0000u >= 0x40000u) return;
    uint64_t *s = &comp_fh[(pc - 0xc0000u) >> 1];
    if (!*s) *s = (uint64_t)frn_now() + 1;
}

/* FRN_MAIN_FIRSTHIT=N: the same for the main CPU's flash code (0x10000000-0x105fffff), listed as [mfirsthit] */
static uint64_t *main_fh; static uint64_t main_fh_from;
static void main_fh_dump(void)
{
    for (uint32_t i = 0; i < 0x300000; i++)
        if (main_fh[i] && main_fh[i] - 1 >= main_fh_from)
            fprintf(stderr, "[mfirsthit] 0x%08x %" PRIu64 "\n", 0x10000000u + 2 * i, main_fh[i] - 1);
}
static inline void main_fh_note(CPUFRNState *env, uint32_t pc)
{
    static int on = -1;
    if (on < 0) {
        const char *s = getenv("FRN_MAIN_FIRSTHIT");
        on = s != NULL;
        if (on) { main_fh_from = strtoull(s, NULL, 0); main_fh = calloc(0x300000, sizeof *main_fh); atexit(main_fh_dump); }
    }
    if (!on || !env->board_main || pc - 0x10000000u >= 0x600000u) return;
    uint64_t *s = &main_fh[(pc - 0x10000000u) >> 1];
    if (!*s) *s = (uint64_t)frn_now() + 1;
}

#define FRN_EXEC_JIT 0
#define FRN_JL(n)
static void frn_exec_insn(CPUFRNState *env)
{
#include "frn_exec_body.inc"
}
#undef FRN_JL
#undef FRN_EXEC_JIT
/* FRN_JIT=1 copy of the executor (frn_exec_body.inc): same semantics, table-dispatched, no diagnostic hooks */
#define FRN_EXEC_JIT 1
#define FRN_JL(n) frn_jl_##n: __attribute__((unused));   /* labels the table does not target stay quiet */
static void frn_exec_insn_jit(CPUFRNState *env)
{
#include "frn_exec_body.inc"
}
#undef FRN_JL
#undef FRN_EXEC_JIT

/* QEMU entry: one translation block = one call, which interprets a batch of guest
 * instructions (FRN_BATCH, default 64; 1 = the old one-instruction-per-block behaviour).
 * Every instruction still runs all per-instruction hooks (timers, interrupt delivery,
 * traces); batching only removes QEMU's block dispatch between instructions, which cost
 * about as much as the interpretation itself. QEMU regains control after each batch. */
/* A CPU without the K10D main-board model (the companion MCU): its interrupt controller is a device
 * on its own bus that drives ext_irq_vec / ext_irq_level; the request is taken here at an
 * instruction boundary (not in a delay slot) with the FR rule -- I = 1 and ILM > level -- through
 * the TBR vector table, exactly as the main CPU takes its sources (frn_deliver). */
static void frn_take_ext_irq(CPUFRNState *e)
{
    if (e->delay_armed || !e->i_flag || e->ext_irq_level >= 31 || !(e->ilm > e->ext_irq_level)) return;
    uint32_t handler = rd32(e, e->tbr + 0x3FC - e->ext_irq_vec * 4);
    if (!(handler >= e->code_lo && handler < e->code_hi)) return;
    uint32_t saved_ps = pack_ps(e);
    set_sflag(e, 0);
    push32(e, saved_ps);
    push32(e, e->pc);
    e->ilm = e->ext_irq_level;
    e->pc = handler;
}

/* One companion instruction (see HELPER(frn_interp)).  always_inline with a constant `lean`, so the default
 * loop compiles exactly as before and FRN_JIT=1 gets k10d_companion_tick_lean without a per-step test. */
static inline __attribute__((always_inline)) void frn_companion_step(CPUFRNState *c, long *pclog_p, const int lean)
{
    long pclog = *pclog_p;
    c->icount++;
    frn_take_ext_irq(c);
    static long long pcfrom = -1;   /* FRN_COMPANION_PCLOG_FROM=n: start at its instruction n */
    if (pcfrom < 0) { const char *f = getenv("FRN_COMPANION_PCLOG_FROM"); pcfrom = f ? atoll(f) : 0; }
    if (unlikely(pclog > 0) && (long long)c->icount >= pcfrom) {
        pclog--; *pclog_p = pclog;
        fprintf(stderr, "[companion] #%llu pc 0x%05x sp 0x%05x r4 %08x r12 %08x ilm %u i %u\n",
                (unsigned long long)c->icount, c->pc, c->regs[15], c->regs[4], c->regs[12],
                c->ilm, c->i_flag);
    }
    /* the recompiled companion (FRN_COMPANION_XROM) runs only from its extra ROM: an instruction
     * fetched below it is stock code -- a hybrid. This loop calls frn_exec_insn directly, so the
     * check in frn_interp_one never saw the companion; it must be here. */
    if (unlikely(k10d_companion_xrom_base && c->pc < k10d_companion_xrom_base)
        && !k10d_companion_ours_in_ram(c->pc)) {
        fprintf(stderr, "\n[companion] *** STOCK CODE EXECUTED at 0x%05x (rp 0x%05x, ic %llu): the "
                "recompiled companion must not run stock code ***\n", c->pc, c->rp,
                (unsigned long long)c->icount);
        exit(3);
    }
    if (lean) frn_exec_insn_jit(c); else frn_exec_insn(c);   /* one executor copy per mode: chain statics stay shared */
    if (lean) k10d_companion_tick_lean(); else k10d_companion_tick();
}

void HELPER(frn_interp)(CPUFRNState *env)
{
    static int batch = -1;
    if (batch < 0) { const char *b = getenv("FRN_BATCH"); batch = b ? atoi(b) : 64; if (batch < 1) batch = 1; }
    if (env->board_main) {
        frn_main_active = 1;
        frn_main_env_p = env;
        /* with the companion MCU modelled, the main CPU only runs once the companion has powered it
         * (port D bit 0); until then only the companion's time passes */
        if (!k10d_companion_env || k10d_companion_main_power())
        {
            if (frn_lean_ok())
                for (int i = 0; i < batch; i++) { env->icount++; frn_interp_lean(env); }
            else
                for (int i = 0; i < batch; i++) { env->icount++; frn_interp_one(env); }
        }
        if (k10d_companion_env) {
            /* the companion MCU (hw/frn/k10d_companion.c): one instruction per four main ones,
             * stepped here so both stay on the instruction time base (deterministic) */
            static int owed;
            CPUFRNState *c = k10d_companion_env;
            frn_main_active = 0;
            static long pclog = -1;   /* FRN_COMPANION_PCLOG=n: log its first n instructions */
            if (pclog < 0) { const char *pl = getenv("FRN_COMPANION_PCLOG"); pclog = pl ? strtol(pl, NULL, 0) : 0; }
            static int ratio = -1;    /* FRN_COMPANION_RATIO: main instructions per companion one */
            if (ratio < 0) { const char *rr = getenv("FRN_COMPANION_RATIO"); ratio = rr && atoi(rr) > 0 ? atoi(rr) : 4; }
            if (frn_lean_ok())
                for (owed += batch; owed >= ratio; owed -= ratio) frn_companion_step(c, &pclog, 1);
            else
                for (owed += batch; owed >= ratio; owed -= ratio) frn_companion_step(c, &pclog, 0);
            frn_main_active = 1;
        }
        {   /* FRN_PC_SAMPLE=n: print the main CPU's pc every n of its instructions */
            static long long every = -1, next;
            if (every < 0) { const char *v = getenv("FRN_PC_SAMPLE"); every = v ? atoll(v) : 0; next = every; }
            if (every && (long long)env->icount >= next) {
                next += every;
                fprintf(stderr, "[pc] main 0x%08x ic %llu\n", env->pc, (unsigned long long)env->icount);
            }
        }
    } else {
        frn_main_active = 0;
        for (int i = 0; i < batch; i++) { env->icount++; frn_take_ext_irq(env); frn_exec_insn(env); }
        frn_main_active = 1;
    }
}
