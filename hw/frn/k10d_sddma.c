/*
 * The K10D's SD block mover: FR60 DMA channel 3 (0xd60), as the SD driver uses it against the SD host's
 * buffer port (0x67000020, hw/frn/k10d.c). Board bus hook (hw/frn/k10d_board.c) starts it on a 16-bit
 * store to 0xd64 with bit 15 set; the SDHC command path flushes a held transfer (k10d_sddma_flush_*).
 */
#include "qemu/osdep.h"
#include "cpu.h"
#include "accel/tcg/cpu-ldst.h"
#include "target/frn/board.h"
#include "hw/frn/k10d_board.h"
#include "hw/frn/k10d_sd.h"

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
        uint32_t v = frn_hw_ld32(e, sfix ? src : src + i);
        frn_hw_st32(e, da, v);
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
void k10d_sddma_flush_read(CPUFRNState *e)  { if (frn_dma_pending == 1) frn_dma_run_pending(e); }
void k10d_sddma_flush_write(CPUFRNState *e) { if (frn_dma_pending == 2) frn_dma_run_pending(e); }

void k10d_sddma_start(CPUFRNState *e)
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
