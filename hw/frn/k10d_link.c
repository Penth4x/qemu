/*
 * The K10D main CPU's serial link to its companion CPU (or, without the companion model, to the "black-box
 * DSP" message model, k10d_cpucom.c): the CSIO channel at 0x5c004040 (status) / 0x5c004043 (data) and the
 * GPIO handshake byte at 0x50000106. Board bus hooks (hw/frn/k10d_board.c) route the main CPU's accesses
 * here.
 */
#include "qemu/osdep.h"
#include "cpu.h"
#include "accel/tcg/cpu-ldst.h"
#include "target/frn/board.h"
#include "hw/frn/k10d_link.h"
#include "hw/frn/k10d_cpucom.h"
#include "hw/frn/k10d_companion.h"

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


/* the handshake byte (0x50000106) and the data register: the value read, or -1 if not handled here */
static int64_t k10d_link_rd8_impl(CPUFRNState *e, uint32_t a)
{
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
                fprintf(frn_trace_out(),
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
                b = k10d_cpucom_rx(frn_trace_out());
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
                    if (frn_spi_pos == 0) fprintf(frn_trace_out(),
                        "[spi] injected DSP message on Cmd:01 poll #%d (resp0=0x%02x, %d bytes)\n", txn, inj[hit][0], inj_len[hit]);
                } else
                b = (frn_spi_pos < frn_spi_r01_len) ? frn_spi_r01[frn_spi_pos] : 0xff;
            } else {
                b = (frn_spi_pos < frn_spi_reply_len) ? frn_spi_reply[frn_spi_pos] : 0xff;
            }
            if (getenv("FRN_SPI_LOG")) fprintf(frn_trace_out(),
                "[spi] RX byte[%d]=0x%02x (cmd=0x%02x) pc=0x%08x\n", frn_spi_pos, b, cmd, e->pc);
            frn_spi_pos++;
            return b;
        }
    }
    return -1;
}
bool k10d_link_read8(CPUFRNState *e, uint32_t a, uint32_t *v)
{
    int64_t r = k10d_link_rd8_impl(e, a);
    if (r < 0) return false;
    *v = (uint32_t)r;
    return true;
}

/* the status register: the value read, or -1 if not handled here */
static int64_t k10d_link_rd16_impl(CPUFRNState *e, uint32_t a)
{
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
    return -1;
}
bool k10d_link_read16(CPUFRNState *e, uint32_t a, uint32_t *v)
{
    int64_t r = k10d_link_rd16_impl(e, a);
    if (r < 0) return false;
    *v = (uint32_t)r;
    return true;
}

/* after the store: the handshake byte and the data register */
void k10d_link_write8(CPUFRNState *e, uint32_t a, uint32_t v)
{
    if (a == 0x50000106u) {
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
            if (getenv("FRN_SPI_LOG")) fprintf(frn_trace_out(),
                "[spi] TX byte[%d]=0x%02x pc=0x%08x\n", frn_spi_txlen - 1, v & 0xff, e->pc);
        }
    }
}

/* after the store: the status register (transaction start, clock) */
void k10d_link_write16(CPUFRNState *e, uint32_t a, uint32_t v)
{
    if (a == SPI_STATUS) { frn_spi_init(); if (frn_spi_on) {
        if (v & 0x200) { if (getenv("FRN_SPI_LOG")) fprintf(frn_trace_out(),
                "[spi] txn start (status<-0x%04x) reset pos\n", v & 0xffff);
            frn_spi_pos = 0; frn_spi_txlen = 0;
            if (k10d_companion_env) k10d_companion_link_txn_start();
            else k10d_cpucom_txn_start(frn_trace_out()); }
        if (v & 0x100) {
            if (k10d_companion_env) k10d_companion_link_clock();
            else frn_spi_busy = 1;   /* bit8 start -> transfer in progress */
        }
    } }
}
