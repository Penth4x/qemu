/*
 * K10D 0xC0000 companion CPU (body-control FR core) emulator.
 *
 * Bare-metal Fujitsu FR60-family MCU:
 *   0x00000000..0x00000FFF : on-chip I/O (ports, SIO/SPI, timers, ICRs, clock)
 *   0x00007004             : flash/boot mode byte
 *   0x0003C000..0x0003FFFF : 16 KiB internal RAM (SP reset = 0x0003FFFC)
 *   0x000C0000..0x000FFFFF : 256 KiB internal flash ROM (TBR = 0x000FFC00)
 *
 * Peripherals modelled from direct disassembly of FWDC162B.BIN + 0x800000:
 *   - Clock/PLL (0x482..0x484): unlock sequence 0xA5/0x5A sets 0x482 bit 7
 *   - 93C86 1024x16 Microwire EEPROM: Port 2 bit 2 (CS), Port 0 bit 2 (CLK),
 *     bit 1 (DI), bit 0 (DO)
 *   - 4-bit ASIC bus on Port 0 (when EEPROM CS=0): bits 0..3 data, bit 4
 *     nibble select, bit 5 address strobe, bit 6 RD/WR strobe
 *   - Reload timer tick (0x146/0x147 -> vec 54 @ 0x0E3A2C, ICR 0x466)
 *   - CPUCOM timeout reload timer (0x14A..0x14F -> flag bit 4 of 0x14F)
 *   - CPUCOM full-duplex SPI link (0xC0 status RDRF=0x10, 0xC1 data, Port 5
 *     bit 0 = MAIN_REQ -> EIRR 0xD0/ENIR 0xD1 -> vec 37 @ 0x0D58B2,
 *     Port A bit 6 = SUB_BUSY)
 *
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "k10d_subcpu.h"

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#define SUB_ROM_BASE  0x000C0000u
#define SUB_ROM_SIZE  0x00040000u
#define SUB_RAM_BASE  0x0003C000u
#define SUB_RAM_SIZE  0x00004000u
#define SUB_IO_SIZE   0x00001000u
#define SUB_TBR_RESET 0x000FFC00u
#define SUB_M32       0xffffffffu

typedef struct {
    uint32_t r[16];
    uint32_t pc;
    uint32_t rp, tbr, ssp, usp, mdh, mdl, bp, fcr, esr, dbr;
    uint32_t cc_n, cc_z, cc_v, cc_c, sf, i_flag, ilm;
    uint32_t delay_pc;
    int      delay_armed;

    uint8_t  rom[SUB_ROM_SIZE];
    uint8_t  ram[SUB_RAM_SIZE];
    uint8_t  io[SUB_IO_SIZE];
    uint8_t  flcr;            /* 0x00007000 Flash Control/Status (bit 6=RDY, bit 1=WE) */
    uint8_t  reg_7004;        /* 0x00007004 Flash Wait Control */
    int      fl_state;        /* Fujitsu internal flash command state machine */
    int      rom_dirty;
    int      fl_log_n;
    const char *fl_save_path;

    /* 93C86 1024x16 Microwire EEPROM */
    uint16_t eeprom[1024];
    int      ee_state;      /* 0=idle, 1=shift_cmd, 2=shift_out */
    uint32_t ee_shift_in;
    int      ee_in_bits;
    uint16_t ee_shift_out;
    int      ee_out_bits;
    uint8_t  ee_do_bit;
    int      ee_reads;

    /* 4-bit ASIC bus on Port 0 (when Port 2 bit 2 == 0) */
    uint8_t  asic[32];
    uint8_t  asic_sw_row[3];  /* 3-row ASIC switch matrix (reg 1 selected by asic[5] bits 6..4) */
    uint8_t  asic_reg;
    uint8_t  p0_prev;
    uint8_t  port_in[16];     /* external pin levels for GPIO Ports 0..F (used when DDR bit == 0) */
    /* Key-record ring from k10d_display.c / FRN_INPUT (applied to port_in[1] + asic matrix) */
    uint8_t  key_ring[16][9];
    volatile unsigned key_w, key_r;
    uint64_t main_insns;
    uint64_t key_last_main;
    int      key_wake_ticks;  /* fast TBIF pulses on switch change so 0xC0000 debounce scans quickly */

    /* Clock/PLL unlock */
    uint8_t  pll_unlock_prev;
    int      csio_rx_cnt[2];   /* ch0 (0x60/61), ch1 (0x70/71) RX FIFO count */

    /* Reload timer tick (vec 54), ch0..2 (0x4f/57/5f), timebase (0x48c), & CPUCOM timeout (0x14a..0x14f) */
    uint64_t ic;
    int      tick_div;
    int      tick_period;
    int      tick_pending;
    int      rt_div[4];
    int      tb_div;
    int      tb_period;
    uint16_t frt_val;          /* 16-bit free-running timer @ 0x00d8..0x00d9 (mod 0x7d00) */
    int      ccom_tmo_armed;
    int      ccom_tmo_cnt;

    /* SAFOX VIII AF/metering sensor (Port 2.3 reset, ASIC[0x0e] trigger, Port 5.7 active-low ready) */
    int      safox_cnt;
    int      safox_done;

    /* Electromechanical mirror & shutter-charge cam wheel (Port 5.3/5.4 H-bridge / PPG -> ASIC[3] bits 5 & 7) */
    int      cam_pos;          /* 0..359: 0=rest/charged, 0..180=mirror-up, 180..360=mirror-down+charge */
    int      cam_div;

    /* CPUCOM wire bridge */
    uint8_t  main_gpio106;     /* last byte written by main CPU to 0x50000106 */
    int      main_req;         /* main->sub CPUCOM req     (0x50000106.6 -> Port 5 bit 0) */
    int      main_pwr;         /* main->sub power/sync     (0x50000106.5 -> Port 5 bit 1) */
    int      main_busy;        /* main->sub release-inhibit(0x50000106.7 -> Port 5 bit 2) */
    int      sub_busy;         /* sub->main CPUCOM busy    (Port A bit 6 -> 0x50000106.1) */
    int      sub_pwr_ack;      /* sub->main power/sync ack (Port A bit 7 -> 0x50000106.0) */
    uint8_t  main_tx_byte;     /* byte written by main into SPI_DATA (0x5c004043) */
    int      main_tx_loaded;
    uint8_t  sub_tx_byte;      /* byte loaded by sub into 0xC1 */
    int      sub_tx_loaded;
    uint8_t  sub_rx_byte;      /* byte received by sub from main */
    int      sub_rdrf;         /* 0xC0 bit 4 */
    uint8_t  main_rx_byte;     /* byte clocked back to main CPU */
    int      irq31_edge;
    int      irq30_edge;
    int      in_txn;           /* 1 while a multi-byte CPUCOM packet is in flight (main masks vec 31) */
    /* Packet hex logger (FRN_SUBCPU_PKTLOG=1) */
    int      pkt_log_on;
    uint8_t  pkt_m2s[80];
    uint8_t  pkt_s2m[80];
    int      pkt_len;

    /* Diagnostics */
    int      ready;
    int      log_on;
    int      io_log_on;
    uint64_t io_rd_cnt[SUB_IO_SIZE];
    uint64_t io_wr_cnt[SUB_IO_SIZE];
    uint32_t last_pc;
    int      same_pc_cnt;
    uint32_t prev_loop_pc;
} K10dSubCpu;

static K10dSubCpu g_sub;
static int g_sub_enabled = -1;

int k10d_subcpu_enabled(void)
{
    if (g_sub_enabled < 0) {
        const char *e1 = getenv("FRN_SUBCPU");
        const char *e2 = getenv("FRN_SUBCPU_ONLY");
        const char *e3 = getenv("FRN_SUBCPU_ROM");
        if (e1 && atoi(e1) == 0) {
            g_sub_enabled = 0;
        } else {
            g_sub_enabled = ((e1 && atoi(e1) != 0) ||
                             (e2 && atoi(e2) != 0) ||
                             (e3 && *e3)) ? 1 : 0;
        }
    }
    return g_sub_enabled;
}

/* ---- Port 0: 93C86 Microwire EEPROM & 4-bit ASIC bus ---- */
static void sub_eeprom_clock_rise(K10dSubCpu *s, uint8_t p0)
{
    int di = (p0 >> 1) & 1;
    if (s->ee_state == 0) {
        if (di == 1) {
            /* Start bit received */
            s->ee_state = 1;
            s->ee_shift_in = 1;
            s->ee_in_bits = 1;
        }
    } else if (s->ee_state == 1) {
        s->ee_shift_in = (s->ee_shift_in << 1) | (uint32_t)di;
        s->ee_in_bits++;
        /* 93C86 (1024x16): 1 start + 2 opcode + 10 addr = 13 bits for READ (1 10 A9..A0) */
        if (s->ee_in_bits == 13) {
            uint32_t op = (s->ee_shift_in >> 10) & 0x3u;
            uint32_t addr = s->ee_shift_in & 0x3ffu;
            if (op == 2) { /* READ */
                s->ee_shift_out = s->eeprom[addr];
                s->ee_out_bits = 16;
                s->ee_state = 2;
                s->ee_do_bit = 0; /* dummy 0 bit before MSB on 93Cxx */
                s->ee_reads++;
            } else {
                s->ee_state = 0;
            }
        }
    } else if (s->ee_state == 2) {
        if (s->ee_out_bits > 0) {
            s->ee_do_bit = (uint8_t)((s->ee_shift_out >> 15) & 1);
            s->ee_shift_out <<= 1;
            s->ee_out_bits--;
        } else {
            s->ee_do_bit = 0;
        }
    }
}

static void sub_port0_write(K10dSubCpu *s, uint8_t val)
{
    uint8_t prev = s->p0_prev;
    int ee_cs = (s->io[0x02] & 0x04) != 0;

    if (ee_cs) {
        /* 93C86 Microwire bit-bang: CLK = bit 2 (0x04) */
        if (!(prev & 0x04) && (val & 0x04)) {
            sub_eeprom_clock_rise(s, val);
        }
    } else {
        /* 4-bit ASIC bus:
         *  bit 5 (0x20) low->high pulse: latch ASIC register address (bits 0..4)
         *  bit 6 (0x40) low->high pulse while DDR0[3:0] != 0: write nibble */
        if (!(prev & 0x20) && (val & 0x20)) {
            s->asic_reg = prev & 0x1fu;
        }
        if (!(prev & 0x40) && (val & 0x40) && (s->io[0x400] & 0x0fu)) {
            uint8_t r = s->asic_reg & 0x0fu;
            uint8_t nib = prev & 0x0fu;
            int hi_nib = ((s->asic_reg & 0x10u) != 0) || ((prev & 0x10u) != 0);
            if (hi_nib) {
                s->asic[r] = (uint8_t)((s->asic[r] & 0x0fu) | (nib << 4));
            } else {
                s->asic[r] = (uint8_t)((s->asic[r] & 0xf0u) | nib);
            }
            if (r == 0x0eu) {
                /* ASIC[0x0e] write (0x000d073e): start SAFOX VIII integration -> drops Port 5.7 low */
                s->safox_done = 0;
                s->safox_cnt = 40;
            }
        }
    }
    s->p0_prev = val;
    s->io[0x00] = val;
}

static uint8_t sub_port0_read(K10dSubCpu *s)
{
    uint8_t v = s->io[0x00];
    int ee_cs = (s->io[0x02] & 0x04) != 0;

    if (ee_cs) {
        v = (uint8_t)((v & 0xfeu) | (s->ee_do_bit & 1u));
        return v;
    }
    /* 4-bit ASIC bus read: bit 6 (0x40) LOW and DDR0 low nibble == 0 */
    if (!(v & 0x40) && ((s->io[0x400] & 0x0fu) == 0)) {
        uint8_t r = s->asic_reg & 0x0fu;
        int hi_nib = ((s->asic_reg & 0x10u) != 0) || ((v & 0x10u) != 0);
        uint8_t regval = s->asic[r];
        if (r == 1) {
            /* 3-row ASIC switch matrix scanned by configure_timer_channels (0x000e59e4):
             * asic[5] bits 6..4 select active-low row: 0x60=row0 (A[3]), 0x50=row1 (A[4]), 0x30=row2 (A[5]) */
            uint8_t sel = s->asic[5] & 0x70u;
            if (sel == 0x60u)      regval = s->asic_sw_row[0];
            else if (sel == 0x50u) regval = s->asic_sw_row[1];
            else if (sel == 0x30u) regval = s->asic_sw_row[2];
        }
        uint8_t nib = hi_nib ? ((regval >> 4) & 0x0fu) : (regval & 0x0fu);
        return (uint8_t)((v & 0xf0u) | nib);
    }
    /* Idle pull-up on Port 0 input bits (e.g. P0.0 when DDR0.0 == 0 = normal boot, not service jig) */
    return (uint8_t)(v | (~s->io[0x400] & 0x01u));
}

/* ---- Sub-CPU memory bus ---- */
static uint8_t sub_io_rd8(K10dSubCpu *s, uint32_t a)
{
    s->io_rd_cnt[a]++;
    if (a == 0x0000) return sub_port0_read(s);
    if (a == 0x0001 || a == 0x0002 || a == 0x0003 || a == 0x0004 || a == 0x0007 || a == 0x000d) {
        uint8_t ddr = s->io[0x400 + a];
        return (uint8_t)((s->io[a] & ddr) | (s->port_in[a] & ~ddr));
    }
    if (a == 0x0005) {
        uint8_t ddr = s->io[0x405];
        uint8_t v = (uint8_t)(((s->io[0x05] & ddr) | (s->port_in[0x05] & ~ddr)) & 0xf8u);
        if (s->main_req)  v |= 0x01u;
        if (s->main_pwr)  v |= 0x02u;
        if (s->main_busy) v |= 0x04u;
        if (!(ddr & 0x80u) && s->safox_done) v &= ~0x80u;
        return v;
    }
    if (a == 0x000a) {
        uint8_t v = (uint8_t)(s->io[0x0a] & 0x3fu);
        if (s->sub_busy) v |= 0x40u;
        if (s->sub_pwr_ack) v |= 0x80u;
        return v;
    }
    if (a == 0x00d8) return (uint8_t)(s->frt_val >> 8);
    if (a == 0x00d9) return (uint8_t)(s->frt_val & 0xffu);
    if (a == 0x00c0) {
        uint8_t v = (uint8_t)(s->io[0xc0] & ~0x10u);
        if (s->sub_rdrf) v |= 0x10u;
        return v;
    }
    if (a == 0x00c1) {
        s->sub_rdrf = 0;
        return s->sub_rx_byte;
    }
    if (a == 0x0060 || a == 0x0070) {
        /* FR60 CSIO/UART SSR: bit 3 (0x08)=TDRE always ready, bit 4 (0x10)=RDRF */
        int ch = (a == 0x0070) ? 1 : 0;
        uint8_t v = (uint8_t)((s->io[a] & ~0x10u) | 0x08u);
        if (s->csio_rx_cnt[ch] > 0) v |= 0x10u;
        return v;
    }
    if (a == 0x0061 || a == 0x0071) {
        int ch = (a == 0x0071) ? 1 : 0;
        if (s->csio_rx_cnt[ch] > 0) s->csio_rx_cnt[ch]--;
        return 0xffu;
    }
    return s->io[a];
}

static void sub_try_spi_shift(K10dSubCpu *s)
{
    if (!s->main_tx_loaded || !s->sub_tx_loaded || s->sub_busy || !s->main_req) return;
    s->main_rx_byte = s->sub_tx_byte;
    s->sub_rx_byte  = s->main_tx_byte;
    s->sub_rdrf     = 1;
    s->in_txn       = 1;
    s->main_tx_loaded = 0;
    s->sub_tx_loaded  = 0;
    if (s->pkt_log_on && s->pkt_len < (int)sizeof(s->pkt_m2s)) {
        s->pkt_m2s[s->pkt_len] = s->sub_rx_byte;
        s->pkt_s2m[s->pkt_len] = s->main_rx_byte;
        s->pkt_len++;
    }
    if (s->log_on) {
        static int spi_n = 0;
        if (spi_n++ < 160) {
            fprintf(stderr, "[subcpu-spi] #%d main->sub 0x%02x | sub->main 0x%02x (sub_pc=0x%06x)\n",
                    spi_n, s->sub_rx_byte, s->main_rx_byte, s->pc);
        }
    }
}

static void sub_io_wr8(K10dSubCpu *s, uint32_t a, uint8_t v)
{
    s->io_wr_cnt[a]++;
    if (a == 0x0000) {
        sub_port0_write(s, v);
        return;
    }
    if (a == 0x0002) {
        int was_cs = (s->io[0x02] & 0x04) != 0;
        int now_cs = (v & 0x04) != 0;
        if (!was_cs && now_cs) {
            /* EEPROM CS rising edge: reset microwire shift register */
            s->ee_state = 0;
            s->ee_in_bits = 0;
            s->ee_out_bits = 0;
            s->ee_do_bit = 1; /* ready */
        } else if (was_cs && !now_cs) {
            s->ee_state = 0;
        }
        if ((s->io[0x02] & 0x08u) && !(v & 0x08u)) {
            /* Port 2 bit 3 falling edge (0x000d05b8): SAFOX VIII command/reset -> Port 5.7 high */
            s->safox_done = 0;
            s->safox_cnt = 0;
        }
        s->io[0x02] = v;
        return;
    }
    if (a == 0x000a) {
        int old_busy = s->sub_busy;
        int old_pack = s->sub_pwr_ack;
        int new_busy = (v & 0x40) != 0;
        int new_pack = (v & 0x80) != 0;
        if (s->log_on && (new_busy != s->sub_busy || new_pack != s->sub_pwr_ack)) {
            static int p0a_log = 0;
            if (p0a_log++ < 80)
                fprintf(stderr, "[subcpu] ic=%llu P0A busy:%d->%d pack:%d->%d pc=0x%06x\n",
                        (unsigned long long)s->ic, s->sub_busy, new_busy, s->sub_pwr_ack, new_pack, s->pc);
        }
        s->sub_busy = new_busy;
        s->sub_pwr_ack = new_pack;
        s->io[0x0a] = v;
        if (!old_busy && new_busy && !s->main_req && !s->in_txn) {
            /* Sub-CPU initiating a new unsolicited message: rising edge on P0A.6 -> main vec 31.
             * Mid-packet byte handshakes (in_txn==1) are masked by main's cpucom_spi_xfer. */
            s->irq31_edge = 1;
        }
        if (!old_pack && new_pack) {
            /* Sub-CPU capture/release sync pulse: rising edge on P0A.7 -> main vec 30. */
            s->irq30_edge = 1;
        }
        sub_try_spi_shift(s);
        return;
    }
    if (a == 0x004f || a == 0x0057 || a == 0x005f || a == 0x00cf) {
        int k = (a == 0x004f) ? 0 : (a == 0x0057) ? 1 : (a == 0x005f) ? 2 : 3;
        if (v & 0x01u) s->rt_div[k] = 0;
        s->io[a] = v;
        return;
    }
    if (a == 0x0061 || a == 0x0071) {
        /* FR60 CSIO/UART TDR write: queue full-duplex RX byte */
        int ch = (a == 0x0071) ? 1 : 0;
        s->io[a] = v;
        s->csio_rx_cnt[ch]++;
        return;
    }
    if (a == 0x0079 || a == 0x0085) {
        /* FR60 10-bit ADC ADCSH: bit 1 (0x02)=STRT starts conversion -> instant INT (0x40) */
        if (v & 0x02u) {
            v = (uint8_t)((v & ~0x82u) | 0x40u);
            /* Provide healthy full-battery / mid-scale 10-bit ADC sample in ADCR (0x7c/7d or 0x88/89) */
            s->io[a + 3] = 0x03u;
            s->io[a + 4] = 0x00u;
        }
        s->io[a] = v;
        return;
    }
    if (a == 0x00c1) {
        s->sub_tx_byte = v;
        s->sub_tx_loaded = 1;
        s->io[0xc1] = v;
        sub_try_spi_shift(s);
        return;
    }
    if (a == 0x00d1) {
        s->io[0xd1] = v;
        if (v & 0x01u) s->in_txn = 0; /* sub-CPU finished packet and re-armed CPUCOM IRQ */
        return;
    }
    if (a == 0x00d0) {
        /* EIRR: writing 0 clears pending bits */
        s->io[0xd0] &= v;
        return;
    }
    if (a == 0x00d8) {
        s->frt_val = (uint16_t)((s->frt_val & 0x00ffu) | ((uint16_t)v << 8));
        s->io[0xd8] = v;
        return;
    }
    if (a == 0x00d9) {
        s->frt_val = (uint16_t)((s->frt_val & 0xff00u) | v);
        s->io[0xd9] = v;
        return;
    }
    if (a == 0x00ed) {
        /* MB91F36x OCS0: bits 7:6 (IOP1/IOP0) are write-0-to-clear; bits 5:0 are R/W */
        s->io[0xed] = (uint8_t)((s->io[0xed] & (v & 0xc0u)) | (v & 0x3fu));
        return;
    }
    if (a == 0x0147) {
        /* Reload timer tick control/status: clearing bit 4 acks UF */
        s->io[0x147] = v;
        if (!(v & 0x10)) s->tick_pending = 0;
        return;
    }
    if (a == 0x014e || a == 0x014f) {
        s->io[a] = v;
        if (a == 0x014e) {
            if (v == 0) {
                s->ccom_tmo_armed = 0;
                s->io[0x14f] &= ~0x10u;
            } else {
                s->ccom_tmo_armed = 1;
                s->ccom_tmo_cnt = 500000;
                s->io[0x14f] &= ~0x10u;
            }
        }
        return;
    }
    if (a == 0x0483) {
        /* PLL/clock unlock sequence: 0xA5 then 0x5A -> lock ready bit 7 in 0x482 */
        if (s->pll_unlock_prev == 0xa5 && v == 0x5a) {
            s->io[0x482] |= 0x80u;
        }
        s->pll_unlock_prev = v;
        s->io[0x483] = v;
        return;
    }
    s->io[a] = v;
}

static uint32_t sub_rd8(K10dSubCpu *s, uint32_t a)
{
    if (a < SUB_IO_SIZE) return sub_io_rd8(s, a);
    if (a >= SUB_RAM_BASE && a < SUB_RAM_BASE + SUB_RAM_SIZE) {
        return s->ram[a - SUB_RAM_BASE];
    }
    if (a >= SUB_ROM_BASE && a < SUB_ROM_BASE + SUB_ROM_SIZE) {
        return s->rom[a - SUB_ROM_BASE];
    }
    if (a == 0x7000u) return s->flcr | 0x40u; /* RDY always ready */
    if (a == 0x7004u) return s->reg_7004;
    return 0;
}

static void sub_flash_sector_of(uint32_t a, uint32_t *base, uint32_t *len)
{
    /* Fujitsu MB91F36x 256 KiB sector map (from 0x000f897c):
     *   0xC0000: 128K, 0xE0000: 64K, 0xF0000: 16K, 0xF4000: 16K, 0xF8000: 32K */
    if (a < 0x000e0000u)      { *base = 0x000c0000u; *len = 0x20000u; }
    else if (a < 0x000f0000u) { *base = 0x000e0000u; *len = 0x10000u; }
    else if (a < 0x000f4000u) { *base = 0x000f0000u; *len = 0x04000u; }
    else if (a < 0x000f8000u) { *base = 0x000f4000u; *len = 0x04000u; }
    else                      { *base = 0x000f8000u; *len = 0x08000u; }
}

static void sub_flash_save(void)
{
    if (!g_sub.rom_dirty || !g_sub.fl_save_path) return;
    FILE *f = fopen(g_sub.fl_save_path, "wb");
    if (!f) return;
    fwrite(g_sub.rom, 1, SUB_ROM_SIZE, f);
    fclose(f);
    fprintf(stderr, "[subcpu-flash] saved 256 KiB internal flash to '%s'\n", g_sub.fl_save_path);
}

static void sub_flash_wr16(K10dSubCpu *s, uint32_t a, uint16_t d)
{
    if (!(s->flcr & 0x02u)) return; /* WE must be enabled in FLCR (0x7000) */
    uint32_t aa = a & ~1u;
    switch (s->fl_state) {
    case 0: case 3:
        if ((d & 0xffu) == 0xf0u) { s->fl_state = 0; break; }
        s->fl_state = (aa == 0x000d5556u && (d & 0xffu) == 0xaau) ? s->fl_state + 1 : 0;
        break;
    case 1: case 4:
        s->fl_state = (aa == 0x000caaaau && (d & 0xffu) == 0x55u) ? s->fl_state + 1 : 0;
        break;
    case 2:
        if (aa == 0x000d5556u && (d & 0xffu) == 0xa0u) s->fl_state = 10;
        else if (aa == 0x000d5556u && (d & 0xffu) == 0x80u) s->fl_state = 3;
        else s->fl_state = 0;
        break;
    case 5:
        if ((d & 0xffu) == 0x30u) {
            uint32_t sb, sl;
            sub_flash_sector_of(aa, &sb, &sl);
            uint32_t bank = aa & 2u; /* dual interleaved 16-bit banks (+0 and +2) */
            for (uint32_t off = bank; off < sl; off += 4) {
                uint32_t ro = (sb - SUB_ROM_BASE) + off;
                s->rom[ro] = 0xffu;
                s->rom[ro + 1] = 0xffu;
            }
            s->rom_dirty = 1;
            if (s->fl_log_n++ < 40) {
                fprintf(stderr, "[subcpu-flash] sector erase 0x%06x len=0x%x bank=%u\n", sb, sl, bank >> 1);
            }
        }
        s->fl_state = 0;
        break;
    case 10: {
        uint32_t ro = aa - SUB_ROM_BASE;
        s->rom[ro]     &= (uint8_t)(d >> 8);
        s->rom[ro + 1] &= (uint8_t)(d & 0xffu);
        s->rom_dirty = 1;
        s->fl_state = 0;
        break;
    }
    default:
        s->fl_state = 0;
        break;
    }
}

static void sub_wr8(K10dSubCpu *s, uint32_t a, uint32_t v)
{
    uint8_t b = (uint8_t)(v & 0xffu);
    if (a < SUB_IO_SIZE) { sub_io_wr8(s, a, b); return; }
    if (a >= SUB_RAM_BASE && a < SUB_RAM_BASE + SUB_RAM_SIZE) {
        s->ram[a - SUB_RAM_BASE] = b;
        return;
    }
    if (a == 0x7000u) {
        s->flcr = (uint8_t)(b | 0x40u);
        if (!(b & 0x02u)) s->fl_state = 0;
        return;
    }
    if (a == 0x7004u) { s->reg_7004 = b; return; }
}

static uint32_t sub_rd16(K10dSubCpu *s, uint32_t a)
{
    return (sub_rd8(s, a) << 8) | sub_rd8(s, a + 1);
}

static uint32_t sub_rd32(K10dSubCpu *s, uint32_t a)
{
    return (sub_rd8(s, a) << 24) | (sub_rd8(s, a + 1) << 16) |
           (sub_rd8(s, a + 2) << 8) | sub_rd8(s, a + 3);
}

static void sub_wr16(K10dSubCpu *s, uint32_t a, uint32_t v)
{
    if (a >= SUB_ROM_BASE && a < SUB_ROM_BASE + SUB_ROM_SIZE) {
        sub_flash_wr16(s, a, (uint16_t)(v & 0xffffu));
        return;
    }
    sub_wr8(s, a, v >> 8);
    sub_wr8(s, a + 1, v);
}

static void sub_wr32(K10dSubCpu *s, uint32_t a, uint32_t v)
{
    sub_wr8(s, a, v >> 24);
    sub_wr8(s, a + 1, v >> 16);
    sub_wr8(s, a + 2, v >> 8);
    sub_wr8(s, a + 3, v);
}

/* ---- FR60 ALU & status helpers ---- */
static inline int32_t  ss32(uint32_t v) { return (int32_t)v; }
static inline int scarry(uint32_t a, uint32_t b) { return ((uint64_t)a + (uint64_t)b) > SUB_M32; }
static inline int svadd(uint32_t a, uint32_t b) { int64_t r = (int64_t)ss32(a) + (int64_t)ss32(b); return r > 0x7fffffffLL || r < -0x80000000LL; }
static inline int svsub(uint32_t a, uint32_t b) { int64_t r = (int64_t)ss32(a) - (int64_t)ss32(b); return r > 0x7fffffffLL || r < -0x80000000LL; }
static inline uint32_t ssx8(uint32_t v) { v &= 0xffu; return (v & 0x80u) ? (v - 0x100u) : v; }
static inline uint32_t ssext(uint32_t v, int bits)
{
    uint32_t m = 1u << (bits - 1);
    v &= (bits == 32) ? SUB_M32 : ((1u << bits) - 1u);
    return (v & m) ? (v - (m << 1)) : v;
}
static inline void sflags(K10dSubCpu *s, uint64_t res, int w)
{
    uint64_t mask = (w == 64) ? ~0ULL : ((1ULL << w) - 1ULL);
    res &= mask;
    s->cc_n = (res >> (w - 1)) & 1u;
    s->cc_z = (res == 0);
}
static uint32_t spack_ccr(const K10dSubCpu *s)
{
    return (s->sf << 5) | (s->i_flag << 4) | (s->cc_n << 3) |
           (s->cc_z << 2) | (s->cc_v << 1) | s->cc_c;
}
static void sset_sflag(K10dSubCpu *s, uint32_t ns)
{
    ns &= 1u;
    if (ns == s->sf) return;
    if (s->sf == 0) s->ssp = s->r[15]; else s->usp = s->r[15];
    s->sf = ns;
    s->r[15] = (ns == 0) ? s->ssp : s->usp;
}
static void sunpack_ccr(K10dSubCpu *s, uint32_t v)
{
    sset_sflag(s, (v >> 5) & 1u);
    s->i_flag = (v >> 4) & 1u;
    s->cc_n   = (v >> 3) & 1u;
    s->cc_z   = (v >> 2) & 1u;
    s->cc_v   = (v >> 1) & 1u;
    s->cc_c   = v & 1u;
}
static uint32_t spack_ps(const K10dSubCpu *s) { return (s->ilm << 16) | spack_ccr(s); }
static void sunpack_ps(K10dSubCpu *s, uint32_t v) { s->ilm = (v >> 16) & 0x1fu; sunpack_ccr(s, v); }

static uint32_t sget_sr(const K10dSubCpu *s, int idx)
{
    switch (idx) {
    case 0: return s->tbr;  case 1: return s->rp;
    case 2: return s->sf == 0 ? s->r[15] : s->ssp;
    case 3: return s->sf == 1 ? s->r[15] : s->usp;
    case 4: return s->mdh;  case 5: return s->mdl;
    case 6: return s->bp;   case 7: return s->fcr;
    case 8: return s->esr;  case 15: return s->dbr;
    default: return 0;
    }
}
static void sset_sr(K10dSubCpu *s, int idx, uint32_t val)
{
    switch (idx) {
    case 0: s->tbr = val; break;
    case 1: s->rp  = val; break;
    case 2: s->ssp = val; if (s->sf == 0) s->r[15] = val; break;
    case 3: s->usp = val; if (s->sf == 1) s->r[15] = val; break;
    case 4: s->mdh = val; break;
    case 5: s->mdl = val; break;
    case 6: s->bp  = val; break;
    case 7: s->fcr = val; break;
    case 8: s->esr = val; break;
    case 15: s->dbr = val; break;
    default: break;
    }
}
static inline void spush32(K10dSubCpu *s, uint32_t v)
{
    s->r[15] -= 4;
    sub_wr32(s, s->r[15], v);
}
static int scond(const K10dSubCpu *s, int op_b)
{
    switch (op_b) {
    case 0x2: return s->cc_z;
    case 0x3: return !s->cc_z;
    case 0x4: return s->cc_c;
    case 0x5: return !s->cc_c;
    case 0x6: return s->cc_n;
    case 0x7: return !s->cc_n;
    case 0x8: return s->cc_v;
    case 0x9: return !s->cc_v;
    case 0xA: return (s->cc_v ^ s->cc_n) == 1;
    case 0xB: return (s->cc_v ^ s->cc_n) == 0;
    case 0xC: return ((s->cc_v ^ s->cc_n) | s->cc_z) == 1;
    case 0xD: return ((s->cc_v ^ s->cc_n) | s->cc_z) == 0;
    case 0xE: return (s->cc_c | s->cc_z) == 1;
    case 0xF: return (s->cc_c | s->cc_z) == 0;
    default:  return 0;
    }
}
static uint32_t slsr(K10dSubCpu *s, uint32_t val, int sh)
{
    s->cc_c = sh ? ((val >> (sh - 1)) & 1u) : 0u;
    uint32_t r = (sh >= 32) ? 0u : (val >> sh);
    sflags(s, r, 32);
    return r;
}
static uint32_t sasr(K10dSubCpu *s, uint32_t val, int sh)
{
    s->cc_c = sh ? ((val >> (sh - 1)) & 1u) : 0u;
    int32_t sv = ss32(val);
    uint32_t r = (sh >= 32) ? (sv < 0 ? SUB_M32 : 0u) : (uint32_t)(sv >> sh);
    sflags(s, r, 32);
    return r;
}

/* ---- Interrupt delivery ---- */
static void sub_deliver_irqs(K10dSubCpu *s)
{
    if (!s->i_flag) return;

    /* Candidate sources: vec 37 (CPUCOM ext IRQ) and vec 54 (reload timer tick) */
    uint32_t best_vec = 0, best_lev = 0x20;

    /* vec 37: EIRR(0xD0) bit 0 & ENIR(0xD1) bit 0, ICR at 0x440 + (37 - 16) = 0x455 */
    if ((s->io[0xd0] & 0x01) && (s->io[0xd1] & 0x01)) {
        uint32_t lev = s->io[0x455] & 0x1fu;
        if (lev < s->ilm && lev < best_lev) {
            best_lev = lev;
            best_vec = 37;
        }
    }
    /* vec 54: reload timer tick, ICR at 0x440 + (54 - 16) = 0x466 */
    if (s->tick_pending) {
        uint32_t lev = s->io[0x466] & 0x1fu;
        if (lev < s->ilm && lev < best_lev) {
            best_lev = lev;
            best_vec = 54;
        }
    }
    /* vec 62: OCU1 compare match (IOP1=0x80 & IOE1=0x20 in OCS0 @ 0x00ed), ICR @ 0x46e */
    if ((s->io[0xed] & 0x80u) && (s->io[0xed] & 0x20u)) {
        uint32_t lev = s->io[0x46e] & 0x1fu;
        if (lev < s->ilm && lev < best_lev) {
            best_lev = lev;
            best_vec = 62;
        }
    }

    if (!best_vec) return;
    uint32_t handler = sub_rd32(s, s->tbr + 0x3fc - best_vec * 4);
    if (handler < SUB_ROM_BASE || handler >= SUB_ROM_BASE + SUB_ROM_SIZE) return;

    uint32_t saved_ps = spack_ps(s);
    sset_sflag(s, 0);
    spush32(s, saved_ps);
    spush32(s, s->pc);
    s->i_flag = 0;
    s->ilm = best_lev;
    s->pc = handler;
}

/* ---- Single-instruction interpreter ---- */
static void sub_step_one(K10dSubCpu *s)
{
    if (!s->delay_armed) {
        /* Standard reload timers ch0..3 (TMCSR low byte at 0x4f, 0x57, 0x5f, 0xcf; CNTE/TRG=0x03, UF=0x04) */
        static const uint16_t rt_addr[4] = { 0x04f, 0x057, 0x05f, 0x0cf };
        for (int k = 0; k < 4; k++) {
            if (s->io[rt_addr[k]] & 0x03u) {
                int lim = (k == 3) ? 8000 : 500;
                if (++s->rt_div[k] >= lim) {
                    s->rt_div[k] = 0;
                    s->io[rt_addr[k]] |= 0x04u;
                }
            }
        }
        /* 16-bit free-running timer @ 0x00d8..0x00d9 + OCU0/OCU1 @ 0x00e8..0x00ed */
        if (!(s->io[0xdb] & 0x10u) && (s->ic & 15u) == 0) {
            uint16_t occp0 = ((uint16_t)s->io[0xea] << 8) | s->io[0xeb];
            uint16_t occp1 = ((uint16_t)s->io[0xe8] << 8) | s->io[0xe9];
            uint8_t  ocs0  = s->io[0xed];
            s->frt_val++;
            /* Compare 0 (OCCP0 @ 0x00ea, CST0=0x01, IOP0=0x40; TCCS.MODE=0x08 clears FRT) */
            if ((ocs0 & 0x01u) && s->frt_val == occp0) {
                s->io[0xed] |= 0x40u;
                if (s->io[0xdb] & 0x08u) {
                    s->frt_val = 0;
                }
            }
            /* Compare 1 (OCCP1 @ 0x00e8, CST1=0x02, IOP1=0x80, IOE1=0x20 -> vec 62) */
            if ((ocs0 & 0x02u) && s->frt_val == occp1) {
                s->io[0xed] |= 0x80u;
            }
        }
        /* Timebase timer (0x48c bit 7 = TBIF): wakes standby/polling loops */
        int cur_tb = (s->key_wake_ticks > 0) ? 150000 : s->tb_period;
        if (cur_tb > 0 && ++s->tb_div >= cur_tb) {
            s->tb_div = 0;
            s->io[0x48c] |= 0x80u;
            if (s->key_wake_ticks > 0) s->key_wake_ticks--;
        }
        /* Periodic tick timer (vec 54) */
        if (s->tick_period > 0 && ++s->tick_div >= s->tick_period) {
            s->tick_div = 0;
            if ((s->io[0x466] & 0x1fu) < 0x1fu) {
                s->io[0x147] |= 0x10u;
                s->tick_pending = 1;
            }
        }
        /* SAFOX VIII integration timer -> pulls Port 5 bit 7 low when ready */
        if (s->safox_cnt > 0 && --s->safox_cnt == 0) {
            s->safox_done = 1;
        }
        /* Electromechanical mirror & shutter-charge cam wheel:
         *   Port 5 bits 3:4 active-low H-bridge (PFR5 @ 0x425 muxes PPG0/PPG1 onto bits 3:4):
         *     pin3=0, pin4=1 -> forward; pin3=1, pin4=0 -> reverse; 0,0 -> brake; 1,1 -> coast.
         *   Drives ASIC[3] bit 5 (0x20 = mirror cam switch) and bit 7 (0x80 = charge cam switch). */
        int pin3 = (s->io[0x425] & 0x08u) ? 0 : ((s->io[0x05] & 0x08u) ? 1 : 0);
        int pin4 = (s->io[0x425] & 0x10u) ? 0 : ((s->io[0x05] & 0x10u) ? 1 : 0);
        int motor_fwd = (!pin3 && pin4);
        int motor_rev = (pin3 && !pin4);
        if (motor_fwd) {
            if (++s->cam_div >= 150) {
                s->cam_div = 0;
                if (++s->cam_pos >= 360) s->cam_pos = 0;
            }
        } else if (motor_rev) {
            if (++s->cam_div >= 150) {
                s->cam_div = 0;
                if (s->cam_pos >= 140 && s->cam_pos < 200) s->cam_pos = 180;
                else if (s->cam_pos >= 300) s->cam_pos = 0;
            }
        } else {
            s->cam_div = 0;
        }
        /* Reflect cam switch contacts onto ASIC[3] bits 5 (mirror) and 7 (shutter charge) */
        int mir_lo = (s->cam_pos >= 20 && s->cam_pos < 60) || (s->cam_pos >= 140 && s->cam_pos < 180);
        int chg_hi = (s->cam_pos >= 200 && s->cam_pos < 270) || (s->cam_pos >= 300 && s->cam_pos < 355);
        s->asic[3] = (uint8_t)((s->asic[3] & ~0xa0u) | (mir_lo ? 0u : 0x20u) | (chg_hi ? 0x80u : 0u));
        /* CPUCOM timeout timer (0x14a..0x14f) */
        if (s->ccom_tmo_armed && s->ccom_tmo_cnt > 0) {
            if (--s->ccom_tmo_cnt == 0) {
                s->io[0x14f] |= 0x10u;
            }
        }
        sub_deliver_irqs(s);
    }

    uint32_t pc = s->pc;
    s->ic++;

    if (pc == 0x000d64cau && s->pkt_log_on && s->pkt_len > 0) {
        if (!(s->pkt_m2s[0] == 0x00 && s->pkt_s2m[0] == 0x00)) {
            fprintf(stderr, "[subcpu-pkt] ic=%llu len=%d M->S:", (unsigned long long)s->ic, s->pkt_len);
            for (int k = 0; k < s->pkt_len; k++) fprintf(stderr, " %02x", s->pkt_m2s[k]);
            fprintf(stderr, " | S->M:");
            for (int k = 0; k < s->pkt_len; k++) fprintf(stderr, " %02x", s->pkt_s2m[k]);
            if (s->pkt_s2m[0] >= 0x40 && s->pkt_s2m[0] <= 0x5a)
                fprintf(stderr, " ('%c')", (char)s->pkt_s2m[0]);
            fprintf(stderr, "\n");
        }
        s->pkt_len = 0;
    }
    if (s->log_on && (s->ram[0x30] & 0x02u) == 0) {
        if (pc == 0x000e719au || pc == 0x000ea7fau || pc == 0x000eb184u ||
            pc == 0x000eb706u || pc == 0x000ef872u) {
            static int rlog = 0;
            if (rlog++ < 40) {
                fprintf(stderr, "[subcpu-rel] ic=%llu pc=0x%06x cam=%d 3c003=%02x 3c1e7=%02x 3c1f4=%02x 3c1fe=%02x p5=%02x p0a=%02x\n",
                        (unsigned long long)s->ic, pc, s->cam_pos,
                        s->ram[0x03], s->ram[0x1e7], s->ram[0x1f4], s->ram[0x1fe],
                        s->io[0x05], s->io[0x0a]);
            }
        }
    }
    if (s->log_on) {
        /* Log one-shot boot milestones + every CPUCOM IRQ entry */
        static uint32_t seen_ms = 0;
        int bit = -1;
        if (pc == 0x000e3c42u) bit = 0;
        else if (pc == 0x000e3c88u) bit = 1;
        else if (pc == 0x000e534cu) bit = 2;
        else if (pc == 0x000e579au) bit = 3;
        else if (pc == 0x000e9e8au) bit = 4;
        else if (pc == 0x000e962eu) bit = 5;
        else if (pc == 0x000e59e4u) bit = 6;
        else if (pc == 0x000e3e3eu) bit = 7;
        else if (pc == 0x000e4d52u) bit = 8;
        else if (pc == 0x000e4eaau) bit = 9;
        if (bit >= 0 && !(seen_ms & (1u << bit))) {
            seen_ms |= (1u << bit);
            fprintf(stderr, "[subcpu] ic=%llu milestone pc=0x%06x r4=0x%08x rp=0x%06x ee_reads=%d\n",
                    (unsigned long long)s->ic, pc, s->r[4], s->rp, s->ee_reads);
        } else if (pc == 0x000d5afcu || pc == 0x000e52beu) {
            static int afc_log = 0;
            if (afc_log++ < 120) {
                fprintf(stderr, "[subcpu] ic=%llu CALL pc=0x%06x r4=0x%02x ('%c') rp=0x%06x ENIR=%02x busy=%d main_req=%d\n",
                        (unsigned long long)s->ic, pc, s->r[4] & 0xff,
                        (s->r[4] >= 0x20 && s->r[4] < 0x7f) ? (char)s->r[4] : '.',
                        s->rp, s->io[0xd1], s->sub_busy, s->main_req);
            }
        } else if (pc == 0x000d58b2u || pc == 0x000d5b38u || pc == 0x000d64cau) {
            static int ccom_log = 0;
            if (ccom_log++ < 80) {
                fprintf(stderr, "[subcpu] ic=%llu CPUCOM pc=0x%06x cmd=0x%02x resp=0x%02x in_sz=%u out_sz=%u\n",
                        (unsigned long long)s->ic, pc, s->ram[0x31a], s->ram[0x320],
                        s->ram[0x317], s->ram[0x313]);
            }
        }
    }

    uint32_t w = sub_rd16(s, pc);
    uint32_t pending = s->delay_armed ? s->delay_pc : 0xffffffffu;
    int had_pending = s->delay_armed;
    s->delay_armed = 0;

    uint32_t hi8 = (w >> 8) & 0xffu;
    uint32_t hi4 = (w >> 12) & 0xfu;
    uint32_t t12 = (w >> 4) & 0xfffu;
    int ri = (int)(w & 0xfu);
    int rj = (int)((w >> 4) & 0xfu);
    uint32_t xc = (w >> 4) & 0xfu;
    uint32_t td = w & 0xffu;
    uint32_t op = hi8;
    uint32_t *r = s->r;

    s->pc = pc + 2;

    do {
    if (w == 0x9720) { s->pc = s->rp; break; }
    if (w == 0x9F20) { s->delay_pc = s->rp; s->delay_armed = 1; break; }
    if (w == 0x9730) {
        uint32_t ptr = sub_rd32(s, r[15]); r[15] += 4;
        uint32_t ps  = sub_rd32(s, r[15]); r[15] += 4;
        sunpack_ps(s, ps); s->pc = ptr; break;
    }
    if (w == 0x9FA0) break; /* nop */
    if (w == 0x9F90) { r[15] = r[14] + 4; r[14] = sub_rd32(s, r[15] - 4); break; }
    if (w == 0x0790) { sunpack_ps(s, sub_rd32(s, r[15])); r[15] += 4; break; }
    if (w == 0x1790) { spush32(s, spack_ps(s)); break; }
    if (w == 0x9F60 || w == 0x9F70 || w == 0x9F30) break;

    if (t12 == 0x9F8) { r[ri] = sub_rd32(s, pc + 2); s->pc = pc + 6; break; }
    if (hi8 == 0x9B)  { uint32_t xl = sub_rd16(s, pc + 2); r[ri] = ((xc << 16) | xl) & 0xfffffu; s->pc = pc + 4; break; }
    if (t12 == 0x970) { s->pc = r[ri]; break; }
    if (t12 == 0x9F0) { s->delay_pc = r[ri]; s->delay_armed = 1; break; }
    if (t12 == 0x971) { s->rp = pc + 2; s->pc = r[ri]; break; }
    if (t12 == 0x9F1) { s->rp = pc + 4; s->delay_pc = r[ri]; s->delay_armed = 1; break; }
    if (t12 == 0x070) { r[ri] = sub_rd32(s, r[15]); if (ri != 15) r[15] += 4; break; }
    if (t12 == 0x078) { sset_sr(s, ri, sub_rd32(s, r[15])); r[15] += 4; break; }
    if (t12 == 0x170) { spush32(s, r[ri]); break; }
    if (t12 == 0x178) { spush32(s, sget_sr(s, ri)); break; }
    if (t12 == 0x171) { r[ri] = spack_ps(s); break; }
    if (t12 == 0x071) { sunpack_ps(s, r[ri]); break; }
    if (t12 == 0x974) { int32_t num = ss32(s->mdl), dv = ss32(r[ri]); if (dv) { s->mdl = (uint32_t)(num / dv); s->mdh = (uint32_t)(num % dv); } break; }
    if (t12 == 0x975) { uint32_t num = s->mdl, dv = r[ri]; if (dv) { s->mdl = num / dv; s->mdh = num % dv; } break; }
    if (t12 == 0x976 || t12 == 0x977) break;
    if (t12 == 0x978) { r[ri] = ssext(r[ri], 8); break; }
    if (t12 == 0x979) { r[ri] &= 0xffu; break; }
    if (t12 == 0x97A) { r[ri] = ssext(r[ri], 16); break; }
    if (t12 == 0x97B) { r[ri] &= 0xffffu; break; }
    if (t12 == 0x97C) { int i; uint32_t v = r[ri]; r[ri] = 32; for (i = 0; i < 32; i++) if (!(v & (0x80000000u >> i))) { r[ri] = i; break; } break; }
    if (t12 == 0x97D) { int i; uint32_t v = r[ri]; r[ri] = 32; for (i = 0; i < 32; i++) if (v & (0x80000000u >> i)) { r[ri] = i; break; } break; }

    if (hi4 == 0xE || hi4 == 0xF) {
        int op_b = (int)((w >> 8) & 0xfu);
        int32_t disp = (td & 0x80u) ? ((int32_t)td - 0x100) : (int32_t)td;
        uint32_t target = pc + 2 + (uint32_t)(disp * 2);
        int take = (op_b == 0) || (op_b != 1 && scond(s, op_b));
        if (take) {
            if (hi4 == 0xE) s->pc = target;
            else { s->delay_pc = target; s->delay_armed = 1; }
        }
        break;
    }

    if (op == 0xA6) { uint32_t a = r[ri], b = r[rj]; s->cc_c = scarry(a, b); s->cc_v = svadd(a, b); r[ri] = a + b; sflags(s, r[ri], 32); break; }
    if (op == 0xA4) { uint32_t a = r[ri]; s->cc_c = scarry(a, xc); s->cc_v = svadd(a, xc); r[ri] = a + xc; sflags(s, r[ri], 32); break; }
    if (op == 0xA5) { uint32_t nx = (uint32_t)(-16 + (int)xc), a = r[ri]; s->cc_c = scarry(a, nx); s->cc_v = svadd(a, nx); r[ri] = a + nx; sflags(s, r[ri], 32); break; }
    if (op == 0xA7) {
        uint64_t a = r[ri], b = r[rj], c = s->cc_c, full = a + b + c;
        int64_t sr = (int64_t)ss32((uint32_t)a) + (int64_t)ss32((uint32_t)b) + (int64_t)c;
        s->cc_c = (full > SUB_M32); s->cc_v = (sr > 0x7fffffffLL || sr < -0x80000000LL);
        r[ri] = (uint32_t)full; sflags(s, r[ri], 32); break;
    }
    if (op == 0xA2) { r[ri] += r[rj]; break; }
    if (op == 0xA0) { r[ri] += xc; break; }
    if (op == 0xA1) { r[ri] += (uint32_t)(-16 + (int)xc); break; }
    if (op == 0xAC) { uint32_t a = r[ri], b = r[rj]; s->cc_c = (a < b); s->cc_v = svsub(a, b); r[ri] = a - b; sflags(s, r[ri], 32); break; }
    if (op == 0xAD) {
        uint64_t a = r[ri], b = r[rj], c = s->cc_c;
        int64_t sr = (int64_t)ss32((uint32_t)a) - (int64_t)ss32((uint32_t)b) - (int64_t)c;
        s->cc_c = (a < b + c); s->cc_v = (sr > 0x7fffffffLL || sr < -0x80000000LL);
        r[ri] = (uint32_t)(a - b - c); sflags(s, r[ri], 32); break;
    }
    if (op == 0xAE) { r[ri] -= r[rj]; break; }
    if (op == 0xAA) { uint32_t a = r[ri], b = r[rj]; s->cc_c = (a < b); s->cc_v = svsub(a, b); sflags(s, a - b, 32); break; }
    if (op == 0xA8) { uint32_t a = r[ri]; s->cc_c = (a < xc); s->cc_v = svsub(a, xc); sflags(s, a - xc, 32); break; }
    if (op == 0xA9) { uint32_t nx = (uint32_t)(-16 + (int)xc), a = r[ri]; s->cc_c = (a < nx); s->cc_v = svsub(a, nx); sflags(s, a - nx, 32); break; }

    if (op == 0x82) { r[ri] &= r[rj]; sflags(s, r[ri], 32); break; }
    if (op == 0x84) { uint32_t v = sub_rd32(s, r[ri]) & r[rj]; sub_wr32(s, r[ri], v); sflags(s, v, 32); break; }
    if (op == 0x85) { uint32_t v = (sub_rd16(s, r[ri]) & r[rj]) & 0xffffu; sub_wr16(s, r[ri], v); sflags(s, v, 16); break; }
    if (op == 0x86) { uint32_t v = (sub_rd8(s, r[ri]) & r[rj]) & 0xffu; sub_wr8(s, r[ri], v); sflags(s, v, 8); break; }
    if (op == 0x92) { r[ri] |= r[rj]; sflags(s, r[ri], 32); break; }
    if (op == 0x94) { uint32_t v = sub_rd32(s, r[ri]) | r[rj]; sub_wr32(s, r[ri], v); sflags(s, v, 32); break; }
    if (op == 0x95) { uint32_t v = (sub_rd16(s, r[ri]) | r[rj]) & 0xffffu; sub_wr16(s, r[ri], v); sflags(s, v, 16); break; }
    if (op == 0x96) { uint32_t v = (sub_rd8(s, r[ri]) | r[rj]) & 0xffu; sub_wr8(s, r[ri], v); sflags(s, v, 8); break; }
    if (op == 0x9A) { r[ri] ^= r[rj]; sflags(s, r[ri], 32); break; }
    if (op == 0x9C) { uint32_t v = sub_rd32(s, r[ri]) ^ r[rj]; sub_wr32(s, r[ri], v); sflags(s, v, 32); break; }
    if (op == 0x9D) { uint32_t v = (sub_rd16(s, r[ri]) ^ r[rj]) & 0xffffu; sub_wr16(s, r[ri], v); sflags(s, v, 16); break; }
    if (op == 0x9E) { uint32_t v = (sub_rd8(s, r[ri]) ^ r[rj]) & 0xffu; sub_wr8(s, r[ri], v); sflags(s, v, 8); break; }

    /* Bit ops on memory (FR60: btsth sets N from bit 7 of byte!) */
    if (op == 0x80) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], t & (xc + 0xf0u)); break; }
    if (op == 0x81) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], t & ((xc << 4) + 0x0fu)); break; }
    if (op == 0x90) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], t | (xc & 0x0fu)); break; }
    if (op == 0x91) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], t | ((xc << 4) & 0xf0u)); break; }
    if (op == 0x98) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], (xc ^ t) & 0xffu); break; }
    if (op == 0x99) { uint32_t t = sub_rd8(s, r[ri]); sub_wr8(s, r[ri], ((xc << 4) ^ t) & 0xffu); break; }
    if (op == 0x88) { uint32_t t = sub_rd8(s, r[ri]); sflags(s, (xc & t) & 0x0fu, 8); break; }
    if (op == 0x89) { uint32_t t = sub_rd8(s, r[ri]); sflags(s, ((xc << 4) & t) & 0xffu, 8); break; }

    if (op == 0xAF) { int64_t res = (int64_t)ss32(r[ri]) * (int64_t)ss32(r[rj]); uint64_t u = (uint64_t)res; sflags(s, u, 64); s->mdl = (uint32_t)u; s->mdh = (uint32_t)(u >> 32); s->cc_v = (s->mdh != 0 && s->mdh != SUB_M32); break; }
    if (op == 0xAB) { uint64_t res = (uint64_t)r[ri] * (uint64_t)r[rj]; sflags(s, res, 64); s->mdl = (uint32_t)res; s->mdh = (uint32_t)(res >> 32); s->cc_v = (s->mdh != 0); break; }
    if (op == 0xBF) { uint32_t res = (uint32_t)(ssext(r[ri], 16) * ssext(r[rj], 16)); sflags(s, res, 32); s->mdl = res; break; }
    if (op == 0xBB) { uint32_t res = (r[ri] & 0xffffu) * (r[rj] & 0xffffu); sflags(s, res, 32); s->mdl = res; break; }

    if (op == 0xB6) { int sh = (int)(r[rj] & 0x1fu); s->cc_c = sh ? ((((uint64_t)0x100000000ULL >> sh) & r[ri]) != 0) : 0u; r[ri] = (sh >= 32) ? 0u : (r[ri] << sh); sflags(s, r[ri], 32); break; }
    if (op == 0xB4) { int sh = (int)xc; s->cc_c = sh ? ((((uint64_t)0x100000000ULL >> sh) & r[ri]) != 0) : 0u; r[ri] <<= sh; sflags(s, r[ri], 32); break; }
    if (op == 0xB5) { int sh = (int)(xc + 16); s->cc_c = ((((uint64_t)0x100000000ULL >> sh) & r[ri]) != 0); r[ri] = (sh >= 32) ? 0u : (r[ri] << sh); sflags(s, r[ri], 32); break; }
    if (op == 0xB2) { r[ri] = slsr(s, r[ri], (int)(r[rj] & 0x1fu)); break; }
    if (op == 0xB0) { r[ri] = slsr(s, r[ri], (int)(xc & 0x1fu)); break; }
    if (op == 0xB1) { r[ri] = slsr(s, r[ri], (int)((xc + 16) & 0x1fu)); break; }
    if (op == 0xBA) { r[ri] = sasr(s, r[ri], (int)(r[rj] & 0x1fu)); break; }
    if (op == 0xB8) { r[ri] = sasr(s, r[ri], (int)(xc & 0x1fu)); break; }
    if (op == 0xB9) { r[ri] = sasr(s, r[ri], (int)((xc + 16) & 0x1fu)); break; }

    if (hi4 == 0xC) { r[ri] = (w >> 4) & 0xffu; break; }

    if (op == 0x04) { r[ri] = sub_rd32(s, r[rj]); break; }
    if (op == 0x00) { r[ri] = sub_rd32(s, r[13] + r[rj]); break; }
    if (hi4 == 0x2) { r[ri] = sub_rd32(s, r[14] + ssx8((w >> 4) & 0xffu) * 4); break; }
    if (op == 0x03) { r[ri] = sub_rd32(s, r[15] + xc * 4); break; }
    if (op == 0x05) { r[ri] = sub_rd16(s, r[rj]) & 0xffffu; break; }
    if (op == 0x01) { r[ri] = sub_rd16(s, r[13] + r[rj]) & 0xffffu; break; }
    if (hi4 == 0x4) { r[ri] = sub_rd16(s, r[14] + ssx8((w >> 4) & 0xffu) * 2) & 0xffffu; break; }
    if (op == 0x06) { r[ri] = sub_rd8(s, r[rj]) & 0xffu; break; }
    if (op == 0x02) { r[ri] = sub_rd8(s, r[13] + r[rj]) & 0xffu; break; }
    if (hi4 == 0x6) { r[ri] = sub_rd8(s, r[14] + ssx8((w >> 4) & 0xffu)) & 0xffu; break; }

    if (op == 0x14) { sub_wr32(s, r[rj], r[ri]); break; }
    if (op == 0x10) { sub_wr32(s, r[13] + r[rj], r[ri]); break; }
    if (hi4 == 0x3) { sub_wr32(s, r[14] + ssx8((w >> 4) & 0xffu) * 4, r[ri]); break; }
    if (op == 0x13) { sub_wr32(s, r[15] + xc * 4, r[ri]); break; }
    if (op == 0x15) { sub_wr16(s, r[rj], r[ri]); break; }
    if (op == 0x11) { sub_wr16(s, r[13] + r[rj], r[ri]); break; }
    if (hi4 == 0x5) { sub_wr16(s, r[14] + ssx8((w >> 4) & 0xffu) * 2, r[ri]); break; }
    if (op == 0x16) { sub_wr8(s, r[rj], r[ri]); break; }
    if (op == 0x12) { sub_wr8(s, r[13] + r[rj], r[ri]); break; }
    if (hi4 == 0x7) { sub_wr8(s, r[14] + ssx8((w >> 4) & 0xffu), r[ri]); break; }

    if (op == 0x8B) { r[ri] = r[rj]; break; }
    if (op == 0xB7) { r[ri] = sget_sr(s, rj); break; }
    if (op == 0xB3) { sset_sr(s, rj, r[ri]); break; }

    if ((w >> 11) == 0x1A) { int32_t d = (int32_t)(w & 0x7ffu); if (d & 0x400) d -= 0x800; s->rp = pc + 2; s->pc = pc + 2 + (uint32_t)(d * 2); break; }
    if ((w >> 11) == 0x1B) { int32_t d = (int32_t)(w & 0x7ffu); if (d & 0x400) d -= 0x800; s->rp = pc + 4; s->delay_pc = pc + 2 + (uint32_t)(d * 2); s->delay_armed = 1; break; }

    if (op == 0x1F) {
        uint32_t vec = sub_rd32(s, s->tbr + 0x3fc - td * 4);
        if (vec >= SUB_ROM_BASE && vec < SUB_ROM_BASE + SUB_ROM_SIZE) {
            uint32_t saved_ps = spack_ps(s);
            sset_sflag(s, 0);
            spush32(s, saved_ps);
            spush32(s, pc + 2);
            s->i_flag = 0;
            s->pc = vec;
        }
        break;
    }

    if (op == 0x08) { r[13] = sub_rd32(s, td * 4); break; }
    if (op == 0x18) { sub_wr32(s, td * 4, r[13]); break; }
    if (op == 0x0C) { sub_wr32(s, r[13], sub_rd32(s, td * 4)); r[13] += 4; break; }
    if (op == 0x1C) { sub_wr32(s, td * 4, sub_rd32(s, r[13])); r[13] += 4; break; }
    if (op == 0x0B) { r[15] -= 4; sub_wr32(s, r[15], sub_rd32(s, td * 4)); break; }
    if (op == 0x1B) { sub_wr32(s, td * 4, sub_rd32(s, r[15])); r[15] += 4; break; }
    if (op == 0x09) { r[13] = sub_rd16(s, td * 2); break; }
    if (op == 0x19) { sub_wr16(s, td * 2, r[13]); break; }
    if (op == 0x0D) { sub_wr16(s, r[13], sub_rd16(s, td * 2)); r[13] += 2; break; }
    if (op == 0x1D) { sub_wr16(s, td * 2, sub_rd16(s, r[13])); r[13] += 2; break; }
    if (op == 0x0A) { r[13] = sub_rd8(s, td); break; }
    if (op == 0x1A) { sub_wr8(s, td, r[13]); break; }
    if (op == 0x0E) { sub_wr8(s, r[13], sub_rd8(s, td)); r[13] += 1; break; }
    if (op == 0x1E) { sub_wr8(s, td, sub_rd8(s, r[13])); r[13] += 1; break; }

    if (op == 0x83) { sunpack_ccr(s, spack_ccr(s) & td); break; }
    if (op == 0x93) { sunpack_ccr(s, spack_ccr(s) | td); break; }
    if (op == 0x87) { s->ilm = td & 0x1fu; break; }
    if (op == 0xA3) { r[15] += ssx8(td) * 4; break; }
    if (op == 0x8A) { uint32_t tmp = r[ri] & 0xffu; r[ri] = sub_rd8(s, r[rj]) & 0xffu; sub_wr8(s, r[rj], tmp); break; }

    if (op == 0x8C) { for (int reg = 0; reg < 8; reg++) if (td & (1u << reg)) { r[reg] = sub_rd32(s, r[15]); r[15] += 4; } break; }
    if (op == 0x8D) { for (int reg = 8; reg < 16; reg++) if (td & (1u << (reg - 8))) { r[reg] = sub_rd32(s, r[15]); r[15] += 4; } break; }
    if (op == 0x8E) { for (int reg = 7; reg >= 0; reg--) if (td & (1u << (7 - reg))) { r[15] -= 4; sub_wr32(s, r[15], r[reg]); } break; }
    if (op == 0x8F) { for (int reg = 15; reg > 7; reg--) if (td & (1u << (15 - reg))) { r[15] -= 4; sub_wr32(s, r[15], r[reg]); } break; }
    if (op == 0x0F) { uint32_t ea = r[15] - 4; sub_wr32(s, ea, r[14]); r[14] = ea; r[15] -= td * 4; break; }

    if (pc == 0x000d64cau && s->pkt_log_on && s->pkt_len > 0) {
        if (!(s->pkt_m2s[0] == 0x00 && s->pkt_s2m[0] == 0x00)) {
            fprintf(stderr, "[subcpu-pkt] ic=%llu len=%d M->S:", (unsigned long long)s->ic, s->pkt_len);
            for (int k = 0; k < s->pkt_len; k++) fprintf(stderr, " %02x", s->pkt_m2s[k]);
            fprintf(stderr, " | S->M:");
            for (int k = 0; k < s->pkt_len; k++) fprintf(stderr, " %02x", s->pkt_s2m[k]);
            if (s->pkt_s2m[0] >= 0x40 && s->pkt_s2m[0] <= 0x5a)
                fprintf(stderr, " ('%c')", (char)s->pkt_s2m[0]);
            fprintf(stderr, "\n");
        }
        s->pkt_len = 0;
    }
    if (s->log_on) {
        fprintf(stderr, "[subcpu] UNK opcode pc=0x%06x w=0x%04x\n", pc, w);
    }
    } while (0);

    if (had_pending) {
        s->pc = pending;
    }
}

void k10d_subcpu_init(const char *fw_path)
{
    if (!k10d_subcpu_enabled()) return;
    memset(&g_sub, 0, sizeof(g_sub));
    g_sub.log_on = getenv("FRN_SUBCPU_LOG") ? 1 : 0;
    g_sub.io_log_on = getenv("FRN_SUBCPU_IOLOG") ? 1 : 0;
    g_sub.pkt_log_on = getenv("FRN_SUBCPU_PKTLOG") ? 1 : 0;
    g_sub.tick_period = 20000;
    g_sub.tb_period = 2000;
    const char *tp = getenv("FRN_SUBCPU_TICK");
    if (tp) g_sub.tick_period = atoi(tp);

    /* Load 256 KiB sub-CPU ROM:
     *   FRN_SUBCPU_ROM=<file> overrides embedded -bios+0x800000 and auto-detects:
     *     - full firmware image (>= 0x840000 bytes) -> read 256 KiB at +0x800000
     *     - raw 256 KiB 0xC0000 ROM image           -> read 256 KiB at +0x0
     *   FRN_SUBCPU_OFFSET=<hex> overrides the file offset explicitly. */
    const char *rom_path = getenv("FRN_SUBCPU_ROM");
    const char *src_path = (rom_path && *rom_path) ? rom_path : fw_path;
    if (!src_path || !*src_path) {
        fprintf(stderr, "[subcpu] ERROR: no 0xC0000 ROM available\n");
        exit(1);
    }
    FILE *f = fopen(src_path, "rb");
    if (!f) {
        fprintf(stderr, "[subcpu] ERROR: cannot open %s '%s'\n",
                (rom_path && *rom_path) ? "FRN_SUBCPU_ROM" : "firmware", src_path);
        exit(1);
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        fprintf(stderr, "[subcpu] ERROR: fseek(SEEK_END) failed on '%s'\n", src_path);
        fclose(f);
        exit(1);
    }
    long fsz = ftell(f);
    long off = 0;
    const char *off_env = getenv("FRN_SUBCPU_OFFSET");
    if (off_env && *off_env) {
        off = strtol(off_env, NULL, 0);
    } else if (rom_path && *rom_path) {
        off = (fsz >= 0x840000L) ? 0x800000L : 0L;
    } else {
        off = 0x800000L;
    }
    if (off < 0 || fseek(f, off, SEEK_SET) != 0) {
        fprintf(stderr, "[subcpu] ERROR: seek 0x%lx failed on '%s' (size=0x%lx)\n",
                off, src_path, fsz);
        fclose(f);
        exit(1);
    }
    size_t n = fread(g_sub.rom, 1, SUB_ROM_SIZE, f);
    fclose(f);
    if (n < SUB_ROM_SIZE) {
        fprintf(stderr, "[subcpu] ERROR: short read (%zu/%u bytes) at +0x%lx of '%s'\n",
                n, SUB_ROM_SIZE, off, src_path);
        exit(1);
    }
    if ((rom_path && *rom_path) || g_sub.log_on) {
        fprintf(stderr, "[subcpu] loaded %zu bytes from '%s'+0x%lx (%s)\n",
                n, src_path, off,
                (off == 0x800000L) ? "full FW image" : "raw ROM");
    }

    /* Optional 2 KiB EEPROM image (1024 x big-endian u16) */
    const char *eep = getenv("FRN_EEPROM");
    if (eep && *eep) {
        FILE *ef = fopen(eep, "rb");
        if (ef) {
            uint8_t buf[2048];
            size_t en = fread(buf, 1, sizeof(buf), ef);
            fclose(ef);
            for (size_t i = 0; i + 1 < en; i += 2) {
                g_sub.eeprom[i / 2] = (uint16_t)((buf[i] << 8) | buf[i + 1]);
            }
            fprintf(stderr, "[subcpu] loaded %zu bytes EEPROM from '%s'\n", en, eep);
        }
    }

    /* Default idle switch/ASIC state (active-low bits = 0xff unless overridden) */
    memset(g_sub.asic, 0xff, sizeof(g_sub.asic));
    g_sub.asic_sw_row[0] = 0xffu;
    g_sub.asic_sw_row[1] = 0xffu;
    g_sub.asic_sw_row[2] = 0xffu;
    const char *bm = getenv("FRN_BOOT_MENU");
    if (bm && atoi(bm) != 0) {
        g_sub.asic_sw_row[0] &= ~0x80u; /* hold MENU at power-on (updater / MODSET) */
    }
    g_sub.flcr = 0x40u;
    g_sub.fl_save_path = getenv("FRN_SUBCPU_FLASH_SAVE");
    if (g_sub.fl_save_path && *g_sub.fl_save_path) {
        atexit(sub_flash_save);
    }
    /* ASIC[3]: bit 7 (0x80)=0 power-OK, bit 4 (0x10)=0 AC-adapter/full-power so
     * update_status_flag_bits_000e7ade powers up the main CPU (DAT_0003c066 |= 1)
     * and enters configure_and_wait_status_flags (0x000e873a). */
    g_sub.asic[3] &= ~0x90u;
    /* Default K10D 93C86 EEPROM mirror/shutter brake & reverse pulse timings
     * (loaded by 0x000e9e8a into RAM 0x3ec00..0x3f3ff; 0x3f3c0..0x3f3c4 = words 0x3e0..0x3e2).
     * Optional FRN_SUBCPU_EEPROM=<2KiB file> loads a real 93C86 dump. */
    g_sub.eeprom[0x3e0] = 0x0505u;
    g_sub.eeprom[0x3e1] = 0x0505u;
    g_sub.eeprom[0x3e2] = 0x0505u;
    const char *ee_path = getenv("FRN_SUBCPU_EEPROM");
    if (ee_path && *ee_path) {
        FILE *ef = fopen(ee_path, "rb");
        if (ef) {
            uint8_t eb[2048];
            size_t en = fread(eb, 1, sizeof(eb), ef);
            fclose(ef);
            for (size_t i = 0; i + 1 < en; i += 2) {
                g_sub.eeprom[i / 2] = (uint16_t)(((uint16_t)eb[i] << 8) | eb[i + 1]);
            }
        }
    }
    /* External GPIO input pin defaults (returned when DDR bit == 0):
     *   Port 1 = 0xfb (A[0] body switches via 0x0e5956: bit 2 = power ON active-low, others idle HIGH)
     *   Port 3 = 0xff (0x3c031 switches via 0x0e5960: idle HIGH)
     *   Port 5 = 0xfc (bits 2..7 idle HIGH; bits 0..1 overridden by main_req / main_pwr)
     *   Port 7 = 0xff (A[1] switch via 0x0e5940: idle HIGH)
     *   Port D = 0xff (Port D bit 0 checked at 0x0e3cae) */
    memset(g_sub.port_in, 0xff, sizeof(g_sub.port_in));
    g_sub.port_in[0x01] = 0xfbu;
    g_sub.port_in[0x05] = 0xfcu;
    g_sub.io[0x01] = 0xfbu;
    g_sub.io[0x05] = 0xfcu;
    g_sub.io[0x0d] = 0xffu;

    /* Reset FR core from vector 0 @ TBR + 0x3FC */
    g_sub.tbr = SUB_TBR_RESET;
    g_sub.ilm = 0x1f;
    g_sub.i_flag = 0;
    g_sub.sf = 0;
    g_sub.pc = sub_rd32(&g_sub, g_sub.tbr + 0x3fc);
    g_sub.ready = 1;

    if (g_sub.log_on) {
        fprintf(stderr, "[subcpu] reset pc=0x%06x tbr=0x%06x\n", g_sub.pc, g_sub.tbr);
    }

    /* In coupled mode (FRN_SUBCPU=1, not FRN_SUBCPU_ONLY), pre-boot the always-on
     * 0xC0000 body-control MCU until it reaches configure_and_wait_status_flags (0x000e873a)
     * waiting on Main's power-on handshake (IO[0x05] bit 1), matching real hardware. */
    const char *only = getenv("FRN_SUBCPU_ONLY");
    if (!only || atoi(only) == 0) {
        for (int i = 0; i < 12000000; i++) {
            sub_step_one(&g_sub);
            if (g_sub.pc >= 0x000e87d0u && g_sub.pc <= 0x000e8830u) {
                break;
            }
        }
        if (g_sub.log_on) {
            fprintf(stderr, "[subcpu] pre-booted to ic=%llu pc=0x%06x i_flag=%u ilm=%u ENIR=0x%02x 3c066=0x%02x\n",
                    (unsigned long long)g_sub.ic, g_sub.pc, g_sub.i_flag, g_sub.ilm,
                    g_sub.io[0xd1], g_sub.ram[0x66]);
        }
        /* Switch TBIF to realistic cadence once coupled so main CPU's power-on
         * handshake completes well before timeout and periodic heartbeats (~1s)
         * leave >20M-insn idle windows between bursts (FRN_SUBCPU_TB overrides). */
        const char *tb = getenv("FRN_SUBCPU_TB");
        g_sub.tb_period = tb ? atoi(tb) : 6000000;
        g_sub.tb_div = 0;
        g_sub.io[0x48c] &= ~0x80u;
        g_sub.irq30_edge = 0;
    }
}

void k10d_subcpu_run_standalone(void)
{
    const char *only = getenv("FRN_SUBCPU_ONLY");
    if (!only || atoi(only) == 0 || !g_sub.ready) return;

    long max_steps = 2000000;
    const char *ms = getenv("FRN_SUBCPU_STEPS");
    if (ms) max_steps = atol(ms);

    /* Track top PCs to immediately spot any unmodeled spin loop */
    uint32_t hist_pc[64] = {0};
    uint64_t hist_cnt[64] = {0};
    int hist_n = 0;

    for (long i = 0; i < max_steps; i++) {
        sub_step_one(&g_sub);
        if (i >= max_steps - 100000) {
            uint32_t p = g_sub.pc;
            int f = -1;
            for (int k = 0; k < hist_n; k++) {
                if (hist_pc[k] == p) { f = k; break; }
            }
            if (f >= 0) hist_cnt[f]++;
            else if (hist_n < 64) { hist_pc[hist_n] = p; hist_cnt[hist_n] = 1; hist_n++; }
        }
    }

    fprintf(stderr, "\n[subcpu] standalone done: ic=%llu pc=0x%06x rp=0x%06x sp=0x%06x i_flag=%u ilm=%u ee_reads=%d\n",
            (unsigned long long)g_sub.ic, g_sub.pc, g_sub.rp, g_sub.r[15],
            g_sub.i_flag, g_sub.ilm, g_sub.ee_reads);
    fprintf(stderr, "[subcpu] state: 3c000..03=%02x %02x %02x %02x | 3c020..23=%02x %02x %02x %02x | 3c030..37=%02x %02x %02x %02x %02x %02x %02x %02x\n",
            g_sub.ram[0x00], g_sub.ram[0x01], g_sub.ram[0x02], g_sub.ram[0x03],
            g_sub.ram[0x20], g_sub.ram[0x21], g_sub.ram[0x22], g_sub.ram[0x23],
            g_sub.ram[0x30], g_sub.ram[0x31], g_sub.ram[0x32], g_sub.ram[0x33],
            g_sub.ram[0x34], g_sub.ram[0x35], g_sub.ram[0x36], g_sub.ram[0x37]);
    fprintf(stderr, "[subcpu] top PCs in last 100k insns:\n");
    for (int i = 0; i < hist_n; i++) {
        for (int j = i + 1; j < hist_n; j++) {
            if (hist_cnt[j] > hist_cnt[i]) {
                uint64_t tc = hist_cnt[i]; hist_cnt[i] = hist_cnt[j]; hist_cnt[j] = tc;
                uint32_t tp = hist_pc[i];  hist_pc[i] = hist_pc[j];   hist_pc[j] = tp;
            }
        }
    }
    for (int i = 0; i < hist_n && i < 12; i++) {
        fprintf(stderr, "  pc=0x%06x : %llu\n", hist_pc[i], (unsigned long long)hist_cnt[i]);
    }
    fprintf(stderr, "[subcpu] hottest I/O reads:\n");
    for (int k = 0; k < 12; k++) {
        uint64_t best = 0; int ba = -1;
        for (int a = 0; a < SUB_IO_SIZE; a++) {
            if (g_sub.io_rd_cnt[a] > best) { best = g_sub.io_rd_cnt[a]; ba = a; }
        }
        if (ba < 0 || best == 0) break;
        fprintf(stderr, "  IO[0x%03x] rd=%llu wr=%llu cur=0x%02x\n",
                ba, (unsigned long long)g_sub.io_rd_cnt[ba],
                (unsigned long long)g_sub.io_wr_cnt[ba], g_sub.io[ba]);
        g_sub.io_rd_cnt[ba] = 0;
    }
    fflush(NULL);
    exit(0);
}

void k10d_subcpu_post_key_record(const uint8_t *payload9)
{
    unsigned w = g_sub.key_w;
    if (w - g_sub.key_r >= 16) return;
    memcpy(g_sub.key_ring[w % 16], payload9, 9);
    __atomic_store_n(&g_sub.key_w, w + 1, __ATOMIC_RELEASE);
}

static void sub_apply_key_record(K10dSubCpu *s, const uint8_t *rec)
{
    /* Map K10D 'A' payload9 onto physical 0xC0000 GPIO + 3-row ASIC switch matrix:
     *   rec[0] -> Port 1 (bit 2 stays 0 = power ON unless all-zero power-off record)
     *   rec[2] -> ASIC[0]
     *   rec[3] -> ASIC switch matrix row 0 (Right/Left/Down/Up/OK/Menu)
     *   rec[4] -> ASIC switch matrix row 1 (FlPop)
     *   rec[5] -> ASIC switch matrix row 2 (bit 2 inverted by 0x000e59e4) */
    int power_off = (rec[0] == 0 && rec[2] == 0 && rec[3] == 0);
    s->port_in[1]     = power_off ? 0xffu : (uint8_t)(rec[0] & 0xfbu);
    s->asic[0]        = rec[2];
    s->asic_sw_row[0] = rec[3];
    s->asic_sw_row[1] = rec[4];
    s->asic_sw_row[2] = (uint8_t)(rec[5] ^ 0x04u);
    /* Pulse TBIF quickly for 6 scans so 0xC0000's real switch debouncer sees press/release within key_gap */
    s->key_wake_ticks = 6;
    s->tb_div = 0;
    s->io[0x48c] |= 0x80u;
}

void k10d_subcpu_tick(void)
{
    if (!g_sub.ready) return;
    g_sub.main_insns++;
    static long key_gap = -1;
    if (key_gap < 0) {
        const char *g = getenv("FRN_KEY_GAP");
        key_gap = g ? strtol(g, NULL, 0) * 1000000L : 6000000L;
    }
    if (g_sub.key_r != __atomic_load_n(&g_sub.key_w, __ATOMIC_ACQUIRE) &&
        (g_sub.key_last_main == 0 || g_sub.main_insns - g_sub.key_last_main >= (uint64_t)key_gap)) {
        sub_apply_key_record(&g_sub, g_sub.key_ring[g_sub.key_r % 16]);
        g_sub.key_r++;
        g_sub.key_last_main = g_sub.main_insns;
    }
    /* Step 1 sub-CPU instruction per 4 main-CPU instructions (~16 MHz vs ~66 MHz) */
    static int div = 0;
    if (++div >= 4) {
        div = 0;
        sub_step_one(&g_sub);
    }
}

void k10d_subcpu_main_gpio106_write(uint8_t val)
{
    if (!g_sub.ready) return;
    static int hs_log = 0;
    if (g_sub.log_on && hs_log++ < 80 && val != g_sub.main_gpio106) {
        fprintf(stderr, "[subcpu-hs] main wr 0x50000106: 0x%02x -> 0x%02x (busy=%d pack=%d ENIR=%02x sub_pc=0x%06x)\n",
                g_sub.main_gpio106, val, g_sub.sub_busy, g_sub.sub_pwr_ack, g_sub.io[0xd1], g_sub.pc);
    }
    int old_req  = g_sub.main_req;
    int new_req  = (val & 0x40) != 0;
    int new_pwr  = (val & 0x20) != 0;
    int new_busy = (val & 0x80) != 0;
    g_sub.main_gpio106 = val;
    g_sub.main_req  = new_req;
    g_sub.main_pwr  = new_pwr;
    g_sub.main_busy = new_busy;
    if (!old_req && new_req) {
        /* Rising edge on MAIN_REQ -> latch EIRR bit 0 (vec 37) */
        g_sub.io[0xd0] |= 0x01u;
    }
    sub_try_spi_shift(&g_sub);
    /* Step sub-CPU deterministically so it reacts immediately to power/CPUCOM edges */
    for (int i = 0; i < 20000; i++) {
        sub_step_one(&g_sub);
        if (new_req && g_sub.sub_rdrf) break;
        if (!new_req && (g_sub.sub_busy || (g_sub.io[0xd1] & 0x01))) break;
    }
}

uint8_t k10d_subcpu_main_gpio106_read(uint8_t stored)
{
    if (!g_sub.ready) return stored;
    if (g_sub.main_req || g_sub.main_pwr || g_sub.sub_busy || g_sub.sub_pwr_ack) {
        for (int i = 0; i < 64; i++) sub_step_one(&g_sub);
    }
    /* bit 0 (0x01) = sub_pwr_ack (P0A.7), bit 1 (0x02) = sub_busy (P0A.6),
     * bit 3 (0x08) = SPI MISO / P03.0 (SO0, driven HIGH at power-on @0x0e87aa when MENU held) */
    uint8_t out = (uint8_t)(stored & 0xf4u);
    if (g_sub.sub_pwr_ack)        out |= 0x01u;
    if (g_sub.sub_busy)           out |= 0x02u;
    if (g_sub.io[0x03] & 0x01u)   out |= 0x08u;
    return out;
}

void k10d_subcpu_spi_txn_start(FILE *log)
{
    (void)log;
    if (!g_sub.ready) return;
    if (g_sub.pkt_log_on && g_sub.pkt_len > 0) {
        if (!(g_sub.pkt_m2s[0] == 0x00 && g_sub.pkt_s2m[0] == 0x00)) {
            fprintf(stderr, "[subcpu-pkt-flush] ic=%llu len=%d sub_pc=0x%06x busy=%d tmo=%d M->S:",
                    (unsigned long long)g_sub.ic, g_sub.pkt_len, g_sub.pc, g_sub.sub_busy, g_sub.ccom_tmo_cnt);
            for (int k = 0; k < g_sub.pkt_len; k++) fprintf(stderr, " %02x", g_sub.pkt_m2s[k]);
            fprintf(stderr, " | S->M:");
            for (int k = 0; k < g_sub.pkt_len; k++) fprintf(stderr, " %02x", g_sub.pkt_s2m[k]);
            fprintf(stderr, "\n");
        }
    }
    g_sub.main_tx_loaded = 0;
    g_sub.pkt_len = 0;
}

void k10d_subcpu_spi_tx(uint8_t byte, FILE *log)
{
    (void)log;
    if (!g_sub.ready) return;
    g_sub.main_tx_byte = byte;
    g_sub.main_tx_loaded = 1;
    sub_try_spi_shift(&g_sub);
}

void k10d_subcpu_spi_clock(FILE *log)
{
    (void)log;
    if (!g_sub.ready) return;
    sub_try_spi_shift(&g_sub);
    for (int i = 0; i < 4000 && g_sub.sub_rdrf; i++) {
        sub_step_one(&g_sub);
    }
}

uint8_t k10d_subcpu_spi_rx(FILE *log)
{
    (void)log;
    return g_sub.main_rx_byte;
}

int k10d_subcpu_main_irq31(void)
{
    int r = g_sub.irq31_edge;
    g_sub.irq31_edge = 0;
    return r;
}

int k10d_subcpu_main_irq30(void)
{
    int r = g_sub.irq30_edge;
    g_sub.irq30_edge = 0;
    return r;
}

const uint8_t *k10d_subcpu_get_rom(void)
{
    return g_sub.ready ? g_sub.rom : NULL;
}

int k10d_subcpu_rom_dirty(void)
{
    return g_sub.ready ? g_sub.rom_dirty : 0;
}
