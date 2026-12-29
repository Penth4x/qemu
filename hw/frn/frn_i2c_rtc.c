/*
 * Fujitsu FR I2C controller (16 registers) + Ricoh R2025S/D RTC, as in the Pentax K10D (at 0x5c005000) and
 * K100D (at 0x6c000120, the same register layout and RTC sub-address 0xe0 seen in its firmware).
 *
 * Derived directly from stock K10D 1.31 firmware drivers:
 *   - uart_bus_subsys_mgr_init_driver @ 0x10440196 (cpu/src/hardware/uart_bus_subsys_mgr.c):
 *       0x5c005000 = ctrl_reg (IBCR: bit7=BER, bit5=SCC, bit4=MSS, bit3=ACK, bit0=INT)
 *       0x5c005001 = status_reg (IBSR: bit7=BB, bit5=AL, bit4=LRB)
 *       0x5c005002 = reg_24 (16-bit), 0x5c005004 = reg_28 (16-bit)
 *       0x5c005006 = reg_30 (8-bit),  0x5c005007 = reg_2c (8-bit)
 *       0x5c005009 = data_reg (IDAR: TX/RX shift byte)
 *       0x5c00500a = clock_ctrl_reg (ICCR: bit5=EN, bits4:0=clk_div)
 *   - serial_dev2_driver.c @ 0x1043fb06..0x1043fe72: register reset/control/status accessors.
 *   - rtc_i2c_driver_{write_date,read_date,tx_block,rx_block,status_err,bus_busy}
 *     @ 0x104449ea..0x10444f92 (cpu/src/hardware/serial_baud_eeprom_drivers.c):
 *       7-bit I2C slave addr 0x32 (0x64 W / 0x65 R), sub-address 0xe0 = (reg 0x0e << 4) | 0
 *       auto-incrementing across all 16 R2025S registers:
 *         [0x0e] Control 1, [0x0f] Control 2 (bit4=0x10 VLF power-loss flag),
 *         [0x00..0x06] BCD sec, min, hour, wday, day, month, year(00..99),
 *         [0x07..0x0d] osc/alarm regs.
 *
 * Deterministic by default (boots at 2006-01-01 00:00:00, advances with frn_clock_ns()).
 * Optional env knobs for hardware edge-case / fault testing:
 *   FRN_RTC_TIME="YYYY-MM-DD HH:MM:SS" | "host"
 *   FRN_RTC_VLF=1      boot with Voltage Low Flag (reg 0x0f bit 0x10) set
 *   FRN_RTC_NAK=N      inject N I2C NACKs (LRB=1); -1 = permanent NAK
 *   FRN_RTC_LOG=1      log I2C RTC reads/writes to stderr
 */
#include "qemu/osdep.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "cpu.h"
#include "frn_i2c_rtc.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

enum {
    I2C_IDLE = 0,
    I2C_TX_SUBADDR,
    I2C_TX_DATA,
    I2C_RX_DATA,
    I2C_NACKED,
};

static uint8_t i2c_regs[16];     /* the controller's 16 registers */
static uint8_t rtc_regs[16];     /* R2025S internal registers 0x00..0x0f */
static int i2c_state = I2C_IDLE;
static uint8_t rtc_reg_ptr = 0;
static int rtc_time_dirty = 0;

static int rtc_inited = 0;
static int rtc_log = 0;
static int rtc_nak_left = 0;     /* >0: decrement per addr phase; <0: permanent NAK */
static int64_t rtc_base_sec = 0; /* civil epoch seconds (days*86400 + sod) */
static int64_t rtc_base_ns = 0;  /* frn_clock_ns() at rtc_base_sec */

static uint8_t to_bcd(int v)
{
    if (v < 0) v = 0;
    if (v > 99) v = 99;
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}

static int from_bcd(uint8_t b)
{
    int hi = (b >> 4) & 0x0f;
    int lo = b & 0x0f;
    if (hi > 9) hi = 9;
    if (lo > 9) lo = 9;
    return hi * 10 + lo;
}

/* Howard Hinnant's exact civil <-> days since 1970-01-01 (pure integer, UTC, no TZ). */
static int64_t days_from_civil(int y, int m, int d)
{
    y -= (m <= 2) ? 1 : 0;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (unsigned)(m + (m > 2 ? -3 : 9)) + 2u) / 5u + (unsigned)d - 1u;
    unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void civil_from_days(int64_t z, int *y_out, int *m_out, int *d_out, int *wday_out)
{
    int w = (int)((z + 4) % 7);
    if (w < 0) w += 7;
    if (wday_out) *wday_out = w;
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    unsigned doe = (unsigned)(z - era * 146097);
    unsigned yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    int y = (int)yoe + (int)(era * 400);
    unsigned doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    unsigned mp = (5u * doy + 2u) / 153u;
    unsigned d = doy - (153u * mp + 2u) / 5u + 1u;
    unsigned m = mp + (mp < 10u ? 3u : (unsigned)-9);
    y += (m <= 2u) ? 1 : 0;
    *y_out = y;
    *m_out = (int)m;
    *d_out = (int)d;
}

static void rtc_set_ymdhms(int y, int mo, int d, int h, int mi, int s)
{
    if (y < 2000) y = 2000;
    if (y > 2099) y = 2099;
    if (mo < 1) mo = 1;
    if (mo > 12) mo = 12;
    if (d < 1) d = 1;
    if (d > 31) d = 31;
    if (h < 0) h = 0;
    if (h > 23) h = 23;
    if (mi < 0) mi = 0;
    if (mi > 59) mi = 59;
    if (s < 0) s = 0;
    if (s > 59) s = 59;
    rtc_base_sec = days_from_civil(y, mo, d) * 86400LL + (int64_t)h * 3600LL + (int64_t)mi * 60LL + s;
    rtc_base_ns = frn_clock_ns();
}

static void rtc_snapshot_live_regs(void)
{
    /* When VLF (reg 0x0f bit 0x10) is set, oscillator is stopped; keep latched regs. */
    int64_t sec = rtc_base_sec;
    if ((rtc_regs[0x0f] & 0x10u) == 0u) {
        int64_t elapsed = (frn_clock_ns() - rtc_base_ns) / 1000000000LL;
        if (elapsed > 0) sec += elapsed;
    }
    int64_t days = sec >= 0 ? (sec / 86400LL) : ((sec - 86399LL) / 86400LL);
    int64_t sod = sec - days * 86400LL;
    int y = 2006, mo = 1, d = 1, wday = 0;
    civil_from_days(days, &y, &mo, &d, &wday);
    int h = (int)(sod / 3600LL);
    int mi = (int)((sod % 3600LL) / 60LL);
    int s = (int)(sod % 60LL);
    if (y < 2000) y = 2000;
    if (y > 2099) y = 2099;
    rtc_regs[0x00] = to_bcd(s);
    rtc_regs[0x01] = to_bcd(mi);
    rtc_regs[0x02] = to_bcd(h);
    rtc_regs[0x03] = (uint8_t)(wday & 0x07);
    rtc_regs[0x04] = to_bcd(d);
    rtc_regs[0x05] = to_bcd(mo);
    rtc_regs[0x06] = to_bcd(y - 2000);
}

static void rtc_commit_written_regs(void)
{
    int s  = from_bcd(rtc_regs[0x00] & 0x7fu);
    int mi = from_bcd(rtc_regs[0x01] & 0x7fu);
    int h  = from_bcd(rtc_regs[0x02] & 0x3fu);
    int d  = from_bcd(rtc_regs[0x04] & 0x3fu);
    int mo = from_bcd(rtc_regs[0x05] & 0x1fu);
    int y  = 2000 + from_bcd(rtc_regs[0x06]);
    rtc_set_ymdhms(y, mo, d, h, mi, s);
    if (rtc_log) {
        fprintf(stderr, "[rtc] TX commit %04d-%02d-%02d %02d:%02d:%02d ctrl1=0x%02x ctrl2=0x%02x\n",
                y, mo, d, h, mi, s, rtc_regs[0x0e], rtc_regs[0x0f]);
    }
}

static void rtc_ensure_init(void)
{
    if (rtc_inited) return;
    rtc_inited = 1;
    memset(i2c_regs, 0, sizeof(i2c_regs));
    i2c_regs[0x04] = 0x3f; i2c_regs[0x05] = 0xff;
    i2c_regs[0x06] = 0x7f;
    i2c_regs[0x0a] = 0x1f;
    memset(rtc_regs, 0, sizeof(rtc_regs));
    rtc_regs[0x07] = 0x04;  /* oscillation adj default (matches rtc_i2c_driver_write_date) */
    rtc_regs[0x0e] = 0x00;  /* Control 1 */
    rtc_regs[0x0f] = 0x28;  /* Control 2: 24h mode, VLF=0 */

    rtc_log = getenv("FRN_RTC_LOG") ? 1 : 0;
    const char *nak_s = getenv("FRN_RTC_NAK");
    if (nak_s && *nak_s) rtc_nak_left = atoi(nak_s);

    int y = 2006, mo = 1, d = 1, h = 0, mi = 0, s = 0;
    const char *ts = getenv("FRN_RTC_TIME");
    if (ts && strcmp(ts, "host") == 0) {
        time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        y = tmv.tm_year + 1900; mo = tmv.tm_mon + 1; d = tmv.tm_mday;
        h = tmv.tm_hour; mi = tmv.tm_min; s = tmv.tm_sec;
    } else if (ts && *ts) {
        sscanf(ts, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s);
    }
    rtc_set_ymdhms(y, mo, d, h, mi, s);
    rtc_snapshot_live_regs();

    const char *vlf_s = getenv("FRN_RTC_VLF");
    if (vlf_s && atoi(vlf_s) != 0) {
        rtc_regs[0x0f] |= 0x10u; /* VLF=1: cleared/power-lost RTC */
    }
}

static int rtc_consume_nak(void)
{
    if (rtc_nak_left < 0) return 1;
    if (rtc_nak_left > 0) {
        rtc_nak_left--;
        return 1;
    }
    return 0;
}

static void rtc_handle_addr_phase(uint8_t addr_byte)
{
    if (rtc_consume_nak()) {
        i2c_regs[0x01] |= 0x10u;  /* LRB=1 (NACK) */
        i2c_regs[0x00] |= 0x01u;  /* INT=1 */
        i2c_state = I2C_NACKED;
        if (rtc_log) fprintf(stderr, "[rtc] addr 0x%02x -> NACK (injected)\n", addr_byte);
        return;
    }
    if (addr_byte == 0x64u) {
        i2c_regs[0x01] &= (uint8_t)~0x10u; /* LRB=0 (ACK) */
        i2c_regs[0x00] |= 0x01u;           /* INT=1 */
        i2c_state = I2C_TX_SUBADDR;
        rtc_time_dirty = 0;
    } else if (addr_byte == 0x65u) {
        i2c_regs[0x01] &= (uint8_t)~0x10u; /* LRB=0 (ACK) */
        i2c_regs[0x00] |= 0x01u;           /* INT=1 */
        i2c_state = I2C_RX_DATA;
        rtc_snapshot_live_regs();
        if (rtc_log) {
            fprintf(stderr, "[rtc] RX snapshot ptr=0x%x %02x/%02x/%02x %02x:%02x:%02x ctrl2=0x%02x\n",
                    rtc_reg_ptr, rtc_regs[0x06], rtc_regs[0x05], rtc_regs[0x04],
                    rtc_regs[0x02], rtc_regs[0x01], rtc_regs[0x00], rtc_regs[0x0f]);
        }
    } else {
        i2c_regs[0x01] |= 0x10u;  /* LRB=1 (no slave at this address) */
        i2c_regs[0x00] |= 0x01u;  /* INT=1 */
        i2c_state = I2C_NACKED;
    }
}

static void i2c_write_byte(hwaddr off, uint8_t val)
{
    rtc_ensure_init();
    if (off >= 16) return;

    if (off == 0x00) { /* IBCR (ctrl_reg) */
        uint8_t old = i2c_regs[0x00];
        i2c_regs[0x00] = val;

        /* Bus disabled or full reset write of 0: return to idle */
        if ((i2c_regs[0x0a] & 0x20u) == 0u) {
            if ((old & 0x10u) && !(val & 0x10u)) {
                i2c_regs[0x01] &= (uint8_t)~0x80u; /* BB=0 */
            }
            i2c_state = I2C_IDLE;
            return;
        }

        /* MSS 0 -> 1: START condition (transmits IDAR as slave address) */
        if (!(old & 0x10u) && (val & 0x10u)) {
            i2c_regs[0x01] |= 0x80u; /* BB=1 */
            i2c_regs[0x01] &= (uint8_t)~0x20u; /* AL=0 */
            rtc_handle_addr_phase(i2c_regs[0x09]);
            return;
        }

        /* MSS 1 -> 0: STOP condition */
        if ((old & 0x10u) && !(val & 0x10u)) {
            if (rtc_time_dirty) {
                rtc_commit_written_regs();
                rtc_time_dirty = 0;
            }
            i2c_regs[0x01] &= (uint8_t)~0x80u; /* BB=0 */
            i2c_state = I2C_IDLE;
            return;
        }

        /* SCC=1 while MSS=1: Repeated START (transmits IDAR, auto-clears SCC) */
        if ((val & 0x20u) && (val & 0x10u)) {
            i2c_regs[0x00] &= (uint8_t)~0x20u; /* auto-clear SCC */
            rtc_handle_addr_phase(i2c_regs[0x09]);
            return;
        }

        /* INT 1 -> 0 while MSS=1: clock next TX or RX byte */
        if ((val & 0x10u) && (old & 0x01u) && !(val & 0x01u)) {
            if (i2c_state == I2C_TX_SUBADDR) {
                rtc_reg_ptr = (i2c_regs[0x09] >> 4) & 0x0fu;
                i2c_regs[0x01] &= (uint8_t)~0x10u; /* ACK */
                i2c_regs[0x00] |= 0x01u;           /* INT=1 */
                i2c_state = I2C_TX_DATA;
            } else if (i2c_state == I2C_TX_DATA) {
                uint8_t idx = rtc_reg_ptr & 0x0fu;
                rtc_regs[idx] = i2c_regs[0x09];
                if (idx <= 0x06u) rtc_time_dirty = 1;
                rtc_reg_ptr = (rtc_reg_ptr + 1u) & 0x0fu;
                i2c_regs[0x01] &= (uint8_t)~0x10u; /* ACK */
                i2c_regs[0x00] |= 0x01u;           /* INT=1 */
            } else if (i2c_state == I2C_RX_DATA) {
                i2c_regs[0x09] = rtc_regs[rtc_reg_ptr & 0x0fu];
                rtc_reg_ptr = (rtc_reg_ptr + 1u) & 0x0fu;
                i2c_regs[0x00] |= 0x01u;           /* INT=1 */
            } else {
                i2c_regs[0x00] |= 0x01u;
            }
        }
        return;
    }

    if (off == 0x0a) { /* ICCR (clock_ctrl_reg) */
        i2c_regs[0x0a] = val;
        if ((val & 0x20u) == 0u) {
            i2c_regs[0x01] &= (uint8_t)~0x80u; /* BB=0 on bus disable */
            i2c_state = I2C_IDLE;
        }
        return;
    }

    i2c_regs[off] = val;
}

static uint64_t k10d_rtc_read(void *opaque, hwaddr off, unsigned size)
{
    rtc_ensure_init();
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        uint8_t b = ((off + i) < 16) ? i2c_regs[off + i] : 0;
        v = (v << 8) | b;
    }
    return v;
}

static void k10d_rtc_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        uint8_t b = (uint8_t)((val >> (8 * (size - 1 - i))) & 0xffu);
        i2c_write_byte(off + i, b);
    }
}

static const MemoryRegionOps k10d_rtc_ops = {
    .read = k10d_rtc_read,
    .write = k10d_rtc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

void frn_i2c_rtc_init(MemoryRegion *sysmem, hwaddr base)
{
    MemoryRegion *mr = g_new(MemoryRegion, 1);
    memory_region_init_io(mr, NULL, &k10d_rtc_ops, NULL, "frn.i2c_rtc", 0x10);
    memory_region_add_subregion_overlap(sysmem, base, mr, 1);
}
