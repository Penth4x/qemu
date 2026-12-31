/*
 * The Pentax K10D body around the companion MCU (hw/frn/frn_mcu.c): the chips on the MCU's port pins (EEPROM,
 * switch-matrix / power ASIC, AF module, beeper, mirror/shutter cam), the top-LCD driver on its serial channel
 * 0, the shutter sounds, the e-dials, and the link to the main CPU. Wired to the chip through k10d_body
 * (FrnMcuBody).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qapi/error.h"
#include "cpu.h"
#include "hw/frn/frn_mcu.h"
#include "k10d_companion.h"
#include "k10d_sound.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

long k10d_main_ic(void);

/*
 * ---- the K10D board around the companion (external chips on its port pins) ----
 *
 * EEPROM: a 93C86 (1024 x 16, Microwire), protocol from the 93C86 datasheet: start bit, 2-bit
 * opcode, 10-bit address, MSB first on DI at CLK rising edges; READ shifts a dummy 0 then 16 bits
 * out on DO; EWEN/EWDS gate WRITE/ERASE/WRAL/ERAL, which complete at once (DO reads ready = 1).
 * Wiring: CS = port 2 bit 2, CLK/DI/DO = port 0 bits 2/1/0. Contents: FRN_COMPANION_EEPROM=<2 KiB
 * big-endian file>, else zero with words 0x3E0-0x3E2 = 0x0505 (mirror/shutter brake and reverse
 * timings the program loads at 0x000E9E8A).
 *
 * Switch-matrix / power ASIC on a 4-bit bus over port 0 while the EEPROM is deselected: bits 0-3
 * data, bit 4 high/low nibble, bit 5 rising = latch the register number (bits 0-4), bit 6 rising =
 * write a nibble (port 0 bits 0-3 driven), bit 6 low with bits 0-3 input = read. Register 1 reads
 * the button row selected by register 5 bits 6-4 (0x60 row 0, 0x50 row 1, 0x30 row 2; active low;
 * row 0: bit 0 right, 1 left, 2 down, 3 up, 4 OK, 7 MENU). Register 3: bit 7 low = power OK, bit 4
 * low = AC adapter, so the program powers the main CPU. A write to register 0x0E starts an AF
 * sensor integration. The AF module (SAFOX) is also a serial peripheral on channel 1, selected by
 * port 2 bit 3: its ready line is port 5 bit 7, pulled LOW once it has processed a command (a byte
 * received on channel 1, or an integration started by register 0x0E) and released high when the
 * program drops port 2 bit 3 to start the next one. The program checks this at power-up (0x000D003A
 * waits for the line with a timer); a module that never answers keeps it in standby.
 * Port 0 bit 0 is pulled up as an input (normal boot, no service jig).
 */
static uint8_t brd_pin_in[16];               /* external pin levels, ports 0-F (the board drives them) */
static uint8_t brd_slot_mask(void);           /* the SD card-slot switch (port 1 bit 5), see brd_init */
static uint16_t brd_eeprom[1024];
static int brd_ee_state, brd_ee_bits, brd_ee_out_bits, brd_ee_wen;
static uint32_t brd_ee_in;
static uint16_t brd_ee_out;
static uint8_t brd_ee_do = 1;
static uint8_t brd_asic[16], brd_asic_reg, brd_sw_row[3] = { 0xff, 0xff, 0xff };
static bool brd_k100d_mode;
static bool k10d_lens_on = true;             /* K10D default: Tamron 28-80mm KAF lens mounted (FRN_LENS=none disables) */
static int k10d_lens_zoom = 1;               /* 0=28mm, 1=50mm (default 52.5mm), 2=80mm */
static inline bool brd_af_active(void) { return brd_k100d_mode || k10d_lens_on; }
static bool k100d_flash_up;                  /* built-in flash head popped up -> ASIC reg 1 bit 5 (FLPOP) LOW */
static bool k100d_adc2_override;             /* user set FRN_COMPANION_ADC=2:... */
static uint32_t k100d_flash_cap_q8 = 0xa000; /* 8.8 flash capacitor ADC level (thresholds 0xbb/0xc4/0xcd) */
static uint8_t brd_asic9_prev, brd_asicb_prev, brd_asic7_prev;
static int k100d_lens_idx;                   /* KAF lens 19-byte ROM shift index (0xdfb8a / 0xdfd54) */
static int k100d_af_rx_idx;                  /* SAFOX VIII UART2 4-byte status index (0xd09e4) */

void k10d_companion_set_k100d_mode(bool on)
{
    brd_k100d_mode = on;
}
bool k100d_flash_is_up(void) { return k100d_flash_up; }
void k100d_flash_set_up(bool up)
{
    if (k100d_flash_up == up) return;
    k100d_flash_up = up;
    if (getenv("FRN_FLASH_LOG") || getenv("FRN_COMPANION_PWRLOG"))
        fprintf(stderr, "[flash] K100D built-in flash %s\n", up ? "popped up" : "closed");
}
static uint8_t brd_p0_prev, brd_p2_prev;
static int brd_af_busy;                   /* instructions until the AF module is ready */
static bool brd_af_ready;                 /* port 5 bit 7 low */

/* channel 1's other end, the AF module: each command byte makes it busy, then ready */
static uint8_t brd_af_xfer(void *opaque, uint8_t tx)
{
    brd_af_busy = 200;
    brd_af_ready = false;
    return 0xff;
}

/* K10D/K100D SAFOX VIII AF module on UART 2 (0x70, CS = P2.3 low, 4-byte status into 0x3cf00..0x3cf03):
 * Integration completion (P5.7 low) is driven by ASIC reg 0x0e, not by UART 2 command bytes.
 * 0xeee4fc40 = all 18 lines done (K10D shutter_mirror_ops_6.c mask -0x111b03c0, K100D 0xd09e4), bit 0 error = 0. */
uint8_t k100d_af_uart_xfer(void *opaque, uint8_t tx)
{
    static const uint8_t status[4] = { 0xee, 0xe4, 0xfc, 0x40 };
    if (!brd_af_active()) return 0xff;
    return (tx == 0xff && k100d_af_rx_idx < 4) ? status[k100d_af_rx_idx++] : 0xff;
}

/*
 * Button records from the UI / FRN_INPUT (k10d_cpucom_post_key_record): 9 bytes in the layout of the
 * program's own switch report ("A" message) -- byte 0 = port 1 pins (an all-zero record = power off),
 * 2 = ASIC register 0, 3/4/5 = switch-matrix rows 0/1/2 (row 2 bit 2 inverted). Applied one at a
 * time, FRN_KEY_GAP million main instructions apart (default 6), so the 31.25 ms scan sees each.
 */
static uint8_t brd_key_ring[16][9];
static unsigned brd_key_w, brd_key_r;
static uint64_t brd_key_next;

void k10d_companion_post_key_record(const uint8_t *rec)
{
    unsigned w = brd_key_w;
    if (w - brd_key_r >= 16) return;
    memcpy(brd_key_ring[w % 16], rec, 9);
    __atomic_store_n(&brd_key_w, w + 1, __ATOMIC_RELEASE);
    frn_mcu_wake();
}

/*
 * Mirror / shutter-charge motor and its cam (one revolution: mirror up, then mirror down and
 * shutter charge). Port 5 bits 3/4 drive the motor's H-bridge, active low: bit 3 low with bit 4
 * high runs it forward (the program's release drive, 0xF2 at 0x000ED6A2); any other combination
 * (brake, coast, the reverse brake pulses) stops it -- no inertia is modelled. The cam's contacts
 * are ASIC register 3: bit 5 is low while the cam is at 20-60 and 140-180 degrees (mirror), bit 7
 * high at 200-270 and 300-355 (charge); at rest (0) both read as at power-on. The contact windows
 * follow Cairn's model (7cecf41791), the arrangement with which the stock program completes a
 * release. Speed: one degree per FRN_COMPANION_CAM_PHI phi cycles (default 300, ~6.5 ms per turn).
 */
static uint32_t brd_cam_pos, brd_cam_acc, brd_cam_last = ~0u;

static inline __attribute__((always_inline)) void brd_cam_tick(void)
{
    static long per = -1;
    if (unlikely(per < 0)) { const char *e = getenv("FRN_COMPANION_CAM_PHI"); per = e && atol(e) > 0 ? atol(e) : 300; }
    uint8_t drive = (frn_mcu_io[0x05] | ~frn_mcu_io[0x405]) & 0x18;            /* undriven pins float high */
    /* K10D and K100D both multiplex Port 5 bits 4-3 via Port F bits 4-3: 01 = mirror/charge cam
     * (K10D motor_eeprom_ops_5.c:838, K100D 0xebbf0), 00 = AF lens motor (K10D shutter_mirror_ops_2.c:343,
     * K100D 0xccb88 / 0xcccc2). */
    if (drive == 0x10 && (!brd_af_active() || (frn_mcu_io[0x0f] & frn_mcu_io[0x40f] & 0x18) == 0x08)) {
        for (brd_cam_acc += frn_mcu_cpi; brd_cam_acc >= (uint32_t)per; brd_cam_acc -= per)
            if (++brd_cam_pos >= 360) brd_cam_pos = 0;
    }
    uint32_t c = brd_cam_pos;
    if (likely(c == brd_cam_last)) return;
    brd_cam_last = c;
    bool mirror = (c >= 20 && c < 60) || (c >= 140 && c < 180);
    bool charge = (c >= 200 && c < 270) || (c >= 300 && c < 355);
    if (brd_k100d_mode) {
        /* K100D wires the same cam contacts to companion Port 3: bit 5 = mirror (active low, 0xe9bbe),
         * bit 6 = charge (active high, 0xe9c08 / 0xe49fe); ASIC reg 3 bit 7/5 are FUNC/AFMD instead. */
        uint8_t p3 = (brd_pin_in[3] & ~0x60) | (mirror ? 0 : 0x20) | (charge ? 0x40 : 0);
        if (p3 != brd_pin_in[3] && getenv("FRN_COMPANION_PWRLOG"))
            fprintf(stderr, "[companion] k100d cam %u: p3 %02x -> %02x at %llu\n", c, brd_pin_in[3], p3,
                    (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
        brd_pin_in[3] = p3;
        return;
    }
    uint8_t r3 = (brd_asic[3] & ~0xa0) | (mirror ? 0 : 0x20) | (charge ? 0x80 : 0);
    if (r3 != brd_asic[3] && getenv("FRN_COMPANION_PWRLOG"))
        fprintf(stderr, "[companion] cam %u: asic reg 3 %02x -> %02x at %llu\n", c, brd_asic[3], r3,
                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
    brd_asic[3] = r3;
}

static inline __attribute__((always_inline)) void brd_key_tick(void)
{
    if (likely(brd_key_r == __atomic_load_n(&brd_key_w, __ATOMIC_RELAXED))) return;
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint64_t now = frn_mcu_env ? frn_mcu_env->icount : 0;
    if (now < brd_key_next) return;
    static long gap = -1;
    if (gap < 0) { const char *g = getenv("FRN_KEY_GAP"); gap = (g ? atol(g) : 6) * 1000000L / 4; }
    const uint8_t *r = brd_key_ring[brd_key_r % 16];
    int off = !r[0] && !r[2] && !r[3];
    brd_pin_in[1] = off ? 0xff : (r[0] & 0xfb & brd_slot_mask());
    brd_asic[0] = r[2];
    brd_asic[1] = r[3];
    if (brd_k100d_mode) brd_asic[3] = (brd_asic[3] & ~0xa0) | (r[6] & 0xa0);
    brd_asic[5] = (brd_asic[5] & 0xf0) | (r[4] & 0x0f);
    brd_sw_row[0] = r[3];
    brd_sw_row[1] = r[4];
    brd_sw_row[2] = r[5] ^ 0x04;
    if (getenv("FRN_COMPANION_KEYLOG"))
        fprintf(stderr, "[companion] key record applied at %llu: p1 %02x rows %02x %02x %02x\n",
                (unsigned long long)now, brd_pin_in[1], brd_sw_row[0], brd_sw_row[1], brd_sw_row[2]);
    brd_key_r++;
    brd_key_next = now + gap;
}

void k10d_companion_button_row(int row, uint8_t active_low)
{
    if (row >= 0 && row < 3) brd_sw_row[row] = active_low;
}

/* FRN_COMPANION_EELOG=1: every EEPROM command (read with the word returned, write with the word stored) */
static int brd_ee_log(void) { static int on = -1; if (on < 0) on = getenv("FRN_COMPANION_EELOG") ? 1 : 0; return on; }

/* The beeper: ASIC register 7 bit 0 (the companion's 4-bit field 7, shadow 0x3c008 bits 0-1). Measured on
 * stock: a beep-enabled RAW toggle makes toggle_state_bit_and_call_handler write 1, and manage_flag_8_state
 * writes 0 when its countdown (0x3c028/0x3c029) ends; with Set-up > Beep > RAW unticked neither runs (the
 * companion gates on 0x3c3ed, copied from the setting). The tone is emitted when the bit falls, placed at the
 * rise, for the time it was on. */
static void brd_beeper(int mode)
{
    static int64_t t0 = -1;
    static int cur;
    if (mode != cur) {
        if (cur && t0 >= 0) {
            int ms = (int)((frn_clock_ns() - t0) / 1000000);
            k10d_sound_event_at(K10D_SND_BEEP, cur == 2 ? 2000 : 0, ms > 0 ? ms : 1, t0);
        }
        cur = mode;
        t0 = mode ? frn_clock_ns() : -1;
    }
}

static void brd_ee_cmd_done(void)
{
    uint32_t op = (brd_ee_in >> 10) & 3, addr = brd_ee_in & 0x3ff;
    brd_ee_state = 0;
    if (brd_ee_log())
        fprintf(stderr, "[companion] eeprom %s 0x%03x%s%s\n", op == 2 ? "READ" : op == 1 ? "WRITE" : op == 3 ? "ERASE" : "CTRL",
                addr, op == 2 ? " -> " : "", op == 2 ? (char[8]){0} : "");
    if (brd_ee_log() && op == 2) fprintf(stderr, "[companion] eeprom   = 0x%04x\n", brd_eeprom[addr]);
    if (op == 2) {                                             /* READ */
        brd_ee_out = brd_eeprom[addr]; brd_ee_out_bits = 16; brd_ee_do = 0; brd_ee_state = 3;
    } else if (op == 1) {                                      /* WRITE: 16 data bits follow */
        brd_ee_state = 2; brd_ee_bits = 0;
    } else if (op == 3) {                                      /* ERASE */
        if (brd_ee_wen) brd_eeprom[addr] = 0xffff;
        brd_ee_do = 1;
    } else {                                                   /* 00: by address bits 9-8 */
        switch (addr >> 8) {
        case 0: brd_ee_wen = 0; break;                         /* EWDS */
        case 3: brd_ee_wen = 1; break;                         /* EWEN */
        case 2: if (brd_ee_wen) memset(brd_eeprom, 0xff, sizeof(brd_eeprom)); break;   /* ERAL */
        case 1: brd_ee_state = 4; brd_ee_bits = 0; break;      /* WRAL: 16 data bits follow */
        }
        brd_ee_do = 1;
    }
}

static void brd_ee_clock(int di)
{
    switch (brd_ee_state) {
    case 0: if (di) { brd_ee_state = 1; brd_ee_in = 1; brd_ee_bits = 1; } break;   /* start bit */
    case 1:
        brd_ee_in = brd_ee_in << 1 | di;
        if (++brd_ee_bits == 13) brd_ee_cmd_done();
        break;
    case 2: case 4: {                                          /* WRITE / WRAL data */
        brd_ee_out = brd_ee_out << 1 | di;
        if (++brd_ee_bits == 16) {
            if (brd_ee_wen) {
                if (brd_ee_log()) fprintf(stderr, "[companion] eeprom   %s 0x%03x <- 0x%04x\n",
                                          brd_ee_state == 2 ? "store" : "store-all", brd_ee_in & 0x3ff, brd_ee_out);
                if (brd_ee_state == 2) brd_eeprom[brd_ee_in & 0x3ff] = brd_ee_out;
                else for (int i = 0; i < 1024; i++) brd_eeprom[i] = brd_ee_out;
            }
            brd_ee_state = 0; brd_ee_do = 1;
        }
        break;
    }
    case 3:                                                    /* READ: shift out MSB first */
        if (brd_ee_out_bits > 0) { brd_ee_do = brd_ee_out >> 15; brd_ee_out <<= 1; brd_ee_out_bits--; }
        else brd_ee_do = 0;
        break;
    }
}

/* a port latch or direction changed: drive the chips */
static void brd_port_written(uint32_t a)
{
    uint8_t p0 = frn_mcu_io[0x00], p2 = frn_mcu_io[0x02];
    int cs = p2 & 0x04;
    if (cs && !(brd_p2_prev & 0x04)) { brd_ee_state = 0; brd_ee_do = 1; }   /* CS rising: new command */
    if (cs) {
        if ((p0 & 0x04) && !(brd_p0_prev & 0x04)) brd_ee_clock((p0 >> 1) & 1);
    } else {
        if ((p0 & 0x20) && !(brd_p0_prev & 0x20)) brd_asic_reg = brd_p0_prev & 0x1f;
        if ((p0 & 0x40) && !(brd_p0_prev & 0x40) && (frn_mcu_io[0x400] & 0x0f)) {
            uint8_t r = brd_asic_reg & 0x0f, nib = brd_p0_prev & 0x0f;
            if ((brd_asic_reg | brd_p0_prev) & 0x10) brd_asic[r] = (brd_asic[r] & 0x0f) | nib << 4;
            else brd_asic[r] = (brd_asic[r] & 0xf0) | nib;
            if (r == 0x0e) { brd_af_busy = 40; brd_af_ready = false; }
            if (r == 0x07) {
                brd_beeper(brd_asic[7] & (brd_k100d_mode ? 0x03 : 0x01));
                if (brd_af_active() && (brd_asic[7] & 0xf0u) == 0xe0u && (brd_asic7_prev & 0xf0u) != 0xe0u)
                    k100d_lens_idx = 0;      /* KAF lens CS asserted (ASIC 7 hi 0xf0 -> 0xe0) */
                brd_asic7_prev = brd_asic[7];
            }
            if (brd_k100d_mode && r == 0x09) {
                /* K100D built-in flash pop-up latch solenoid: ASIC reg 9 bit 1 (0x02, 0xe5696 -> 0xe56b0). */
                if (!(brd_asic9_prev & 0x02) && (brd_asic[9] & 0x02) && !k100d_flash_up) {
                    k100d_flash_up = true;
                    if (getenv("FRN_FLASH_LOG") || getenv("FRN_COMPANION_PWRLOG"))
                        fprintf(stderr, "[flash] K100D built-in flash popped up (solenoid at %llu)\n",
                                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
                }
                brd_asic9_prev = brd_asic[9];
            }
            if (brd_k100d_mode && r == 0x0b) {
                /* K100D P-TTL IGBT strobe trigger: ASIC reg 0x0b bit 6 (0x40, 0xeaa98 / 0xdb0da). */
                if (k100d_flash_up && !(brd_asicb_prev & 0x40) && (brd_asic[0x0b] & 0x40)) {
                    if (getenv("FRN_FLASH_LOG") || getenv("FRN_CAP_LOG"))
                        fprintf(stderr, "[flash] K100D strobe fired (cap=0x%02x at %llu)\n",
                                (unsigned)(k100d_flash_cap_q8 >> 8),
                                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
                    if (k100d_flash_cap_q8 > 0xb000) k100d_flash_cap_q8 = 0xb000;
                }
                brd_asicb_prev = brd_asic[0x0b];
            }
            if (getenv("FRN_COMPANION_PWRLOG"))
                fprintf(stderr, "[companion] asic reg %x <- %02x at %llu\n", r, brd_asic[r],
                        (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
        }
    }
    if ((brd_p2_prev & 0x08) && !(p2 & 0x08)) { brd_af_busy = 0; brd_af_ready = false; k100d_af_rx_idx = 0; }
    brd_p0_prev = p0;
    brd_p2_prev = p2;
    if (getenv("FRN_COMPANION_PWRLOG") && a != 0 && a != 0x400) {
        static uint8_t last[16]; uint32_t port = a & 0xf;
        uint8_t out = frn_mcu_io[port] & frn_mcu_io[0x400 + port];
        if (out != last[port] && port != 0)
            fprintf(stderr, "[companion] port %x out %02x (ddr %02x) at %llu\n", port, out, frn_mcu_io[0x400 + port],
                    (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
        last[port] = out;
    }
}

/* the level of each input pin of a port, as the board drives it */
static uint8_t brd_port_pins(uint32_t a)
{
    /* only ports 0-5, 7 and D have external inputs on this board; the others read back their own
     * output latch (nothing drives them) */
    if (!(a <= 5 || a == 7 || a == 0x0D)) return frn_mcu_io[a];
    uint8_t pins = brd_pin_in[a];
    if (a == 0) {
        uint8_t p0 = frn_mcu_io[0x00];
        pins |= 0x01;                                          /* P0.0 pull-up */
        if (frn_mcu_io[0x02] & 0x04) {
            pins = (pins & ~0x01) | (brd_ee_do & 1);
        } else if (!(p0 & 0x40) && !(frn_mcu_io[0x400] & 0x0f)) {
            uint8_t r = brd_asic_reg & 0x0f, v = brd_asic[r];
            if (r == 1) {
                uint8_t sel = brd_asic[5] & 0x70;
                v = sel == 0x60 ? brd_sw_row[0] : sel == 0x50 ? brd_sw_row[1] : sel == 0x30 ? brd_sw_row[2] : v;
                if (brd_k100d_mode && k100d_flash_up) v &= ~0x20;    /* FLPOP switch active-low while flash is up */
            }
            uint8_t nib = ((brd_asic_reg | p0) & 0x10) ? v >> 4 : v & 0x0f;
            pins = (pins & 0xf0) | nib;
        }
    }
    if (a == 5) pins = brd_af_ready ? (pins & ~0x80) : (pins | 0x80);
    return pins;
}

/* The SD card-slot switch: companion port 1 bit 5, low while a card is in the slot (the switch record's
 * byte 0 bit 0x20 -> the program's "card present", which enables the top-LCD shot counter -- without it the
 * counter reads "----" as with no card -- and the reading of MODSET.TXT). Closed whenever FRN_SD gives a card
 * image; FRN_CARD_SLOT=0 opens it (a camera whose card is readable but whose slot switch says empty: the
 * pre-0b2aa67261 behaviour the no-card scenarios are pinned to). */
static uint8_t brd_slot_mask(void)
{
    static int m = -1;
    if (m < 0) {
        const char *s = getenv("FRN_CARD_SLOT"), *sd = getenv("FRN_SD");
        m = ((!s || atoi(s)) && sd && *sd) ? 0xdf : 0xff;
    }
    return m;
}

static void k100d_eeprom_defaults(void)
{
    /* Nominal synthetic SAFOX VIII defaults in the companion 93C86 EEPROM (mirrored at 0x3ec00..0x3f3ff
     * by 0xe8400), used only when no FRN_COMPANION_EEPROM file is supplied.  Leaving 0x3f288 zero causes
     * 0xd0276 -> 0xcea5a to underflow count 0 -> 0xffffffff on the first AF readout.
     * Provenance:
     *   - ROM-proven constants: line_len {116x3, 88x5, 52x2} (0xcffa4..0xd0152 buffer strides 0xe8/0xb0/0x68),
     *     window widths 0x26/0x2c (0xcffb0 / 0xd005e / 0xd4cb8), sensor-present mask 0xeee69f8d (0xcf7ba).
     *   - Synthetic ideal sensor calibration: uniform flat-field PRNU shading 0xf0 across 0x3ec02..0x3f199
     *     (1432 B), 20x unity channel gains 0x0100 (1.0 in 8.8), zero focus-shift offsets, nominal AGC 0x3c.
     *   - Shared SAFOX VIII timing/tolerance defaults (a_off, ab_gap, target 0x0384, clamp 0x02a4, SAFOX
     *     config 0xf7f2 / 0x77x12, af_tol): nominal values matching the K10D/K100D SAFOX VIII EEPROM layout. */
    uint8_t ee[2048] = { 0 };
    static const uint8_t win_w[11] = { 0x26, 0x28, 0x26, 0x28, 0x36, 0x2c, 0x2c, 0x2c, 0x2c, 0x2c, 0x2c };
    static const uint8_t line_len[10] = { 116, 116, 116, 88, 88, 88, 88, 88, 52, 52 };
    static const uint8_t a_off[10] = { 70, 78, 62, 55, 23, 23, 23, 23, 17, 17 };
    static const uint8_t ab_gap[10] = { 124, 124, 124, 58, 58, 58, 58, 58, 142, 142 };
    static const uint8_t af_tol[20] = {
        0x0a, 0x19, 0x16, 0x00, 0x0a, 0x0a, 0x0a, 0x00, 0x02, 0x00,
        0xa6, 0x00, 0x7d, 0xc0, 0x14, 0x04, 0x19, 0x96, 0x7d, 0x56,
    };
    memset(ee + 0x002, 0xf0, 0x598);
    for (int i = 0; i < 20; i++) {
        ee[0x5c0 + 2 * i] = 0x01;
        ee[0x610 + 2 * i] = 0x01;
        ee[0x638 + i] = 0x3c;
    }
    ee[0x650] = 0x03; ee[0x651] = 0x84; ee[0x652] = 0x02; ee[0x653] = 0xa4;
    memcpy(ee + 0x674, win_w, sizeof(win_w));
    memcpy(ee + 0x688, line_len, sizeof(line_len));
    memcpy(ee + 0x692, a_off, sizeof(a_off));
    memcpy(ee + 0x69c, ab_gap, sizeof(ab_gap));
    ee[0x6ae] = 0xf7; ee[0x6af] = 0xf2;
    memset(ee + 0x6b0, 0x77, 12);
    ee[0x6bc] = 0xee; ee[0x6bd] = 0xe6; ee[0x6be] = 0x9f; ee[0x6bf] = 0x8d;
    memcpy(ee + 0x6c0, af_tol, sizeof(af_tol));
    for (int i = 0; i < 1024; i++) brd_eeprom[i] = (uint16_t)(ee[2 * i] << 8 | ee[2 * i + 1]);
}

static void brd_init(void)
{
    k10d_lens_on = true;
    k10d_lens_zoom = 1;
    const char *lens_env = getenv("FRN_LENS");
    if (lens_env && *lens_env) {
        if (!strcmp(lens_env, "none") || !strcmp(lens_env, "0") || !strcmp(lens_env, "off"))
            k10d_lens_on = false;
        else if (!strcmp(lens_env, "28") || !strcmp(lens_env, "28mm"))
            k10d_lens_zoom = 0;
        else if (!strcmp(lens_env, "80") || !strcmp(lens_env, "80mm"))
            k10d_lens_zoom = 2;
    }
    /* input pins idle high (pull-ups); port 1 bit 2 low = power switch ON; port 5 bits 0-2 are the
     * main CPU's request/power/busy lines (low until it drives them) */
    memset(brd_pin_in, 0xff, sizeof(brd_pin_in));
    brd_pin_in[1] = 0xfb & brd_slot_mask();
    if (brd_k100d_mode) brd_pin_in[3] &= ~0x40;                /* K100D charge cam idle 0 (0xe49fe / 0xede28) */
    else if (k10d_lens_on) brd_pin_in[3] = (brd_pin_in[3] | 0x10) & ~0x80;  /* K10D KAF contacts b1=1, b2=0 */
    brd_pin_in[5] &= ~0x07;
    /* FRN_COMPANION_PINS=port:value,... overrides input pin levels (hex port 0-F, byte value) */
    for (const char *e = getenv("FRN_COMPANION_PINS"); e && *e; ) {
        char *x; long port = strtol(e, &x, 16);
        if (*x != ':') break;
        long val = strtol(x + 1, &x, 0);
        if (port >= 0 && port < 16) brd_pin_in[port] = val;
        e = (*x == ',') ? x + 1 : x;
    }
    memset(brd_asic, 0xff, sizeof(brd_asic));
    if (brd_k100d_mode) {
        brd_asic[0] &= ~0x08;                                  /* K100D card door closed (0 = closed, 0xe5018) */
        brd_asic[2] &= ~0x20;                                  /* K100D KAF lens aperture ring in 'A' position (0xdfb28) */
        brd_asic[3] &= ~0x30;                                  /* K100D: AC (bit 4=0) + MF (bit 5=0); bit 7 FUNC=1, bit 6 cam=1 */
        brd_asic[4] &= ~0x02;                                  /* K100D: no external hotshoe flash attached (0xc4254 / 0xc4dd8) */
        brd_asic[9] &= ~0xfcu;                                 /* K100D: AF-point LEDs off at reset (keep bit 1 = 1) */
    } else {
        brd_asic[3] &= ~0x90;                                  /* K10D: power OK + AC */
        if (k10d_lens_on) {
            brd_asic[2] &= ~0x20;                              /* K10D KAF aperture ring in 'A' position (0x3c129.b0 = 0) */
            brd_asic[4] = (brd_asic[4] & ~0x70) | 0x30;        /* K10D KAF contacts b6..4 = 0x30 -> 0x3c129 = 0x32 */
        }
    }
    /* FRN_COMPANION_ASIC=reg:value,... overrides initial ASIC register values (hex reg 0-F, byte value) */
    for (const char *e = getenv("FRN_COMPANION_ASIC"); e && *e; ) {
        char *x; long reg = strtol(e, &x, 16);
        if (*x != ':') break;
        long val = strtol(x + 1, &x, 0);
        if (reg >= 0 && reg < 16) brd_asic[reg] = (uint8_t)val;
        e = (*x == ',') ? x + 1 : x;
    }
    brd_asic7_prev = brd_asic[7];
    brd_asic9_prev = brd_asic[9];
    brd_asicb_prev = brd_asic[0x0b];
    if (brd_af_active()) k100d_eeprom_defaults();
    brd_eeprom[0x3e0] = brd_eeprom[0x3e1] = brd_eeprom[0x3e2] = 0x0505;
    const char *e = getenv("FRN_COMPANION_EEPROM");
    FILE *f = e ? fopen(e, "rb") : NULL;
    if (f) {
        uint8_t b[2048];
        size_t n = fread(b, 1, sizeof(b), f);
        fclose(f);
        for (size_t i = 0; i + 1 < n; i += 2) brd_eeprom[i / 2] = b[i] << 8 | b[i + 1];
        fprintf(stderr, "[companion] EEPROM: %zu bytes from %s\n", n, e);
    }
    const char *bm = getenv("FRN_BOOT_MENU");                 /* hold MENU from power-on */
    if (bm && atoi(bm)) brd_sw_row[0] &= ~0x80;
}
/*
 * ---- the link to the main CPU ----
 *
 * Handshake lines (main GPIO byte 0x50000106): the main drives bits 5/6/7 (power / request / busy),
 * which reach the companion as port 5 bits 1/0/2; the request also drives external interrupt bank 1
 * channel 0 (vector 37). The companion drives port A bits 7/6 (power-ack / busy) back as main bits
 * 0/1, and port 3 bit 0 (SO0, high at power-on while MENU is held) as main bit 3. A busy rising edge
 * outside a transfer is the main's vector 31 (the companion has a message); a power-ack rising edge
 * is the main's vector 30 (capture/release sync).
 *
 * Serial link: the companion's channel 3 (0xC0, clock-synchronous) clocks it. Per byte (measured on
 * the lines): the companion raises busy, the main preloads its SPI data register (0x5c004043) and
 * raises request; the companion's request interrupt loads its SODR, which clocks the byte -- its
 * byte to the main, the main's preloaded byte into its SIDR; then busy drops, request drops. A transfer is "in progress" from the first byte until the
 * companion re-arms its request interrupt (ENIR1 bit 0 written 1).
 */
static uint8_t lk_main_lines, lk_main_tx, lk_main_rx, lk_pa_prev;
static bool lk_main_busy;                    /* the main SPI's BUSY: preloaded, not yet clocked */
static bool lk_in_txn;
bool k10d_lk_irq31, k10d_lk_irq30;

static uint8_t lk_out(uint32_t a)               /* a port's driven output levels (DDR = 1 bits) */
{
    return frn_mcu_io[a] & frn_mcu_io[0x400 + a];
}

uint8_t k10d_companion_link_lines(uint8_t stored)
{
    uint8_t pa = lk_out(0x0A), v = stored & 0xf4;
    if (pa & 0x80) v |= 0x01;
    if (pa & 0x40) v |= 0x02;
    if (lk_out(0x03) & 0x01) v |= 0x08;
    static int last = -1;
    if (getenv("FRN_COMPANION_UARTLOG") && v != last)
        fprintf(stderr, "[companion] link main reads lines 0x%02x (pa out 0x%02x ddr 0x%02x)\n", v, pa, frn_mcu_io[0x40A]);
    last = v;
    return v;
}

void k10d_companion_link_main_write(uint8_t v)
{
    if (getenv("FRN_COMPANION_UARTLOG") && v != lk_main_lines)
        fprintf(stderr, "[companion] link main writes lines 0x%02x\n", v);
    lk_main_lines = v;
    k10d_companion_set_pin(5, 0, (v >> 6) & 1);              /* request */
    k10d_companion_set_pin(5, 1, (v >> 5) & 1);              /* power */
    k10d_companion_set_pin(5, 2, (v >> 7) & 1);              /* busy */
    frn_mcu_extint(1, 0, (v >> 6) & 1);
}

void k10d_companion_link_txn_start(void) { }

/* the main's data write only preloads its shift register; the companion clocks the byte */
/* main_ic/pc/rp: the main CPU's state at the data write, so a message can be traced back to the main's
 * code (the effect trace indexes calls by the main's icount) */
void k10d_companion_link_tx(uint8_t byte, uint32_t pc, uint32_t rp, uint64_t main_ic)
{
    lk_main_tx = byte;
    lk_main_busy = true;
    if (getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link main preloads 0x%02x main ic %llu pc 0x%08x rp 0x%08x\n", byte,
                (unsigned long long)main_ic, pc, rp);
}

void k10d_companion_link_clock(void)
{
    if (getenv("FRN_COMPANION_UARTLOG")) fprintf(stderr, "[companion] link main starts a transfer\n");
}

/* channel 3's other end: the companion clocks a byte out of its SODR and the main's preloaded byte in */
static uint8_t lk_xfer(void *opaque, uint8_t comp_tx)
{
    lk_main_rx = comp_tx;
    lk_in_txn = true;
    if (getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link main->comp 0x%02x comp->main 0x%02x at %llu\n", lk_main_tx, comp_tx,
                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
    return lk_main_tx;
}

uint8_t k10d_companion_link_rx(void) { return lk_main_rx; }

/* the main SPI status BUSY bit (0x0400): the main's driver (gpio_dsp_ack_check) waits on it after
 * raising request, then reads the byte -- so it is set from the main's data write until the
 * companion's clock has shifted the byte */
int k10d_companion_link_busy(void) { return lk_main_busy; }

/* The main CPU's start: the program drives port D bit 0 high (DDRD/PDRD bit 0, 0x000E7B0C) in the
 * routine that powers the main processor up; the main CPU starts on that first rise. The pin later
 * drops while the main keeps running (the language screen stays up on the camera), so it is not
 * simply the main's supply -- what the later levels mean is not known, and they are ignored. */
int k10d_companion_main_power(void)
{
    static bool started;
    if (!started && (frn_mcu_io[0x0D] & frn_mcu_io[0x40D] & 0x01)) started = true;
    return started;
}

/* k10d_companion_link_irq31 / irq30 are inlined in hw/frn/k10d_companion.h */

/* port A or its direction changed: edges on the lines to the main */
static void lk_port_a_changed(void)
{
    uint8_t pa = lk_out(0x0A), rise = pa & ~lk_pa_prev;
    if ((rise & 0x40) && getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link busy rises (main req %d, in txn %d) -> vec31 %s\n",
                !!(lk_main_lines & 0x40), lk_in_txn, (!(lk_main_lines & 0x40) && !lk_in_txn) ? "yes" : "no");
    /* no attention edges while a transfer runs (the main firmware relies on it -- on the board this is
     * its own interrupt masking during a transfer, not modelled here); FRN_COMPANION_TXNMASK=0 lifts it */
    static int mask = -1;
    if (mask < 0) { const char *m = getenv("FRN_COMPANION_TXNMASK"); mask = !(m && m[0] == '0'); }
    if ((rise & 0x40) && !(lk_main_lines & 0x40) && !(mask && lk_in_txn)) k10d_lk_irq31 = true;
    if (rise & 0x80) k10d_lk_irq30 = true;
    if (((pa ^ lk_pa_prev) & 0x80) && getenv("FRN_COMPANION_UARTLOG"))
        fprintf(stderr, "[companion] link ack line %s at %llu\n", (pa & 0x80) ? "rises" : "falls",
                (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
    lk_pa_prev = pa;
}
void k10d_companion_set_pin(int port, int bit, int level)
{
    if (level) brd_pin_in[port & 15] |= 1u << bit; else brd_pin_in[port & 15] &= ~(1u << bit);
}
/* The segment-LCD driver (top LCD + viewfinder display): on the companion's serial channel 0 (clock-synchronous,
 * SOT0/SCK0 on flex T910), selected by port 1 bit 6 (high). Measured on stock 1.31: with the select high the
 * program sends address/data pairs, address 0x70-0x7F then one data byte -- 16 bytes (128 segments) of display
 * memory, sent only when the shown content changes (all zero at power-on, drawn after the setup screens, a few
 * bits after a shot, all zero in playback). The program also clocks 19-byte reads (0xFF out) with the select
 * high; they read back 0xFF here, as with nothing connected. Known so far: byte 0x78 bits 4 and 7 = RAW (the
 * RAW button and the file-format setting toggle both); 0x72 bit 7, 0x76 bit 4, 0x7E bit 5, 0x7F bit 2 are
 * viewfinder segments lit only while the meter is on (they go dark ~10 s after the last input, with the
 * viewfinder illumination -- the PPG at 0x13A-0x13F, routed to its pin by 0x42D bit 1 / 0x092 bit 0 -- and
 * come back on any button). All bytes are zero while the rear screen shows a menu or playback.
 * k10d_lcd_ram() exposes the memory to the GUI; FRN_LCDLOG=1 logs every change with the main CPU's
 * instruction count. */
static uint8_t lcd_ram[16];
static int lcd_sel, lcd_addr = -1;
uint8_t k10d_lcd_ram(int i) { return (i >= 0 && i < 16) ? lcd_ram[i] : 0; }
/* ASIC reg 9 = the 11-point SAFOX VIII AF-LED matrix selector (companion 0x3c00a -> nibble bus);
 * the display lights the point whose 0xFC5E0 value matches (bit 1 / 0x02 is a separate status bit). */
uint8_t k10d_af_leds(void) { return brd_asic[9]; }
/* K100D 11-point SAFOX VIII AF-LED matrix (companion ROM 0xfc784 / 0xe2482 / 0xe24fc / 0xe6f36):
 *   Power / brightness rail (0xe1fec on, 0xe2072 off, 0xe7994 test): PDRF bit 4 low and PPG reg 0x92 bit 0 high.
 *     When the rail is off, 0xe2072 clamps ASIC reg 9 to 0x7c (and reg 8/10 to idle states), so the matrix is dark.
 *   ASIC reg 9 bits 7:4 = row select: 0x10 top (3), 0x20 mid-inner (3), 0x80 mid-wings (2), 0x40 bottom (3).
 *   ASIC reg 9 bits 3:2 = Left (0x04) and Center (0x08) columns, active high.
 *   Right column = (ASIC reg 8 bit 0 == 1) && (ASIC reg 10 bit 0 == 0): 0xe2482 sets r8.b0=1, r10.b0=0 for right
 *     column / all-11 and clears r8.b0=0 for left/center; 0xe24fc (off) clears r9 & 0xfc and sets r10.b0=1;
 *     0xe6f36 (test) leaves r8.b0=1 and drives r10.b0=0 only for right-column cases.
 * Returns an 11-bit mask in Pentax diamond order: 0..2 top L/C/R, 3..7 mid FL/L/C/R/FR, 8..10 bottom L/C/R. */
uint16_t k100d_af_leds(void)
{
    if (!(frn_mcu_io[0x92] & 0x01u) || (frn_mcu_io[0x0f] & 0x10u)) return 0;
    static const uint8_t row[11] = { 0x10, 0x10, 0x10,  0x80, 0x20, 0x20, 0x20, 0x80,  0x40, 0x40, 0x40 };
    static const uint8_t col[11] = {    0,    1,    2,     0,    0,    1,    2,    2,     0,    1,    2 };
    uint8_t r9 = brd_asic[9];
    bool col_on[3] = {
        (r9 & 0x04u) != 0,
        (r9 & 0x08u) != 0,
        (brd_asic[8] & 0x01u) != 0 && (brd_asic[10] & 0x01u) == 0,
    };
    uint16_t mask = 0;
    for (int i = 0; i < 11; i++) {
        if ((r9 & row[i]) && col_on[col[i]]) mask |= (uint16_t)(1u << i);
    }
    return mask;
}
static void lcd_select(uint8_t p9)
{
    /* The UART0 Top-LCD/VF chip-select is Port 9 bit 5, ACTIVE-LOW (adc_flash_sr_ops_7.c:918-1035:
     * IO8(0x9) &= ~0x20 before each addr/data, |= 0x20 after). Gating on P9.5 (not the coincidentally-
     * idle-high Port 1 bit 6) keeps lens/EEPROM/flash UART0 transfers from polluting lcd_ram. */
    int sel = (p9 & 0x20u) == 0;
    if (sel && !lcd_sel) lcd_addr = -1;                    /* P9.5 falling edge: a new transaction, address first */
    lcd_sel = sel;
}
static uint8_t lcd_xfer(void *opaque, uint8_t tx)
{
    static int log = -1;
    if (log < 0) log = getenv("FRN_LCDLOG") ? 1 : 0;
    if (!lcd_sel) {
        if (brd_af_active() && (brd_asic[7] & 0xf0u) == 0xe0u) {
            if (brd_k100d_mode) {
                /* Emulated 50 mm KAF lens reply using the K100D companion ROM's own built-in 16-byte KAF
                 * reference packet (0xe022a..0xe027a), NOT data read from a physical lens:
                 * 0x18 header (2-of-5 popcount=2, classic KAF 0x0008), 0x41 (non-KAF2), 0xfb trailer (2-of-3). */
                static const uint8_t kaf_rom[19] = {
                    0x18, 0xd4, 0x2d, 0xb5, 0x86, 0x03, 0x4f, 0x41,
                    0x51, 0x28, 0x89, 0x3c, 0x01, 0x11, 0xa6, 0xfb,
                    0x00, 0x00, 0x00,
                };
                return k100d_lens_idx < (int)sizeof(kaf_rom) ? kaf_rom[k100d_lens_idx++] : 0xff;
            }
            /* Real KAF packets captured via CPUCOM cmd 0x60 from physical K10D Body #1 (38BA18BB)
             * with a Tamron AF 28-80mm f/3.5-5.6 mounted (lens_id 0x83, contacts 0x32, word8 53):
             *   [0] 28.1 mm (inf), [1] 52.5 mm (inf, default), [2] 80.0 mm. */
            static const uint8_t tamron_kaf[3][19] = {
                { 0x28, 0x94, 0x43, 0x5e, 0xa3, 0x86, 0x95, 0x51,
                  0xb4, 0x78, 0x72, 0x44, 0x01, 0x39, 0x52, 0x03, 0xff, 0xff, 0xff },
                { 0x28, 0x94, 0x43, 0x81, 0x84, 0x66, 0x90, 0x51,
                  0x55, 0x9a, 0x69, 0x34, 0x01, 0x46, 0x63, 0xfb, 0xff, 0xff, 0xff },
                { 0x28, 0x94, 0x46, 0xfc, 0x72, 0x26, 0xee, 0x51,
                  0x81, 0xab, 0x60, 0x28, 0x01, 0x51, 0x63, 0xfb, 0xff, 0xff, 0xff },
            };
            const uint8_t *pkt = tamron_kaf[k10d_lens_zoom];
            return k100d_lens_idx < 19 ? pkt[k100d_lens_idx++] : 0xff;
        }
        return 0xff;
    }
    if (lcd_addr < 0) {
        if (tx >= 0x70 && tx <= 0x7f) lcd_addr = tx & 0x0f;
    } else {
        if (log && lcd_ram[lcd_addr] != tx)
            fprintf(stderr, "[lcd] %x: %02x -> %02x main %ld\n", 0x70 + lcd_addr, lcd_ram[lcd_addr], tx, k10d_main_ic());
        lcd_ram[lcd_addr] = tx; lcd_addr = -1;
    }
    return 0xff;
}

/* The shutter's sounds, from the companion's drive lines (measured on stock 1.31, capture scenario, main
 * instruction counts): the release is a port 2 bit 2 pulse train (232.95M, 13 pulses), then port 5 bit 1 rises
 * (233.19M) with a ~5 ms burst of bit 3/4 magnet pulses under it -- mirror up, both curtains. The charge motor
 * then steps port 8 bits 3-5 through its phases (233.23M, then 236.9M-251.4M, ~0.45 s). A later port 5 bit 1
 * burst with no port 2 train before it (285.3M) is not a release and makes no sound here. So: the release click
 * on the port 5 bit 1 rise that follows a port 2 train; the closing click (second curtain, mirror down) and the
 * motor at the start of the next motor run (the port 8 change ~1.5k instructions after the release is part of
 * the release, not the motor: changes within ~30 ms of it are ignored); any other motor run (a gap of more than ~0.3 s between phase changes
 * starts a new one) just whirs. */
static bool k100d_shutter_exposed;
bool k100d_shutter_consume_exposed(void)
{
    bool v = k100d_shutter_exposed;
    k100d_shutter_exposed = false;
    return v;
}

static inline void sub_shutter_sound(uint32_t a, uint8_t v)
{
    static uint8_t p2 = 0xff, p5 = 0xff, p8 = 0xff;
    static long last_p2_pulse = -1000000000L, last_p8_main = -1000000000L, release_main;
    static int armed;                          /* a release happened: the next motor run closes the shutter */
    if (brd_k100d_mode) {
        /* K100D companion drive lines (measured on stock FWDC156B.BIN capture):
         *   - Port 8 bit 3 is the Shake Reduction coil PWM H-bridge (0xdd2ec), NOT the charge motor.
         *   - Port 2 bit 0 (0x01) and bit 1 (0x02) are the 1st- and 2nd-curtain holding magnets:
         *     both rise before mirror-up (0xe9490/0xe9496); P2.0 falls to fire 1st curtain (0xe9e4a,
         *     K10D_SND_RELEASE), then P2.1 falls after the exposure interval to close 2nd curtain
         *     (0xe9f8a, K10D_SND_CLOSE -- 7.6 ms later at 1/125 s).
         *   - Port 5 bit 1 rises (0xebc0e) at the start of the post-exposure mirror-down + shutter
         *     charge cam run (cam 180->355 -> K10D_SND_MOTOR). */
        if (a == 2) {
            if (p2 != 0xff) {
                if ((p2 & 0x03) == 0x03 && !(v & 0x01) && (v & 0x02)) {
                    k10d_sound_event(K10D_SND_RELEASE, 0, 0);
                    k100d_shutter_exposed = true;
                    armed = 1;
                } else if (armed == 1 && (p2 & 0x02) && !(v & 0x02)) {
                    k10d_sound_event(K10D_SND_CLOSE, 0, 0);
                    armed = 2;
                }
            }
            p2 = v;
        } else if (a == 5) {
            if (p5 != 0xff && armed == 2 && !(p5 & 0x02) && (v & 0x02)) {
                k10d_sound_event(K10D_SND_MOTOR, 0, 450);
                armed = 0;
            }
            p5 = v;
        }
        return;
    }
    long now = k10d_main_ic();
    if (a == 2) {
        if (p2 != 0xff && ((p2 ^ v) & 0x04)) last_p2_pulse = now;
        p2 = v;
    } else if (a == 5) {
        if (p5 != 0xff && !(p5 & 0x02) && (v & 0x02) && now - last_p2_pulse < 2000000L) {
            k10d_sound_event(K10D_SND_RELEASE, 0, 0); armed = 1; release_main = now;
        }
        p5 = v;
    } else if (a == 8) {
        if (p8 != 0xff && ((p8 ^ v) & 0x38) && !(armed && now - release_main < 1000000L)) {
            if (armed) {
                k10d_sound_event(K10D_SND_CLOSE, 0, 0); k10d_sound_event(K10D_SND_MOTOR, 0, 450); armed = 0;
            } else if (now - last_p8_main > 10000000L) {
                k10d_sound_event(K10D_SND_MOTOR, 0, 450);
            }
            last_p8_main = now;
        }
        p8 = v;
    }
}
/* The companion's clocked serial link to the camera's peripheral controller: data 0xc1, chip select 0xd1 bit 0
 * (low while selected; toggle_bit_and_call_two_routines), command byte first. FRN_PERIPH_LOG=1 logs each
 * transaction. Not the beeper: a RAW toggle sends 0x83 whether or not Set-up > Beep > RAW is ticked, and the
 * whole run's I/O (both CPUs) is identical either way -- the beep is decided before any hardware is told. */
static void sub_periph_link(uint32_t a, uint8_t v)
{
    static bool selected;
    static uint8_t tx[64]; static int ntx;
    static int log = -1;
    if (log < 0) log = getenv("FRN_PERIPH_LOG") ? 1 : 0;
    if (a == 0xd1) {
        bool s = !(v & 1);
        if (s && !selected) ntx = 0;
        if (!s && selected && log && ntx) {          /* end of a transaction: the bytes sent, command first */
            fprintf(stderr, "[periph] main %ld sub %llu tx", k10d_main_ic(),
                    (unsigned long long)(frn_mcu_env ? frn_mcu_env->icount : 0));
            for (int i = 0; i < ntx; i++) fprintf(stderr, " %02x", tx[i]);
            fprintf(stderr, "\n");
        }
        selected = s;
    } else if (a == 0xc1 && selected) {
        if (ntx < (int)sizeof tx) tx[ntx++] = v;
    }
}

/* The e-dials: the program reads the FR60 up/down counters' count registers, channel 0 at 0xB3 (front
 * e-dial -> its switch report byte 7) and channel 1 at 0xB2 (rear e-dial -> byte 8), every switch scan
 * (update_two_counter_deltas, 0x3c043/0x3c044): the change since the last scan divided by 2 is the number of
 * detents turned (an odd count takes its resync path), so a detent is 2 counts here. The counters' quadrature
 * inputs are not modelled; k10d_companion_dial() turns a dial by whole detents, + = clockwise (right).
 * Raw count per clockwise detent: K10D channel 1 (rear) counts DOWN, -2; the program negates it (byte 8 =
 * -raw), so byte 8 > 0 on clockwise, as measured on Body #2 (rear CW steps the aperture toward f/16).
 * K10D channel 0 (front) counts UP, +2, and byte 7 = +raw: inferred from that negation, not yet measured.
 * K100D has only one rear e-dial on channel 0 and negates it the same way (0xcb6ec..0xcb6fc: 0 - raw ->
 * 0x3c070), so K100D channel 0 also counts DOWN (-2) per clockwise detent (CW = zoom in / faster Tv). */
void k10d_companion_dial(int dial, int detents)
{
    static const int8_t cw_counts[2] = { +2, -2 };
    if (dial == 0 || dial == 1) {
        int8_t step = (brd_k100d_mode && dial == 0) ? -2 : cw_counts[dial];
        frn_mcu_udc_add(dial, (uint8_t)(step * detents));
    }
}

/* ---- the body's hooks into the chip (FrnMcuBody) ---- */

static uint16_t k10d_adc_in[16];

static inline uint8_t k100d_ee_byte(unsigned off)
{
    uint16_t w = brd_eeprom[(off >> 1) & 0x3ff];
    return (off & 1) ? (w & 0xff) : (w >> 8);
}

/* Synthetic optical bar target + closed-loop lens focus state for K100D SAFOX VIII (0xd016e -> 0xd0ef4):
 * ADC0 ch 1 is inverted by the firmware (~adc & 0x3ff) - dark_avg (0xd0f48..0xd0f58), so high ADC (0x380)
 * is dark and low ADC (0x120) is bright.  A-half samples the continuous aperiodic bar profile at x = idx,
 * and B-half samples at x = idx + defocus_px, where defocus_px = (k100d_af_pos - k100d_af_target) * gain.
 * Starts out-of-focus by default (+512 encoder steps = +2.0 px) so AF visibly drives the motor to lock;
 * FRN_AF_DEFOCUS=<signed_steps> overrides the initial lens position (0 = in focus, <0 = back-focus). */
static int k100d_af_pos = 512;
static int k100d_af_target;
static int k10d_af_slack = -1;      /* barrel coupling slack position in [0, backlash]; -1 = engaged on first move */
static uint32_t k100d_af_acc;

static uint16_t k100d_bar_sample(int x_q8)
{
    static const uint8_t bar_widths[] = { 7, 5, 9, 6, 11, 5, 8, 7, 10, 6, 9, 5, 8, 7, 13, 6, 9, 7 };
    int x = x_q8 >> 8, frac = x_q8 & 0xff;
    /* Evaluate integer sample at x and x+1, then linearly interpolate by frac/256 */
    int s[2] = { 0x360, 0x360 };
    for (int k = 0; k < 2; k++) {
        int xi = x + k;
        if (xi < 0) xi = 0;
        int pos = 0, bright = 0;
        for (size_t i = 0; i < sizeof(bar_widths); i++) {
            int next = pos + bar_widths[i];
            if (xi < next) {
                s[k] = (xi == pos || xi == next - 1) ? 0x240 : (bright ? 0x120 : 0x360);
                break;
            }
            pos = next;
            bright = !bright;
        }
    }
    return (uint16_t)((s[0] * (256 - frac) + s[1] * frac + 128) >> 8);
}

static uint16_t k100d_safox_adc(void)
{
    uint16_t rlr = 0, tmr = frn_mcu_tmr0(&rlr);
    int line = -1, r5 = 0;
    if (rlr == 0x1c8) { line = 2; r5 = 0x1c9; }
    else if (rlr == 0x1d0) { line = 0; r5 = 0x1d1; }
    else if (rlr == 0x1d8) { line = 1; r5 = 0x1d9; }
    else if (rlr == 0x78f) {                                   /* lines 3..9 combined sweep (0xd003e..0xd0150) */
        if (tmr >= 0x660) { line = 3; r5 = 0x790; }
        else { line = 9 - (tmr / 0x110); r5 = (10 - line) * 0x110; }
    }
    int idx = -1, half = 0;
    if (line >= 0 && line < 10) {
        int len = k100d_ee_byte(0x688 + line);
        int a_start = r5 - k100d_ee_byte(0x692 + line);
        int b_start = a_start - len - k100d_ee_byte(0x69c + line);
        if (tmr < a_start && tmr >= a_start - len) { idx = a_start - 1 - tmr; half = 0; }
        else if (tmr < b_start && tmr >= b_start - len) { idx = b_start - 1 - tmr; half = 1; }
    }
    if (idx < 0) return 0x380;                                 /* dark reference / guard band */
    /* Lens focus-screw sensitivity (encoder steps per SAFOX pixel of defocus), matching each mounted
     * lens's KAF ROM K-value: K100D 50 mm ROM = 256 steps/px; Body #1 Tamron AF 28-80mm = 356 (28.1 mm),
     * 184 (52.5 mm), 95 (80.0 mm) from Body #1's KAF packets. */
    static const int tamron_steps_per_px[3] = { 356, 184, 95 };
    int steps_per_px = brd_k100d_mode ? 256 : tamron_steps_per_px[k10d_lens_zoom];
    int defocus_q8 = ((k100d_af_pos - k100d_af_target) * 256) / steps_per_px;
    if (defocus_q8 > 10 * 256) defocus_q8 = 10 * 256;
    if (defocus_q8 < -10 * 256) defocus_q8 = -10 * 256;
    /* Per 0xfb12c (20-window A/B pointer table): lines 0..2 clock out A then B (B = A + 232 B),
     * whereas lines 3..9 clock out B then A (B = A - 176/-104 B).  Shifting B relative to A by the
     * same optical defocus therefore applies opposite signs to half==1 across the two groups. */
    int shift = half ? (line < 3 ? -defocus_q8 : defocus_q8) : 0;
    return k100d_bar_sample((idx + 12) * 256 + shift);
}

static int k100d_af_run_pulses;

static inline void k100d_af_motor_tick(void)
{
    /* K100D AF motor on shared Port 5 b4-3 H-bridge when Port F b4-3 == 00 (0xccb88 / 0xcccc2):
     * 0x08 = dir -1 (near->far), 0x10 = dir +1 (far->near), 0x00 = brake, 0x18 = coast (OCU2/3 PWM ramp).
     * Each encoder notch clocks TMR2 external TIN2 + EIRR1 ch5 (vec 42, 0xcc750). */
    static int active_dir, af_log = -1;
    static uint32_t idle_phi;
    if (af_log < 0) af_log = getenv("FRN_AF_LOG") ? 1 : 0;
    uint8_t drive = ((frn_mcu_io[0x40f] & 0x18) == 0x18 && (frn_mcu_io[0x0f] & 0x18) == 0x00)
                  ? ((frn_mcu_io[0x05] | ~frn_mcu_io[0x405]) & 0x18) : 0;
    if (drive != 0x08 && drive != 0x10) {
        k100d_af_acc = 0;
        if (k100d_af_run_pulses) {
            idle_phi += frn_mcu_cpi;
            if (idle_phi >= 200000u) {                         /* >12 ms idle -> end of move (past PWM brake/coast) */
                if (af_log) {
                    fprintf(stderr, "[%s] stop  pulses=%d pos=%d err=%d\n",
                            brd_k100d_mode ? "k100d-af" : "k10d-af",
                            k100d_af_run_pulses, k100d_af_pos, k100d_af_pos - k100d_af_target);
                }
                active_dir = 0;
                k100d_af_run_pulses = 0;
                idle_phi = 0;
            }
        }
        return;
    }
    idle_phi = 0;
    /* KAF packet byte 1 bit 6 (0x3c101 & 0x40) encodes the lens's mechanical screwdrive direction
     * (K10D shutter_mirror_ops_2.c:340): 1 = standard (K100D ROM 0xd4), 0 = reversed (Body #1 Tamron 0x94). */
    int dir = (drive == 0x08) ? -1 : +1;
    if (!brd_k100d_mode) dir = -dir;
    if (dir != active_dir) {
        if (af_log && k100d_af_run_pulses) {
            fprintf(stderr, "[%s] stop  pulses=%d pos=%d err=%d\n",
                    brd_k100d_mode ? "k100d-af" : "k10d-af",
                    k100d_af_run_pulses, k100d_af_pos, k100d_af_pos - k100d_af_target);
        }
        active_dir = dir;
        k100d_af_run_pulses = 0;
    }
    /* Screw-drive barrel backlash (encoder pulses absorbed before the focus barrel engages after a
     * drive-direction reversal), taken directly from K10D's own backlash formula in
     * shutter_mirror_ops_4.c:337 (0x000cdc12):
     *   N = (ee[0x3f2c0] + (kaf[7] & 0x0f) * 4) * ee16[0x3f2c8] >> 8
     * For Body #1's EEPROM (0x3f2c0=0x0a body gearbox, 0x3f2c8=0x0200 encoder scale) and Body #1's
     * Tamron AF 28-80mm KAF packet byte 7 (0x51 -> low nibble 1 * 4 = 4), N = (10 + 4) * 2 = 28 pulses.
     * Note: N is the firmware's estimate from EEPROM + KAF pkt[7], not a direct mechanical measurement
     * of the physical Tamron's lash (worth measuring on Body #1).  Without this deadband, any slight
     * reversal (e.g. 28 mm) turns the firmware's 28-pulse backlash take-up into real optical motion
     * and creates a limit cycle. */
    int backlash = 0;
    if (!brd_k100d_mode) {
        int scale = (k100d_ee_byte(0x6c8) << 8) | k100d_ee_byte(0x6c9);
        int base = k100d_ee_byte(0x6c0) + (0x51 & 0x0f) * 4;   /* Body #1 Tamron KAF pkt[7] = 0x51 */
        backlash = scale ? ((base * scale) >> 8) : base;
    }
    static const uint32_t af_step_phi = 8000;                  /* ~0.48 ms/pulse @ 16.5 MHz */
    for (k100d_af_acc += frn_mcu_cpi; k100d_af_acc >= af_step_phi; k100d_af_acc -= af_step_phi) {
        if (af_log && k100d_af_run_pulses == 0) {
            fprintf(stderr, "[%s] start drive=0x%02x dir=%+d pos=%d err=%d\n",
                    brd_k100d_mode ? "k100d-af" : "k10d-af",
                    drive, dir, k100d_af_pos, k100d_af_pos - k100d_af_target);
        }
        if (backlash > 0) {
            if (k10d_af_slack < 0) k10d_af_slack = (dir > 0) ? backlash : 0;
            if (dir > 0) {
                if (k10d_af_slack < backlash) k10d_af_slack++;
                else k100d_af_pos++;
            } else {
                if (k10d_af_slack > 0) k10d_af_slack--;
                else k100d_af_pos--;
            }
        } else {
            k100d_af_pos += dir;
        }
        k100d_af_run_pulses++;
        frn_mcu_af_pulse();
    }
}

/* the A/D inputs: FRN_COMPANION_ADC=ch:value,... (10-bit), else 0x300 (channel 1: 0x080) */
static uint16_t k10d_adc(int ch)
{
    if (brd_af_active() && (ch & 15) == 1 && (frn_mcu_io[0x79] & 0x0cu) == 0x04u)
        return k100d_safox_adc();                              /* SAFOX VIII external pixel-clock readout */
    if (brd_k100d_mode && (ch & 15) == 2 && !k100d_adc2_override)
        return (uint16_t)(k100d_flash_cap_q8 >> 8);            /* K100D flash cap 8-bit voltage (0xdaf44) */
    return k10d_adc_in[ch & 15];
}

static void k10d_body_init(void)
{
    brd_init();
    k10d_af_slack = -1;
    const char *df = getenv("FRN_AF_DEFOCUS");
    if (df) k100d_af_pos = atoi(df);
    for (int i = 0; i < 16; i++) k10d_adc_in[i] = 0x300;
    k10d_adc_in[1] = 0x080;   /* the power-up check (0x000D0138) rejects a channel-1 reading above 0xF0 */
    for (const char *e = getenv("FRN_COMPANION_ADC"); e && *e; ) {
        char *x; long ch = strtol(e, &x, 0);
        if (*x != ':') break;
        long val = strtol(x + 1, &x, 0);
        if (ch >= 0 && ch < 16) {
            k10d_adc_in[ch] = val & 0x3ff;
            if (ch == 2) k100d_adc2_override = true;
        }
        e = (*x == ',') ? x + 1 : x;
    }
}

/* a byte is about to be written to on-chip I/O: the camera's peripheral controller link, the top-LCD chip
 * select, the shutter's drive lines */
static void k10d_io_write(uint32_t a, uint8_t v)
{
    if (a == 0xd1 || a == 0xc1) sub_periph_link(a, v);
    if (a == 9) lcd_select(v);   /* UART0 Top-LCD/VF chip-select = Port 9 bit 5 (active-low) */
    if (a == 2 || a == 5 || a == 8) sub_shutter_sound(a, v);
}

/* a plain register byte was latched: the chips on the port pins, the lines to the main CPU */
static void k10d_io_written(uint32_t a, uint8_t v)
{
    if (a < 0x10 || (a >= 0x400 && a < 0x410)) brd_port_written(a);             /* PDR, DDR */
    if (a == 0x0A || a == 0x40A) lk_port_a_changed();
    if (((a == 0xD1 && (v & 0x01)) || (a == 0x423 && (v & 0x03) == 0)) && lk_in_txn) {
        /* the transfer is over; a busy edge it masked (the companion already has its reply) is
         * announced now, while busy is still up and the main is not requesting */
        lk_in_txn = false;
        if ((lk_out(0x0A) & 0x40) && !(lk_main_lines & 0x40)) k10d_lk_irq31 = true;
    }
}

static void k10d_uart_tx(int ch, uint8_t v)
{
    /* the link channel: the byte is in the main's receive register as the clock runs -- valid
     * before the companion drops busy (measured: the main reads it on that edge) */
    if (ch == 3) { lk_main_rx = v; lk_main_busy = false; }
}

/* one companion instruction: the switch records, the cam, the AF module's busy time */
static void k10d_body_tick(void)
{
    brd_key_tick();
    brd_cam_tick();
    if (brd_af_active()) k100d_af_motor_tick();
    if (brd_k100d_mode) {
        /* K100D flash capacitor charger: Port B bit 1 output HIGH (0xdb020) ramps ADC ch 2 toward full
         * (0xd8 > ROM default full threshold 0xcd at 0xe28c0) in ~110 ms (~900k companion ticks). */
        if ((frn_mcu_io[0x0b] & frn_mcu_io[0x40b] & 0x02) && k100d_flash_cap_q8 < 0xd800) {
            static uint8_t chg_div;
            if ((++chg_div & 63) == 0) k100d_flash_cap_q8++;
        }
    }
    if (brd_af_busy && !--brd_af_busy) brd_af_ready = true;
}

/* True iff k10d_body_tick() would be a complete no-op for the current port/motor/key/flash state. */
static bool k10d_body_tick_idle(void)
{
    if (brd_key_r != __atomic_load_n(&brd_key_w, __ATOMIC_RELAXED)) return false;
    if (brd_cam_pos != brd_cam_last) return false;
    uint8_t p5_drive = (frn_mcu_io[0x05] | ~frn_mcu_io[0x405]) & 0x18;
    if (p5_drive == 0x10 && (!brd_af_active() || (frn_mcu_io[0x0f] & frn_mcu_io[0x40f] & 0x18) == 0x08))
        return false;
    if (brd_af_active()) {
        uint8_t af_drive = ((frn_mcu_io[0x40f] & 0x18) == 0x18 && (frn_mcu_io[0x0f] & 0x18) == 0x00)
                         ? p5_drive : 0;
        if (af_drive == 0x08 || af_drive == 0x10 || k100d_af_run_pulses || k100d_af_acc)
            return false;
    }
    if (brd_k100d_mode && (frn_mcu_io[0x0b] & frn_mcu_io[0x40b] & 0x02) && k100d_flash_cap_q8 < 0xd800)
        return false;
    if (brd_af_busy) return false;
    return true;
}

static const FrnMcuBody k10d_body = {
    .init = k10d_body_init,
    .port_pins = brd_port_pins,
    .io_write = k10d_io_write,
    .io_written = k10d_io_written,
    .uart_tx = k10d_uart_tx,
    .adc_in = k10d_adc,
    .tick = k10d_body_tick,
    .tick_idle = k10d_body_tick_idle,
    .uart = {
        [0] = { .xfer = lcd_xfer },        /* the top-LCD driver + KAF lens */
        [1] = { .xfer = brd_af_xfer },     /* UART1 */
        [2] = { .xfer = k100d_af_uart_xfer }, /* SAFOX VIII UART2 (0x70) */
        [3] = { .xfer = lk_xfer },         /* the link to the main CPU */
    },
};

const FrnMcuBody *k10d_body_ops(void) { return &k10d_body; }   /* hw/frn/k100d.c starts from it */

void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len, size_t prog_offset)
{
    frn_mcu_init(cpu_type, image, image_len, prog_offset, &k10d_body);
}

int k10d_companion_enabled(void) { return frn_mcu_enabled(); }
const uint8_t *k10d_companion_flash(void) { return frn_mcu_flash(); }
int k10d_companion_flash_dirty(void) { return frn_mcu_flash_dirty(); }
