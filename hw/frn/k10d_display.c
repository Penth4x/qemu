#include <stdlib.h>
/*
 * K10D rear display + rear buttons for interactive use.
 *
 * Display: the display controller at 0x40040000 scans out two 640x480 layers, each a
 * planar YCbCr 4:2:0 frame (Y at base, Cb at base + 0x4b000, Cr at base + 0x5dc00).
 * Layer A (background) base register +0x308, layer B (text overlay) +0x328; registers
 * hold address & 0x3ffffff0 and the frames live in SDRAM at 0x80000000 | base. The
 * firmware double-buffers by rewriting these registers, so they are read every refresh.
 * Layer A is opaque; layer B carries a 4-bit alpha plane (two pixels per byte, high nibble
 * first) at the address in +0x334 (base + 0x70800), and is blended over A (see k10d-re
 * harness2/render_layers.py, which this mirrors). Before each redraw the firmware clears the
 * back buffer with image-processor fills (k10d_imgproc.c engine A, mode 0x700).
 *
 * Buttons: the companion CPU reports them in its 'A' status record, active-low; byte 3
 * (0x01 right, 0x02 left, 0x04 down, 0x08 up, 0x10 OK, 0x80 MENU; up/left confirmed by
 * Andrew on the live window). Keys: arrows, Enter = OK,
 * M / Esc = MENU, I = INFO (byte 2 0x10), F = Fn (byte 5 0x08), V / D = DISP (byte 2 0x20);
 * S = shutter half-press, A = AF, E = AEL, G = GREEN, W = PRV, Z = XV/AVSET, R = RAW,
 * X = SR, Backspace/Delete = ERASE, U = flash pop-up, C = card door (bits listed below).
 * The shutter full press (SWR, byte 0 0x02, Space) is only bound with the companion
 * CPU modelled (k10d_companion_enabled()): the capture path needs the control CPU and
 * wedges the firmware without it.
 * P = power off (an all-zero 'A' record, which drives the firmware into its
 * power-off path, where it saves settings to flash; see the flash chip in k10d.c / FRN_FLASH_SAVE).
 * Each change of button state is handed to the companion-CPU model, which queues the
 * message and raises the request interrupt on the CPU thread.
 */
#include "qemu/osdep.h"
#include "ui/console.h"
#include "ui/input.h"
#include "qapi/util.h"
#include "qapi/qapi-types-ui.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "k10d_display.h"
#include "k10d_lcd.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

void k10d_cpucom_post_key_record(const uint8_t *payload9);   /* target/frn/k10d_cpucom.c */
int  k10d_companion_enabled(void);                           /* hw/frn/k10d_companion.c */
void k10d_companion_dial(int dial, int detents);              /* hw/frn/k10d_companion.c */

#define W 640
#define H 480
#define CB_OFF 0x4b000
#define CR_OFF 0x5dc00
#define FRAME  0x70800

static QemuConsole *con;
static uint8_t frame_a[FRAME], frame_b[FRAME], alpha_b[(W / 2) * H];

static uint8_t rd8(hwaddr a)
{
    uint8_t b = 0;
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, &b, 1);
    return b;
}

static uint16_t rd16(hwaddr a)
{
    uint8_t b[2] = { 0, 0 };
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, 2);
    return ((uint16_t)b[0] << 8) | b[1];
}

static uint32_t rd32(hwaddr a)
{
    uint8_t b[4];
    address_space_read(&address_space_memory, a, MEMTXATTRS_UNSPECIFIED, b, 4);
    return ((uint32_t)b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3];
}

static inline uint32_t yuv2rgb(int y, int u, int v)
{
    u -= 128; v -= 128;
    int r = y + (1402 * v) / 1000, g = y - (344 * u + 714 * v) / 1000, b = y + (1772 * u) / 1000;
    r = r < 0 ? 0 : r > 255 ? 255 : r;
    g = g < 0 ? 0 : g > 255 ? 255 : g;
    b = b < 0 ? 0 : b > 255 ? 255 : b;
    return (r << 16) | (g << 8) | b;
}

static void k10d_blank(uint8_t *dst, int stride)
{
    for (int y = 0; y < H; y++) {
        memset(dst + (size_t)y * stride, 0, W * 4);
    }
}

/* [STRICT OSD-BLINK] Milbeaut M-4 Layer B 4-bit alpha nibble is NOT a plain 0..15 opacity: bits[3:1]
 * are a 3-bit opacity (0..7) and BIT 0 is a HARDWARE BLINK attribute (period 0x4004033A fields; stock
 * osd_blitter emits even nibbles 0xE/0xC/0x6/0x0 for solid, odd 0xF/0xD/0x7 to blink). qemu-frn used the
 * full nibble as a 0..15 blend and IGNORED bit0, so an odd-alpha layer rendered steady while real silicon
 * blinks at ~1Hz (the d361 green/blue "static"). Under FRN_STRICT_SILICON we honour the real format:
 * opacity = nib>>1, and bit0 blanks Layer B on alternating compose phases (reproduces the blink RED) +
 * logs [STRICT OSD-BLINK] when more than a quarter of the screen blinks (stock blinks small icons). Default
 * (non-strict) keeps the legacy 4-bit blend unchanged. */
static int osd_strict(void)   /* UNCONDITIONAL (d361): the Layer-B alpha-bit0 blink + 3-bit opacity are
                               * proven silicon behaviour; opt-out retired (no permitting non-hardware). */
{
    return 1;
}
static unsigned g_osd_compose_n;
static int g_osd_blink_logged;

/* compose the visible screen (layer A, layer B blended by its alpha plane) into rows of 0x00RRGGBB.
 * incremental (the live window only, which keeps its frame between calls): rows whose source bytes -- both layers'
 * Y and chroma and the alpha plane -- and whose global state are unchanged since the previous call keep what dst
 * already holds, so a mostly static screen costs a compare per row instead of a colour conversion per pixel. Rows
 * with blinking overlay pixels are composed every time (the blink phase alternates per call). FRN_FRAMES composes
 * in full. */
static void k10d_compose_inc(uint8_t *dst, int stride, bool incremental);
static void k10d_compose(uint8_t *dst, int stride) { k10d_compose_inc(dst, stride, false); }
static bool k10d_inc_valid;
static void k10d_compose_inc(uint8_t *dst, int stride, bool incremental)
{
    /* Respect OSDC timing generator enable (0x40040004 bit 14, lcd_timing_enable/disable_output) */
    uint16_t timing = rd16(0x40040004);
    if ((timing & 0x4000u) == 0) {
        k10d_blank(dst, stride);
        if (incremental) k10d_inc_valid = false;
        return;
    }

    /* Output mode latch (0x400403d0, osd_layer_write_output_latch @ 0x10445722):
     * 0x4000 = rear LCD only, 0x8000 = TV-out, 0xc000 = alt/dual.
     * In rear-LCD mode, require TFT panel SPI reg 0x11 active, reset pin HIGH
     * (svc 0x2a = 0x50000103 bit 2), and LCD/TV backlight mux active-low (svc 0x30 = 0x50000104 bit 0 == 0). */
    uint16_t latch = rd16(0x400403d0);
    int bright_delta = 0;
    if ((latch & 0xc000u) == 0x4000u) {
        uint8_t port3 = rd8(0x50000103);
        uint8_t port4 = rd8(0x50000104);
        if (!k10d_lcd_panel_is_on() || !(port3 & 0x04u) || (port4 & 0x01u)) {
            k10d_blank(dst, stride);
            if (incremental) k10d_inc_valid = false;
            return;
        }
        bright_delta = k10d_lcd_brightness_offset() * 6;
    }

    /* Per-layer enable bits: 0x40040300 bit 14 (Layer A), 0x40040320 bit 14 (Layer B) */
    uint32_t base_a = (rd16(0x40040300) & 0x4000u) ? (rd32(0x40040308) & 0x3ffffff0u) : 0;
    uint32_t base_b = (rd16(0x40040320) & 0x4000u) ? (rd32(0x40040328) & 0x3ffffff0u) : 0;
    { static int _d=0; if(getenv("FRN_LCD_DBG") && (_d++ & 0x3f)==0) fprintf(stderr,"[lcd] t04=%04x latch=%04x 300=%04x 320=%04x 308=%08x(base_a=%08x) 328=%08x(base_b=%08x) 334=%08x panel=%d br=%d\n",timing,latch,rd16(0x40040300),rd16(0x40040320),rd32(0x40040308),base_a,rd32(0x40040328),base_b,rd32(0x40040334),k10d_lcd_panel_is_on(),k10d_lcd_brightness_offset()); }
    if (!base_a && !base_b) {
        k10d_blank(dst, stride);
        if (incremental) k10d_inc_valid = false;
        return;
    }
    if (base_a) address_space_read(&address_space_memory, 0x80000000u | base_a, MEMTXATTRS_UNSPECIFIED, frame_a, FRAME);
    if (base_b) address_space_read(&address_space_memory, 0x80000000u | base_b, MEMTXATTRS_UNSPECIFIED, frame_b, FRAME);
    uint32_t base_al = rd32(0x40040334) & 0x3ffffff0;
    if (base_b && base_al)
        address_space_read(&address_space_memory, 0x80000000u | base_al, MEMTXATTRS_UNSPECIFIED, alpha_b, sizeof alpha_b);
    else memset(alpha_b, base_b ? 0xff : 0, sizeof alpha_b);
    g_osd_compose_n++;   /* per-frame phase for the [STRICT OSD-BLINK] alpha-bit0 blink model */
    int blink_px = 0;    /* Layer B pixels with the blink bit set this frame */
    static uint8_t prev_a[FRAME], prev_b[FRAME], prev_al[(W / 2) * H], row_blinks[H];
    static uint32_t prev_key[7];
    uint32_t key[7] = { timing, latch, (uint32_t)bright_delta, base_a, base_b, base_al, (uint32_t)osd_strict() };
    bool full = !incremental || !k10d_inc_valid || memcmp(key, prev_key, sizeof key);
    for (int y = 0; y < H; y++) {
        uint32_t *row = (uint32_t *)(dst + y * stride);
        if (!full && !row_blinks[y]) {
            int cy = (y / 2) * (W / 2);
            if (!memcmp(frame_a + y * W, prev_a + y * W, W) && !memcmp(frame_b + y * W, prev_b + y * W, W) &&
                !memcmp(frame_a + CB_OFF + cy, prev_a + CB_OFF + cy, W / 2) &&
                !memcmp(frame_a + CR_OFF + cy, prev_a + CR_OFF + cy, W / 2) &&
                !memcmp(frame_b + CB_OFF + cy, prev_b + CB_OFF + cy, W / 2) &&
                !memcmp(frame_b + CR_OFF + cy, prev_b + CR_OFF + cy, W / 2) &&
                !memcmp(alpha_b + y * (W / 2), prev_al + y * (W / 2), W / 2))
                continue;
        }
        int blink_before = blink_px;
        for (int x = 0; x < W; x++) {
            int c = (y / 2) * (W / 2) + x / 2;
            uint32_t pa = base_a ? yuv2rgb(frame_a[y * W + x], frame_a[CB_OFF + c], frame_a[CR_OFF + c]) : 0;
            uint8_t ab = alpha_b[y * (W / 2) + x / 2];
            int anib = (x & 1) ? (ab & 0x0f) : (ab >> 4);         /* 4-bit alpha, two pixels per byte */
            int num = anib, den = 15;                             /* legacy 4-bit opacity (non-strict) */
            if (osd_strict()) {
                num = anib >> 1; den = 7;                         /* bits[3:1] = real 3-bit opacity */
                if ((anib & 1) && base_al) {                      /* bit0 = hardware blink attribute (real alpha plane only) */
                    blink_px++;
                    if (g_osd_compose_n & 1) num = 0;             /* blank Layer B on alternating phases */
                }
            }
            uint32_t px = pa;
            if (base_b && num) {
                uint32_t pb = yuv2rgb(frame_b[y * W + x], frame_b[CB_OFF + c], frame_b[CR_OFF + c]);
                px = 0;
                for (int sh = 0; sh < 24; sh += 8) {
                    int ca = (pa >> sh) & 0xff, cbv = (pb >> sh) & 0xff;
                    px |= (uint32_t)((ca * (den - num) + cbv * num) / den) << sh;
                }
            }
            if (bright_delta != 0) {
                int r = (int)((px >> 16) & 0xff) + bright_delta;
                int g = (int)((px >> 8) & 0xff) + bright_delta;
                int b = (int)(px & 0xff) + bright_delta;
                r = r < 0 ? 0 : r > 255 ? 255 : r;
                g = g < 0 ? 0 : g > 255 ? 255 : g;
                b = b < 0 ? 0 : b > 255 ? 255 : b;
                px = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
            }
            row[x] = px;
        }
        row_blinks[y] = blink_px != blink_before;
    }
    if (incremental) {
        memcpy(prev_a, frame_a, FRAME); memcpy(prev_b, frame_b, FRAME); memcpy(prev_al, alpha_b, sizeof prev_al);
        memcpy(prev_key, key, sizeof key); k10d_inc_valid = true;
    }
    /* Stock blinks small warning icons on purpose (battery / card / AF, odd nibble 0xF; Keel d362), so a
     * single blinking pixel is normal. The d361 bug set the whole Layer B to blink; report only when
     * more than a quarter of the screen blinks. */
    if (osd_strict() && blink_px > (W * H) / 4 && !g_osd_blink_logged++)
        fprintf(stderr, "[STRICT OSD-BLINK] %d of %d Layer B pixels (%d%%) have the alpha blink bit (bit0) set: "
                "the overlay blinks at ~1Hz on silicon; stock only blinks small icons\n",
                blink_px, W * H, 100 * blink_px / (W * H));
}

/* Status panel under the rear screen: the camera's TOP LCD (K10D manual p.28), drawn from the segment driver's 16
 * bytes of display memory (k10d_companion.c, serial channel 0). RAW appears only on the top LCD, so these 16 bytes
 * are it; the viewfinder strip is a second driver, not modelled yet. Mapped from the companion program's own glyph
 * tables, each bit identified by the set of digits that light it (a..g):
 *   item 1, shutter speed: 3 digits (select_and_apply_nibble_pattern; tables 0xFA9E2.. -> bytes 3/7/11/15 bits 6-7,
 *     0xFA9A6.. and 0xFA96A.. -> bytes 2/6/10/14 bits 0-1 and 2-3); the leading digit of 1000-4000 is not mapped
 *   item 2, aperture: F + 2 digits (tables 0xFAA1A..0xFAA75 -> bytes 2/6/10/14 bits 4-7; index 12 = a dash)
 *   item 13, recordable images / EV comp / ISO: 4 digits (tables 0xFAA82..0xFAB63 -> bytes 0/4/8/12)
 *   item 12, RAW / RAW+: byte 8 bits 4/7
 * The F icon (byte 6 bit 4) is inferred (meter-timed with the aperture dashes), not table-derived. Item 13 shows
 * "----" while the main CPU has not flagged the count as valid (status payload byte 3 bit 5) -- as the camera does
 * with no card. Unmapped bits are in the raw grid on the right (one column per byte 0x70..0x7F, bit 7 at the top).
 * Drawn only on the live console -- captured frames (FRN_FRAMES, the scenario hashes) stay 640x480. */
#define PANEL_H 72
uint8_t k10d_lcd_ram(int i);
uint8_t k10d_af_leds(void);
#define SEG(b, bit) ((b) << 3 | (bit))
/* segments a b c d e f g as byte<<3|bit, digits left to right */
static const uint8_t k10d_shutter_segs[3][7] = {
    { SEG(11,6), SEG(11,7), SEG(3,7),  SEG(7,7),  SEG(3,6),  SEG(15,6), SEG(15,7) },
    { SEG(10,0), SEG(10,1), SEG(2,1),  SEG(6,0),  SEG(2,0),  SEG(14,0), SEG(14,1) },
    { SEG(10,3), SEG(14,3), SEG(2,3),  SEG(6,2),  SEG(2,2),  SEG(10,2), SEG(14,2) },
};
static const uint8_t k10d_aperture_segs[2][7] = {
    { SEG(6,6),  SEG(6,7),  SEG(14,7), SEG(10,7), SEG(14,6), SEG(2,6),  SEG(2,7) },
    { SEG(6,5),  SEG(2,5),  SEG(10,5), SEG(10,4), SEG(14,4), SEG(2,4),  SEG(14,5) },
};
static const uint8_t k10d_counter_segs[4][7] = {
    { SEG(8,0),  SEG(12,1), SEG(0,1),  SEG(4,1),  SEG(4,0),  SEG(12,0), SEG(0,0) },
    { SEG(8,3),  SEG(12,3), SEG(0,3),  SEG(4,2),  SEG(0,2),  SEG(8,2),  SEG(12,2) },
    { SEG(8,5),  SEG(12,5), SEG(0,5),  SEG(4,5),  SEG(4,4),  SEG(12,4), SEG(0,4) },
    { SEG(8,6),  SEG(12,7), SEG(0,7),  SEG(4,7),  SEG(4,6),  SEG(12,6), SEG(0,6) },
};
#define K10D_F_ICON SEG(6, 4)
static inline int k10d_lcd_bit(int s) { return (k10d_lcd_ram(s >> 3) >> (s & 7)) & 1; }
static void k10d_fill(uint8_t *dst, int stride, int x0, int y0, int w, int h, uint32_t c)
{
    for (int y = 0; y < h; y++) {
        uint32_t *row = (uint32_t *)(dst + (size_t)(H + y0 + y) * stride);
        for (int x = 0; x < w; x++) row[x0 + x] = c;
    }
}
#define LCD_ON  0x1a1a1a      /* a lit LCD segment: dark on the light glass */
#define LCD_OFF 0xb6bea8      /* the unlit glass shows faintly */
#define LCD_BG  0xc4ccb4
static void k10d_draw_digit(uint8_t *dst, int stride, int x, int y, int w, int h, int t, const uint8_t *segs)
{
    const int r[7][4] = {                      /* a b c d e f g: x, y, w, h */
        { t, 0, w - 2 * t, t }, { w - t, t, t, h / 2 - t }, { w - t, h / 2 + 1, t, h / 2 - t - 1 },
        { t, h - t, w - 2 * t, t }, { 0, h / 2 + 1, t, h / 2 - t - 1 }, { 0, t, t, h / 2 - t },
        { t, h / 2 - 1, w - 2 * t, t },
    };
    for (int s = 0; s < 7; s++)
        k10d_fill(dst, stride, x + r[s][0], y + r[s][1], r[s][2], r[s][3],
                  segs && k10d_lcd_bit(segs[s]) ? LCD_ON : LCD_OFF);
}
/* 3x5 letters for the indicator labels */
static void k10d_draw_text(uint8_t *dst, int stride, int x, int y, const char *s, uint32_t c)
{
    static const char *const font[] = { "R", "111101110101101", "A", "010101111101101", "W", "101101101111101",
                                         "F", "111100110100100" };
    for (; *s; s++, x += 8)
        for (int g = 0; g < 8; g += 2)
            if (font[g][0] == *s)
                for (int i = 0; i < 15; i++)
                    if (font[g + 1][i] == '1') k10d_fill(dst, stride, x + (i % 3) * 2, y + (i / 3) * 2, 2, 2, c);
}
static void k10d_draw_panel(uint8_t *dst, int stride)
{
    k10d_fill(dst, stride, 0, 0, W, PANEL_H, 0x101010);
    k10d_fill(dst, stride, 8, 4, 300, 64, LCD_BG);                       /* the top LCD glass */
    /* Shutter speed: 3 digits, plus a dedicated trailing '0' segment (0x76.3) for 1000-4000, a decimal
     * '.' (0x76.1) and a seconds '"' (0x73.4). (Companion ROM: no leading digit -- settings_ops_3.c.) */
    for (int d = 0; d < 3; d++) k10d_draw_digit(dst, stride, 20 + d * 15, 9, 11, 22, 2, k10d_shutter_segs[d]);
    if (k10d_lcd_bit(SEG(6, 3))) k10d_fill(dst, stride, 65, 9, 9, 22, LCD_ON);        /* trailing 0 (1000-4000) */
    if (k10d_lcd_bit(SEG(6, 1))) k10d_fill(dst, stride, 62, 28, 3, 3, LCD_ON);        /* decimal point */
    if (k10d_lcd_bit(SEG(3, 4))) k10d_fill(dst, stride, 76, 9, 3, 6, LCD_ON);         /* seconds mark */
    k10d_draw_text(dst, stride, 22, 44, "F", k10d_lcd_bit(K10D_F_ICON) ? LCD_ON : LCD_OFF);
    for (int d = 0; d < 2; d++) k10d_draw_digit(dst, stride, 35 + d * 15, 38, 11, 22, 2, k10d_aperture_segs[d]);

    /* EV-compensation bar: scale ticks (bits 0-2) + bar blocks (bits 3-5) of 0x71/75/79/7D, with
     * '-' arrow (0x75.7 + 0x77.3) and '+' arrow (0x79.7 + 0x7B.3). (Companion tables 0xFAB72.) */
    static const int evb[4] = { 1, 5, 9, 13 };
    for (int g = 0; g < 4; g++) {
        uint8_t v = k10d_lcd_ram(evb[g]);
        for (int b = 0; b < 3; b++)      /* scale ticks */
            k10d_fill(dst, stride, 95 + (g * 3 + b) * 6, 56, 3, 3, (v >> b & 1) ? LCD_ON : LCD_OFF);
        for (int b = 3; b < 6; b++)      /* bar blocks */
            k10d_fill(dst, stride, 95 + (g * 3 + (b - 3)) * 6, 50, 4, 5, (v >> b & 1) ? LCD_ON : LCD_OFF);
    }
    if (k10d_lcd_bit(SEG(5, 7)) || k10d_lcd_bit(SEG(7, 3))) k10d_fill(dst, stride, 88, 52, 5, 3, LCD_ON);   /* '-' */
    if (k10d_lcd_bit(SEG(9, 7)) || k10d_lcd_bit(SEG(11, 3))) k10d_fill(dst, stride, 170, 52, 5, 3, LCD_ON); /* '+' */

    /* right: RAW/RAW+ then the 4-digit counter (shared with ISO), with the ISO label (0x7B.0) */
    k10d_draw_text(dst, stride, 200, 12, "RAW", (k10d_lcd_bit(SEG(8, 4)) || k10d_lcd_bit(SEG(8, 7))) ? LCD_ON : LCD_OFF);
    if (k10d_lcd_bit(SEG(0xb, 0))) k10d_fill(dst, stride, 185, 40, 10, 6, LCD_ON);     /* ISO label block */
    for (int d = 0; d < 4; d++) k10d_draw_digit(dst, stride, 200 + d * 24, 32, 16, 28, 3, k10d_counter_segs[d]);

    /* Status / Top-LCD / Viewfinder icon row (Companion ROM byte->segment map, settings_ops_3/4/5.c).
     * Each entry: {byte, bit, label-char} drawn as a lit/unlit labelled block. */
    static const uint8_t icons[] = {
        SEG(0xd, 7),   /* AE-Lock '*'            */
        SEG(3, 1),     /* Top flash ready        */
        SEG(15, 2),    /* VF flash ready         */
        SEG(15, 3),    /* VF AF-confirm hexagon  */
        SEG(0xb, 2),   /* VF Shake Reduction     */
        SEG(0xb, 5),   /* drive: Continuous      */
        SEG(15, 5),    /* drive: Self-Timer      */
        SEG(0xb, 1),   /* flash bolt             */
        SEG(3, 3),     /* MF/AF/card warning     */
    };
    for (unsigned i = 0; i < sizeof(icons) / sizeof(icons[0]); i++)
        k10d_fill(dst, stride, 100 + (int)i * 20, 62, 16, 8, k10d_lcd_bit(icons[i]) ? LCD_ON : LCD_OFF);
    /* Battery (0x3c003.b4): outline 0x7F.0, bars 0x77.2 / 0x77.0 / 0x73.0 (3 = full). */
    k10d_fill(dst, stride, 280, 8, 24, 12, k10d_lcd_bit(SEG(15, 0)) ? LCD_ON : LCD_OFF);
    for (int b = 0; b < 3; b++) {
        static const uint8_t bar[3] = { SEG(7, 2), SEG(7, 0), SEG(3, 0) };
        k10d_fill(dst, stride, 282 + b * 7, 10, 5, 8, k10d_lcd_bit(bar[b]) ? LCD_ON : LCD_BG);
    }

    /* 11-point SAFOX VIII AF-point red LEDs (companion ASIC reg 9 / 0x3c00a, pulsed on AF lock):
     * the classic Pentax diamond -- 3 top, 5 middle, 3 bottom. brd_asic[9] & 0xFD selects the active
     * point against the 0xFC5E0 matrix. ROM-proven 3/5/3 wiring (D-pad nav tables 0xFA138/164/190/1BC):
     * row nibble 0x10=top, 0x20=mid-inner, 0x80=mid-wings, 0x40=bottom; col 0x04=L, 0x08=center, 0x01=R.
     * 0xFD = All/Auto (all points lit). */
    {
        uint8_t af = k10d_af_leds() & 0xfdu;
        static const uint8_t afv[11] = { 0x14, 0x18, 0x11,   0x84, 0x24, 0x28, 0x21, 0x81,   0x44, 0x48, 0x41 };
        static const int8_t  afx[11] = {    1,    2,    3,      0,    1,    2,    3,    4,       1,    2,    3 };
        static const int8_t  afy[11] = {    0,    0,    0,      1,    1,    1,    1,    1,       2,    2,    2 };
        for (int i = 0; i < 11; i++)
            k10d_fill(dst, stride, 322 + afx[i] * 13, 10 + afy[i] * 16, 8, 8,
                      (af == 0xfdu || af == (afv[i] & 0xfdu)) ? 0xff2020 : 0x3a1010);
    }

    /* the raw display memory, for any bits still unmapped */
    for (int r = 0; r < 16; r++) {
        uint8_t v = k10d_lcd_ram(r);
        for (int b = 0; b < 8; b++)
            k10d_fill(dst, stride, 440 + r * 12, 6 + (7 - b) * 8, 9, 6, (v >> b & 1) ? 0x30e030 : 0x303030);
    }
}

static void k10d_key_apply(int q, bool down);

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
/* Browser build: the page calls k10d_web_key() from the browser main thread (keyboard and on-screen
 * buttons). It only pushes into this ring; the display refresh, which runs in QEMU's main loop under the
 * BQL, applies the presses through k10d_key_apply like the live window and FRN_INPUT do. Button ids are
 * indexes into k10d_web_keys; the page (k10d-web/index.html) uses the same order. */
static const char *const k10d_web_keys[] = {
    "up", "down", "left", "right", "ret",      /* 0-4: 4-way pad, OK */
    "comma", "dot",                             /* 5-6: front e-dial -/+ */
    "bracket_left", "bracket_right",            /* 7-8: rear e-dial -/+ */
    "pgup", "pgdn",                             /* 9-10: mode dial */
    "m", "s", "a", "e", "g", "w", "c", "d", "z", "u", "r", "x", "i", "v", "f", "delete",
    "spc",                                      /* 27: shutter full press (needs the companion modelled) */
    "f5", "f6",                                 /* 28-29: metering lever, AF-point lever (each press = next position) */
};
static uint16_t web_key_ring[64];
static unsigned web_key_w, web_key_r;

EMSCRIPTEN_KEEPALIVE int k10d_web_key(int id, int down)
{
    if (id < 0 || id >= (int)ARRAY_SIZE(k10d_web_keys)) return 0;
    unsigned w = __atomic_load_n(&web_key_w, __ATOMIC_RELAXED);
    if (w - __atomic_load_n(&web_key_r, __ATOMIC_ACQUIRE) >= ARRAY_SIZE(web_key_ring)) return 0;
    web_key_ring[w % ARRAY_SIZE(web_key_ring)] = (uint16_t)(id << 1 | !!down);
    __atomic_store_n(&web_key_w, w + 1, __ATOMIC_RELEASE);
    return 1;
}

static void k10d_web_key_drain(void)
{
    unsigned r = web_key_r;
    while (r != __atomic_load_n(&web_key_w, __ATOMIC_ACQUIRE)) {
        uint16_t e = web_key_ring[r % ARRAY_SIZE(web_key_ring)];
        int q = qapi_enum_parse(&QKeyCode_lookup, k10d_web_keys[e >> 1], -1, NULL);
        if (q >= 0) k10d_key_apply(q, e & 1);
        __atomic_store_n(&web_key_r, ++r, __ATOMIC_RELEASE);
    }
}
#endif

static bool k10d_display_update(void *opaque)
{
#ifdef __EMSCRIPTEN__
    k10d_web_key_drain();
#endif
    /* Compose into a private frame and hand the window only the rows that changed: most refreshes change nothing,
     * and then the display front end (SDL) neither copies nor redraws, so the refresh holds the main lock briefly. */
    static uint32_t frame[W * (H + PANEL_H)];
    k10d_compose_inc((uint8_t *)frame, W * 4, true);
    k10d_draw_panel((uint8_t *)frame, W * 4);
    DisplaySurface *s = qemu_console_surface(con);
    uint8_t *dst = surface_data(s);
    int stride = surface_stride(s), y0 = -1, y1 = -1;
    for (int y = 0; y < H + PANEL_H; y++) {
        uint32_t *row = (uint32_t *)(dst + (size_t)y * stride);
        if (memcmp(row, frame + y * W, W * 4)) {
            memcpy(row, frame + y * W, W * 4);
            if (y0 < 0) y0 = y;
            y1 = y;
        }
    }
    if (y0 >= 0) qemu_console_update(con, 0, y0, W, y1 - y0 + 1);
    return true;
}

/* FRN_FRAMES=<dir>: every screen the firmware shows, captured in GUEST time (op_helper calls this every 2^20
 * units of emulated time -- instructions, or the call clock under FRN_CLOCK=calls -- so the frames and their times are the same on every run, independent
 * of host speed and of the host display refresh). A frame is saved when the composed screen differs
 * from the last saved one AND is unchanged since the previous check -- a screen still being drawn is
 * skipped. Writes <dir>/frame_NNNN.ppm and a line "NNNN <icount> <hash> a=<layer A> b=<layer B> alpha=<B's
 * alpha plane>" (SDRAM addresses) to <dir>/frames.txt.
 * Returns the new frame's number (for the trace's FRAME record), else -1. */
static uint8_t cap_rgb[W * H * 4];
static int frames_final;   /* k10d_frames_final: save the screen as it is now, stable or not */
int k10d_frames_tick(long ic, uint64_t *hash_out)
{
    static int on = -1, n = 0;
    static char dir[512];
    static FILE *idx;
    static uint64_t prev_h, saved_h;
    if (on < 0) {
        const char *d = getenv("FRN_FRAMES");
        on = d && d[0];
        if (on) {
            snprintf(dir, sizeof dir, "%s", d);
            g_mkdir_with_parents(dir, 0755);
            char p[600]; snprintf(p, sizeof p, "%s/frames.txt", dir);
            idx = fopen(p, "w");
            if (!idx) { perror("FRN_FRAMES"); on = 0; }
        }
    }
    if (!on) return -1;
    k10d_compose(cap_rgb, W * 4);
    uint64_t h = 0xcbf29ce484222325ull;                       /* FNV-1a over the RGB bytes */
    const uint32_t *px = (const uint32_t *)cap_rgb;
    for (int i = 0; i < W * H; i++) { h ^= px[i] & 0xffffff; h *= 0x100000001b3ull; }
    int stable = h == prev_h;
    prev_h = h;
    if ((!stable && !frames_final) || (n && h == saved_h)) return -1;
    saved_h = h;
    char p[600]; snprintf(p, sizeof p, "%s/frame_%04d.ppm", dir, n);
    FILE *f = fopen(p, "wb");
    if (f) {
        fprintf(f, "P6\n%d %d\n255\n", W, H);
        static uint8_t rgb[W * 3];
        for (int y = 0; y < H; y++) {
            for (int x = 0; x < W; x++) {
                uint32_t v = px[y * W + x];
                rgb[3 * x] = v >> 16; rgb[3 * x + 1] = v >> 8; rgb[3 * x + 2] = v;
            }
            fwrite(rgb, 1, sizeof rgb, f);
        }
        fclose(f);
    }
    /* the layer registers too: a differing pixel maps to its framebuffer bytes (Y at base + y*640 + x,
     * alpha nibble at base_alpha + y*320 + x/2), whose last writer in a trace is the code that drew it */
    fprintf(idx, "%04d %ld %016" PRIx64 " a=%08x b=%08x alpha=%08x\n", n, ic, h,
            0x80000000u | (rd32(0x40040308) & 0x3ffffff0), 0x80000000u | (rd32(0x40040328) & 0x3ffffff0),
            0x80000000u | (rd32(0x40040334) & 0x3ffffff0));
    fflush(idx);
    if (hash_out) *hash_out = h;
    return n++;
}

static const GraphicHwOps k10d_display_ops = {
    .gfx_update = k10d_display_update,
};

static uint8_t rec[9] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
/* FRN_KEYREC_INIT=byte:value,... presets record bytes (experiments with the switches not bound to keys yet:
 * the mode dial, the levers); applied before the first key event and posted once at the first key */
static void k10d_keyrec_init(void)
{
    static int done;
    if (done) return;
    done = 1;
    for (const char *e = getenv("FRN_KEYREC_INIT"); e && *e; ) {
        char *x; long b = strtol(e, &x, 0);
        if (*x != ':') break;
        long v = strtol(x + 1, &x, 0);
        if (b >= 0 && b < 9) rec[b] = v;
        e = (*x == ',') ? x + 1 : x;
    }
}

/* one rear-button change (qcode, down/up) -> the companion-CPU key record. Shared by the live
 * window and the FRN_INPUT script (op_helper.c). */
static void k10d_key_apply(int q, bool down)
{
    int byte; uint8_t bit;
    k10d_keyrec_init();
    switch (q) {
    /* the mode dial: a 4-bit code in record byte 4 (switch-matrix row 1) bits 1-4 (status item 25); Page Up /
     * Page Down step the raw code (0..15) while the camera runs -- the position-to-code map is being measured */
    case Q_KEY_CODE_PGUP: case Q_KEY_CODE_PGDN:
        if (down) {
            k10d_keyrec_init();
            int code = (rec[4] >> 1) & 0x0f;
            code = (code + (q == Q_KEY_CODE_PGUP ? 1 : 15)) & 0x0f;
            rec[4] = (rec[4] & ~0x1e) | code << 1;
            fprintf(stderr, "[k10d] mode dial code %d\n", code);
            k10d_cpucom_post_key_record(rec);
        }
        return;
    /* The levers: 2-bit fields whose valid codes the program looks up in 3-entry ROM tables (0x105b5374 /
     * 0x105b5380: 0x20, 0x60, 0x40; index = position); F5/F6 step them through those three codes.
     * F5 = metering lever (byte 4 bits 5-6, status item 26): 0x20 shows the spot icon on INFO, 0x60 and 0x40
     * both show the multi/centre icon without a lens. F6 = AF-point switch (byte 3 bits 5-6, item 22): 0x60
     * shows the centre point red on INFO, 0x20 and 0x40 white. A lever change closes the INFO screen. */
    case Q_KEY_CODE_F5: case Q_KEY_CODE_F6:
        if (down) {
            static const uint8_t pos[3] = { 0x20, 0x60, 0x40 };
            int b = q == Q_KEY_CODE_F5 ? 4 : 3, i;
            k10d_keyrec_init();
            for (i = 0; i < 3 && pos[i] != (rec[b] & 0x60); i++) { }
            rec[b] = (rec[b] & ~0x60) | pos[(i + 1) % 3];
            fprintf(stderr, "[k10d] %s lever code 0x%02x\n", b == 4 ? "metering" : "AF-point", rec[b] & 0x60);
            k10d_cpucom_post_key_record(rec);
        }
        return;
    /* the e-dials (the companion's up/down counters): one detent per key press */
    case Q_KEY_CODE_COMMA:        if (down) k10d_companion_dial(0, -1); return;   /* front e-dial */
    case Q_KEY_CODE_DOT:          if (down) k10d_companion_dial(0, +1); return;
    case Q_KEY_CODE_BRACKET_LEFT: if (down) k10d_companion_dial(1, -1); return;   /* rear e-dial */
    case Q_KEY_CODE_BRACKET_RIGHT: if (down) k10d_companion_dial(1, +1); return;
    case Q_KEY_CODE_RIGHT: byte = 3; bit = 0x01; break;
    case Q_KEY_CODE_LEFT:  byte = 3; bit = 0x02; break;
    case Q_KEY_CODE_DOWN:  byte = 3; bit = 0x04; break;
    case Q_KEY_CODE_UP:    byte = 3; bit = 0x08; break;
    case Q_KEY_CODE_RET: case Q_KEY_CODE_KP_ENTER: byte = 3; bit = 0x10; break;
    case Q_KEY_CODE_M: case Q_KEY_CODE_ESC: byte = 3; bit = 0x80; break;   /* MENU / back (Esc) */
    /* Found with the firmware's own SWITCH TEST screen (debug menu, MODSET.TXT [OPEN_DEBUG_MENU]) by
     * clearing each record bit in turn and reading which label lit up. Active-low like the rest. */
    case Q_KEY_CODE_S:     byte = 0; bit = 0x01; break;   /* SWS: shutter half-press */
    case Q_KEY_CODE_SPC:
        if (!k10d_companion_enabled()) return;
        byte = 0; bit = 0x02; break;   /* SWR: shutter full-press (companion CPU only) */
    case Q_KEY_CODE_A:     byte = 0; bit = 0x08; break;   /* AFSTART (AF button) */
    case Q_KEY_CODE_E:     byte = 2; bit = 0x01; break;   /* AEL */
    case Q_KEY_CODE_G:     byte = 2; bit = 0x02; break;   /* GREEN */
    case Q_KEY_CODE_W:     byte = 2; bit = 0x04; break;   /* PRV (preview) */
    case Q_KEY_CODE_C:     byte = 2; bit = 0x08; break;   /* DOOR: card door */
    case Q_KEY_CODE_D:     byte = 2; bit = 0x20; break;   /* DISP (same bit as V) */
    case Q_KEY_CODE_Z:     byte = 2; bit = 0x80; break;   /* XV or AVSET: both labels light for this bit */
    case Q_KEY_CODE_U:     byte = 4; bit = 0x01; break;   /* FLPOP: flash pop-up */
    case Q_KEY_CODE_R:     byte = 5; bit = 0x01; break;   /* RAW */
    case Q_KEY_CODE_X:     byte = 5; bit = 0x04; break;   /* SR (shake reduction) */
    case Q_KEY_CODE_BACKSPACE: case Q_KEY_CODE_DELETE:
                           byte = 5; bit = 0x40; break;   /* ERASE */
    case Q_KEY_CODE_I:     byte = 2; bit = 0x10; break;   /* INFO (opens the shooting-info screen from idle) */
    case Q_KEY_CODE_V:     byte = 2; bit = 0x20; break;   /* playback (SWITCH TEST labels the bit DISP) */
    case Q_KEY_CODE_F:     byte = 5; bit = 0x08; break;   /* Fn (opens the Fn menu from idle) */
    case Q_KEY_CODE_P:
        if (down) {
            static const uint8_t off[9] = { 0 };
            fprintf(stderr, "[k10d] power off\n");
            k10d_cpucom_post_key_record(off);
        }
        return;
    default: return;
    }
    uint8_t nb = down ? (rec[byte] & ~bit) : (rec[byte] | bit);
    if (nb == rec[byte]) return;                  /* key repeat */
    rec[byte] = nb;
    k10d_cpucom_post_key_record(rec);
}

static void k10d_key_event(DeviceState *dev, QemuConsole *src, QemuInputEvent *evt)
{
    k10d_key_apply(qemu_input_linux_to_qcode(evt->key.key), evt->key.down);
}

/* FRN_INPUT: press (down) or release a key by its QEMU qcode name ("down", "ret", "m", ...).
 * Returns false for an unknown name. */
bool k10d_key_inject(const char *name, bool down)
{
    /* rec<byte>_<mask>_<value> (hex): set a switch-record field directly (levers, dials, any bit) -- applied on
     * the down event, e.g. key=rec4_60_20 sets byte 4 bits 5-6 to 0x20 */
    unsigned b, m, v;
    if (sscanf(name, "rec%u_%x_%x", &b, &m, &v) == 3 && b < 9) {
        if (down) {
            k10d_keyrec_init();
            rec[b] = (rec[b] & ~m) | (v & m);
            fprintf(stderr, "[k10d] record byte %u = 0x%02x\n", b, rec[b]);
            k10d_cpucom_post_key_record(rec);
        }
        return true;
    }
    int q = qapi_enum_parse(&QKeyCode_lookup, name, -1, NULL);
    if (q < 0) return false;
    k10d_key_apply(q, down);
    return true;
}

static const QemuInputHandler k10d_key_handler = {
    .name = "K10D rear buttons",
    .mask = INPUT_EVENT_MASK_KEY,
    .event = k10d_key_event,
};

void k10d_display_init(void)
{
    con = qemu_graphic_console_create(NULL, 0, &k10d_display_ops, NULL);
    qemu_console_resize(con, W, H + PANEL_H);
    QemuInputHandlerState *hs = qemu_input_handler_register(NULL, &k10d_key_handler);
    qemu_input_handler_activate(hs);
}

/* The run is ending (FRN_INPUT exit): record the screen showing now if it differs from the last saved one,
 * even if it has not been stable for a full sample -- a scenario that exits right after its final screen
 * appears (user_update: COMPLETE, then the done-blink) would otherwise lose it. */
int k10d_frames_final(long ic, uint64_t *hash_out)
{
    frames_final = 1;
    int n = k10d_frames_tick(ic, hash_out);
    frames_final = 0;
    return n;
}
