/*
 * Pentax K10D Rear LCD / OSD Timing, Display Config, and CSIO ch0 Panel SPI
 *
 * Derived directly from stock 1.31 firmware drivers:
 *  1. LCD timing output status register at 0x40040004 (16-bit BE):
 *     - lcd_timing_write_reg_04 @ 0x10446208 writes (value & 0xc000):
 *       lcd_timing_enable_output  @ 0x10445e54 writes 0x4000 (bit 14 = enable req)
 *       lcd_timing_disable_output @ 0x10445e4a writes 0x0000
 *     - lcd_timing_read_output_status @ 0x104464ba returns (_DAT_40040004 & 0xc000):
 *       osd_display_driver_enable  @ 0x1048f826 checks != 0xc000 before enabling
 *       osd_display_driver_disable @ 0x1048f8ac checks == 0xc000 before disabling
 *       Bit 15 (0x8000) is the hardware active-status flag mirroring bit 14.
 *
 *  2. Display config block at 0x40080000..0x40080007 (4 x 16-bit BE):
 *     - sram_disp_cfg_40080000 @ 0x100f0302 and init_mmio_ctrl_regs @ 0x1043957a
 *       write 0x0000, 0x0030, 0x0000, 0x0000 to +0x00..+0x06.
 *
 *  3. CSIO channel 0 at 0x5c004000..0x5c004007 + Rear TFT Panel SPI slave:
 *     - spi_bus_subsys_mgr_init_channels @ 0x10440912 binds service 0xb4 to:
 *         +0x00 (16-bit BE): ctrl_status_reg
 *           bit 8  (0x0100): start transfer (spi_start_xfer @ 0x10440570)
 *           bit 9  (0x0200): stop/idle (spi_port_driver_stop_xfer @ 0x1044058e)
 *           bit 11 (0x0800): RX/transfer complete (is_rx_ready @ 0x10440548,
 *                            cleared via & 0xf7ff in clear_rx_flag @ 0x10440536)
 *         +0x03 (8-bit): data_reg (spi_write_byte @ 0x104404f0, spi_read_byte @ 0x104404f8)
 *         +0x04 (8-bit): baud_ctrl_reg (reset_regs @ 0x1044047e writes 0x88)
 *     - SpiRegDriver (spi_reg_driver.c @ 0x10443458..0x10443ecc) selects the rear
 *       TFT panel with CS GPIO svc 0x2c (0x50000103 bit 4 = 0x10, active-low) and
 *       sends 2-byte (reg_addr, value) pairs:
 *         reg 0x11 (spi_reg_driver_write_reg_11 @ 0x1044378c):
 *           panel power/sleep; (val & 3) == 1 -> active, else off
 *           (spi_reg_driver_panel_on @ 0x104436aa / panel_off @ 0x104436a0)
 *         reg 0x8e (spi_reg_driver_write_reg_8e @ 0x104438ea):
 *           brightness offset from spi_reg_driver_set_brightness_offset @ 0x10443720
 *           in sign-magnitude form: bit 7 (0x80) = positive (+), bits 0..6 = 2 * |offset|
 *           (0x00 = 0, 0x02..0x0e = -1..-7, 0x82..0x8e = +1..+7).
 *
 * Optional diagnostic knob: FRN_LCD_LOG=1 logs timing/panel/brightness transitions.
 */

#include "qemu/osdep.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "hw/frn/frn_env.h"
#include "hw/frn/k10d_lcd.h"
#include "hw/frn/k10d_prime_irq.h"

typedef struct K10DLcdState {
    /* 0x40040004 timing output control/status */
    uint16_t timing_reg04;

    /* 0x40080000..0x40080007 display config registers */
    uint8_t disp_cfg[8];

    /* 0x5c004000..0x5c004007 CSIO channel 0 */
    uint16_t csio_ctrl;
    uint8_t  csio_data;
    uint8_t  csio_baud;

    /* Rear TFT panel SPI slave */
    uint8_t  spi_phase;      /* 0 = expecting reg_addr, 1 = expecting value */
    uint8_t  spi_addr;
    uint8_t  panel_regs[256];
    bool     panel_on;

    int      log_enabled;

    /* the panel's chip select: a GPIO byte and active-low bit mask (cs_addr 0: always selected) */
    hwaddr   cs_addr;
    uint8_t  cs_mask;
    /* the CSIO channel's interrupt line (NULL: not wired) */
    void   (*irq)(int level);
} K10DLcdState;

static K10DLcdState g_lcd;

static bool lcd_log_on(void)
{
    if (g_lcd.log_enabled < 0) {
        g_lcd.log_enabled = getenv("FRN_LCD_LOG") ? 1 : 0;
    }
    return g_lcd.log_enabled != 0;
}

static uint8_t read_gpio_byte(hwaddr addr)
{
    uint8_t b = 0;
    address_space_read(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED, &b, 1);
    return b;
}

/* ---- 0x40040004: LCD timing output enable/status ---- */

static uint64_t k10d_timing04_read(void *opaque, hwaddr off, unsigned size)
{
    uint16_t v = g_lcd.timing_reg04;
    if (size == 1) {
        return off == 0 ? (v >> 8) : (v & 0xffu);
    }
    return v;
}

static void k10d_timing04_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    uint16_t nv = g_lcd.timing_reg04;
    if (size == 1) {
        if (off == 0) {
            nv = (uint16_t)((nv & 0x00ffu) | ((val & 0xffu) << 8));
        } else {
            nv = (uint16_t)((nv & 0xff00u) | (val & 0xffu));
        }
    } else {
        nv = (uint16_t)val;
    }
    /* Bit 14 (0x4000) is enable request; bit 15 (0x8000) reflects active status. */
    uint16_t prev = g_lcd.timing_reg04;
    if (nv & 0x4000u) {
        g_lcd.timing_reg04 = 0xc000u;
    } else {
        g_lcd.timing_reg04 = 0x0000u;
    }
    if (lcd_log_on() && prev != g_lcd.timing_reg04) {
        fprintf(stderr, "[lcd] timing 0x40040004: 0x%04x -> 0x%04x\n",
                prev, g_lcd.timing_reg04);
    }
}

static const MemoryRegionOps k10d_timing04_ops = {
    .read = k10d_timing04_read,
    .write = k10d_timing04_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 2,
};

/* ---- 0x40080000..0x40080007: Display controller config block ---- */

static uint64_t k10d_dispcfg_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | g_lcd.disp_cfg[(off + i) & 7u];
    }
    return v;
}

static void k10d_dispcfg_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        g_lcd.disp_cfg[(off + size - 1 - i) & 7u] = (uint8_t)(val >> (8 * i));
    }
}

static const MemoryRegionOps k10d_dispcfg_ops = {
    .read = k10d_dispcfg_read,
    .write = k10d_dispcfg_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* ---- 0x5c004000..0x5c004007: CSIO ch0 + Rear LCD panel SPI slave ---- */

static void k10d_panel_spi_byte(uint8_t tx)
{
    /* chip select, active-low (K10D: svc 0x2c = 0x50000103 bit 4) */
    if (g_lcd.cs_addr && (read_gpio_byte(g_lcd.cs_addr) & g_lcd.cs_mask)) {
        g_lcd.spi_phase = 0;
        return;
    }

    if (g_lcd.spi_phase == 0) {
        g_lcd.spi_addr = tx;
        g_lcd.spi_phase = 1;
    } else {
        uint8_t reg = g_lcd.spi_addr;
        uint8_t prev = g_lcd.panel_regs[reg];
        g_lcd.panel_regs[reg] = tx;
        g_lcd.spi_phase = 0;

        if (reg == 0x11u) {
            bool on = (tx & 0x03u) == 0x01u;
            if (lcd_log_on() && on != g_lcd.panel_on) {
                fprintf(stderr, "[lcd] SPI reg 0x11=0x%02x -> panel %s\n",
                        tx, on ? "ON" : "OFF");
            }
            g_lcd.panel_on = on;
        } else if (reg == 0x8eu && lcd_log_on() && prev != tx) {
            fprintf(stderr, "[lcd] SPI reg 0x8e=0x%02x -> brightness offset %d\n",
                    tx, k10d_lcd_brightness_offset());
        }
    }
}

static uint64_t k10d_csio0_read(void *opaque, hwaddr off, unsigned size)
{
    if (off == 0 && size == 2) {
        return g_lcd.csio_ctrl;
    }
    if (size == 1) {
        switch (off) {
        case 0: return (g_lcd.csio_ctrl >> 8) & 0xffu;
        case 1: return g_lcd.csio_ctrl & 0xffu;
        case 3: return 0xffu; /* idle MISO (write-only TFT panel) */
        case 4: return g_lcd.csio_baud;
        default: return 0;
        }
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | k10d_csio0_read(opaque, off + i, 1);
    }
    return v;
}

static void k10d_csio0_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (off == 0 && size == 2) {
        uint16_t prev = g_lcd.csio_ctrl;
        uint16_t nv = (uint16_t)val;
        g_lcd.csio_ctrl = nv;

        /* spi_port_driver_reset_regs @ 0x1044047e writes 0x0204: reset SPI framing */
        if (nv == 0x0204u) {
            g_lcd.spi_phase = 0;
            if (g_lcd.irq) g_lcd.irq(0);
            return;
        }
        /* spi_start_xfer @ 0x10440570 clears bit 9 (0x0200) and sets bit 8 (0x0100) */
        if ((nv & 0x0100u) && !(prev & 0x0100u)) {
            k10d_panel_spi_byte(g_lcd.csio_data);
            /* Transfer completes: set RX/xfer-done bit 11 (0x0800), clear start bit 8 */
            g_lcd.csio_ctrl = (uint16_t)((g_lcd.csio_ctrl & ~0x0100u) | 0x0800u);
        }
        if (g_lcd.irq) g_lcd.irq((g_lcd.csio_ctrl & 0x1800u) == 0x1800u);
        return;
    }
    if (size == 1) {
        switch (off) {
        case 0:
            k10d_csio0_write(opaque, 0,
                             ((val & 0xffu) << 8) | (g_lcd.csio_ctrl & 0xffu), 2);
            break;
        case 1:
            k10d_csio0_write(opaque, 0,
                             (g_lcd.csio_ctrl & 0xff00u) | (val & 0xffu), 2);
            break;
        case 3:
            g_lcd.csio_data = (uint8_t)val;
            break;
        case 4:
            g_lcd.csio_baud = (uint8_t)val;
            break;
        default:
            break;
        }
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        uint8_t b = (uint8_t)(val >> (8 * (size - 1 - i)));
        k10d_csio0_write(opaque, off + i, b, 1);
    }
}

static const MemoryRegionOps k10d_csio0_ops = {
    .read = k10d_csio0_read,
    .write = k10d_csio0_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* ---- Public queries for k10d_display.c ---- */

bool k10d_lcd_panel_is_on(void)
{
    return g_lcd.panel_on;
}

int k10d_lcd_brightness_offset(void)
{
    uint8_t raw = g_lcd.panel_regs[0x8eu];
    int mag = (int)(raw & 0x7fu) / 2;
    if (mag > 7) {
        mag = 7;
    }
    if (mag == 0) {
        return 0;
    }
    return (raw & 0x80u) ? mag : -mag;
}

uint8_t k10d_lcd_panel_reg(uint8_t reg)
{
    return g_lcd.panel_regs[reg];
}

bool k10d_lcd_csio0_irq(void)
{
    return (g_lcd.csio_ctrl & 0x1800u) == 0x1800u;
}

static void lcd_state_init(void)
{
    memset(&g_lcd, 0, sizeof(g_lcd));
    g_lcd.log_enabled = -1;
    g_lcd.csio_ctrl = 0x0204u;
    g_lcd.csio_baud = 0x88u;
}

static void lcd_panel_map(MemoryRegion *sysmem, hwaddr base, hwaddr cs_addr, uint8_t cs_mask, void (*irq)(int))
{
    g_lcd.cs_addr = cs_addr;
    g_lcd.cs_mask = cs_mask;
    g_lcd.irq = irq;
    MemoryRegion *csio0 = g_new(MemoryRegion, 1);
    memory_region_init_io(csio0, NULL, &k10d_csio0_ops, &g_lcd, "frn.csio0-lcd", 8);
    memory_region_add_subregion_overlap(sysmem, base, csio0, 1);
}

void frn_lcd_panel_init(MemoryRegion *sysmem, hwaddr base, hwaddr cs_addr, uint8_t cs_mask, void (*irq)(int))
{
    lcd_state_init();
    lcd_panel_map(sysmem, base, cs_addr, cs_mask, irq);
}

static void k10d_csio0_irq_line(int level) { k10d_dev_irq_set(K10D_DEV_IRQ_CSIO0, level); }

void k10d_lcd_init(MemoryRegion *sysmem)
{
    lcd_state_init();

    MemoryRegion *t04 = g_new(MemoryRegion, 1);
    memory_region_init_io(t04, NULL, &k10d_timing04_ops, &g_lcd, "frn.lcd-timing04", 2);
    memory_region_add_subregion_overlap(sysmem, 0x40040004, t04, 1);

    MemoryRegion *cfg = g_new(MemoryRegion, 1);
    memory_region_init_io(cfg, NULL, &k10d_dispcfg_ops, &g_lcd, "frn.disp-cfg", 8);
    memory_region_add_subregion_overlap(sysmem, 0x40080000, cfg, 1);

    lcd_panel_map(sysmem, 0x5c004000, 0x50000103u, 0x10u, k10d_csio0_irq_line);
}
