#ifndef HW_FRN_K10D_LCD_H
#define HW_FRN_K10D_LCD_H

#include "system/memory.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * Pentax K10D rear LCD / OSD timing control, display config block, and
 * CSIO channel 0 TFT panel SPI interface:
 *   - 0x40040004 (2 B): LCD timing output enable/active status
 *     (lcd_timing_write_reg_04 @ 0x10446208, lcd_timing_read_output_status @ 0x104464ba)
 *   - 0x40080000..0x40080007 (8 B): Display controller config registers
 *     (sram_disp_cfg_40080000 @ 0x100f0302, init_mmio_ctrl_regs @ 0x1043957a)
 *   - 0x5c004000..0x5c004007 (8 B): CSIO ch0 SPI port + Rear LCD panel slave
 *     (spi_bus_subsys_mgr_init_channels @ 0x10440912, spi_port_driver.c @ 0x1044047e..0x1044063e,
 *      spi_reg_driver.c @ 0x10443458..0x10443ecc)
 */
void k10d_lcd_init(MemoryRegion *sysmem);
/* The CSIO channel + rear TFT panel SPI slave alone (the K100D's at 0x6c000100): 8 registers at base, the panel's
 * active-low chip select at cs_addr & cs_mask (cs_addr 0: always selected), the channel's interrupt line (or NULL). */
void frn_lcd_panel_init(MemoryRegion *sysmem, hwaddr base, hwaddr cs_addr, uint8_t cs_mask, void (*irq)(int level));

/* Panel SPI state queried by hw/frn/k10d_display.c */
bool k10d_lcd_panel_is_on(void);
int  k10d_lcd_brightness_offset(void);  /* signed -7..+7 (0 at neutral 0x00/0x80) */
uint8_t k10d_lcd_panel_reg(uint8_t reg);

/* CSIO ch0 (0x5c004000) IRQ condition: IE bit 12 (0x1000) && RX/done bit 11 (0x0800)
 * per imaging_irq_mux50_isr @ 0x1043e8b8 (imaging_irq_mux_drivers.c:354). */
bool k10d_lcd_csio0_irq(void);

#endif /* HW_FRN_K10D_LCD_H */
