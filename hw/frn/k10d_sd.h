/* K10D SD card (image-backed) behind the SDHCI host — see k10d_sd.c. */
#ifndef HW_FRN_K10D_SD_H
#define HW_FRN_K10D_SD_H
#include <stdint.h>
int k10d_sd_present(void);
int k10d_sd_write_protected(void);
int k10d_sd_command(uint16_t cmd, uint32_t arg, uint8_t *resp, uint32_t blksize);
int k10d_sd_read_ready(void);
int k10d_sd_write_ready(void);
int k10d_sd_data_read32(uint32_t *v);
int k10d_sd_data_write32(uint32_t v);

/* SDHC command/DMA ordering (see k10d_sd.c) and the host-side debug registers, used by target/frn/op_helper.c
 * and hw/frn/k10d.c */
int  k10d_sd_read_cmd_fresh(void);
void k10d_sd_clear_read_fresh(void);
int  k10d_sd_write_cmd_fresh(void);
void k10d_sd_clear_write_fresh(void);
extern uint32_t k10d_sd_dbg_regs[4];

/* SDHCI Slot 1 (0x67000000) interrupt line -> FR30 Vector 49 (ICR33 @ 0x00000461,
 * TBR 0x10003f38 -> 0x104912f6 -> irq_dispatch_single(0x1e), bound by
 * sd_card_subsys_mgr_init_drivers @ 0x1044b6d8 to sdhc_ctrl_irq_handler @ 0x1044796c). */
extern int k10d_sd_eject_active;
void k10d_sd_tick(void);
int  k10d_sd_irq49(void);

#endif
