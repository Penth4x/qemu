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

#endif
