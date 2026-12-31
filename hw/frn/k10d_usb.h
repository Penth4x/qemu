#ifndef HW_FRN_K10D_USB_H
#define HW_FRN_K10D_USB_H

#include "system/memory.h"

/*
 * Opt-in Fujitsu MB86S02 USB 2.0 HDC peripheral model at 0x68000000.
 * Active ONLY when FRN_USB_SOCK=<unix_socket_path> is set in the environment.
 * When unset, returns 0, k10d_usb_active stays 0, and 0x68000000 remains plain
 * RAM (zero impact on OG gates).
 *
 * Interrupt line: FR30 Vector 48 (ICR32 @ 0x00000460, TBR 0x10003f3c ->
 * 0x104912ce -> irq_dispatch_single(0x1d), bound by usb_hdc_mgr_init @
 * 0x104aba3e to usb_hdc_ctrl_on_irq @ 0x104ab5b2).
 */
extern int k10d_usb_active;

int k10d_usb_init(MemoryRegion *sysmem);
void k10d_usb_tick(void);
int k10d_usb_irq48(void);

/*
 * K100D compact MB86S02-family USB 2.0 HDC at 0x73000000 (FR60 Vec 19, gated by
 * 0x70000014 bit 0 active-low mask + 0x70000016 bit 0 pending; cable detect on
 * 0x7000010c bit 6 active-low), sharing the same FRN_USB_SOCK wire protocol.
 */
int k100d_usb_init(MemoryRegion *sysmem, uint8_t *sdram, uint32_t sdram_size);
void k100d_usb_tick(void);
int k100d_usb_irq(void);
int k100d_usb_connected(void);
void k100d_usb_dma_out_arm(uint32_t dst_addr);

#endif /* HW_FRN_K10D_USB_H */
