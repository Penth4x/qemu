#ifndef HW_FRN_K10D_USB_H
#define HW_FRN_K10D_USB_H

#include "system/memory.h"

/*
 * Opt-in Fujitsu MB86S02 USB 2.0 HDC peripheral model at 0x68000000.
 * Active ONLY when FRN_USB_SOCK=<unix_socket_path> is set in the environment.
 * When unset, returns 0 and 0x68000000 remains plain RAM (zero impact on OG gates).
 */
int k10d_usb_init(MemoryRegion *sysmem);

#endif /* HW_FRN_K10D_USB_H */
