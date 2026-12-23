#ifndef HW_FRN_K10D_RTC_H
#define HW_FRN_K10D_RTC_H

#include "system/memory.h"

/* Register Fujitsu FR I2C controller (0x5c005000..0x5c00500f) + Ricoh R2025S RTC. */
void k10d_rtc_init(MemoryRegion *sysmem);

#endif
