#ifndef HW_FRN_FRN_I2C_RTC_H
#define HW_FRN_FRN_I2C_RTC_H

#include "system/memory.h"

/* Map the Fujitsu FR I2C controller (16 registers at base) with a Ricoh R2025S RTC on its bus. */
void frn_i2c_rtc_init(MemoryRegion *sysmem, hwaddr base);

#endif
