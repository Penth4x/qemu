frn_ss = ss.source_set()
frn_ss.add(when: 'CONFIG_FRN_K10D', if_true: files('k10d.c', 'k10d_board.c', 'k10d_body.c', 'k10d_capture.c', 'k10d_cpucom.c', 'k10d_display.c', 'k10d_imgproc.c', 'prime/prime_kernels.c', 'k10d_lcd.c', 'k10d_link.c', 'k10d_sd.c', 'k10d_sddma.c', 'k10d_sound.c', 'k10d_usb.c'))

frn_ss.add(when: 'CONFIG_FRN_MCU', if_true: files('frn_mcu.c'))
frn_ss.add(when: 'CONFIG_FRN_I2C_RTC', if_true: files('frn_i2c_rtc.c'))
frn_ss.add(when: 'CONFIG_FRN_K100D', if_true: files('k100d.c'))

hw_arch += {'frn': frn_ss}
