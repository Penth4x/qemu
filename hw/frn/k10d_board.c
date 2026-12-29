/*
 * The K10D board as the FR CPU core sees it (target/frn/board.h): the per-instruction device time of the
 * K10D's models. hw/frn/k10d.c attaches it to the main CPU.
 */
#include "qemu/osdep.h"
#include "target/frn/board.h"
#include "hw/frn/k10d_board.h"
#include "hw/frn/k10d_imgproc.h"
#include "hw/frn/k10d_capture.h"
#include "hw/frn/k10d_cpucom.h"
#include "hw/frn/k10d_usb.h"
#include "hw/frn/k10d_sd.h"

/* one instruction of device time: image-processor and capture engine countdowns, the timed companion-CPU
 * messages, and the opt-in USB socket / SD card-eject polls */
static void k10d_tick(CPUFRNState *env)
{
    k10d_img_tick_fast();                             /* image-processor operation timing */
    if (k10d_cap_enabled()) {
        frn_bus_set_env(env); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
        k10d_cap_tick();
    }
    k10d_cpucom_tick();                               /* timed companion-CPU messages */
    if (unlikely(k10d_usb_active)) k10d_usb_tick();   /* opt-in MB86S02 USB socket poll */
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick(); /* opt-in SDHCI card-eject poll */
}

/* FRN_JIT: k10d_tick with the capture model's no-op ticks skipped (k10d_cap_tick_lean) */
static void k10d_tick_lean(CPUFRNState *env)
{
    k10d_img_tick_fast();
    if (k10d_cap_enabled()) {
        frn_bus_set_env(env); k10d_cap_set_mem(frn_bus_ld8, frn_bus_st8);
        k10d_cap_tick_lean();
    }
    k10d_cpucom_tick();
    if (unlikely(k10d_usb_active)) k10d_usb_tick();
    if (unlikely(k10d_sd_eject_active)) k10d_sd_tick();
}

const FrnBoard k10d_board = {
    .name = "k10d",
    .tick = k10d_tick,
    .tick_lean = k10d_tick_lean,
};
