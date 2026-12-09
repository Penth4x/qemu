/*
 * Pentax K10D companion MCU (body control) as a second QEMU FR CPU.
 *
 * The camera has a second Fujitsu FR60-family microcontroller next to the main processor. Its
 * 256 KiB program is shipped in the firmware image at offset 0x800000 (FWDC162B.BIN) and runs from
 * the MCU's internal flash at 0x000C0000. Its own reset code (0x000D55BA) sets SP = 0x0003FFFC and
 * clears 16 KiB of internal RAM from 0x0003C000, so that is its RAM.
 *
 * This CPU is an ordinary TYPE_FRN_CPU with its own address space. It is not scheduled by QEMU's
 * round-robin loop (which switches CPUs on wall-clock kicks and would make runs depend on host
 * speed): it is created powered off and the main CPU's interpreter steps it, one companion
 * instruction per four main instructions (target/frn/op_helper.c, HELPER(frn_interp)). Everything
 * stays on the instruction time base, so a run is deterministic.
 *
 * Memory map (this file):
 *   0x00000000-0x00000FFF  on-chip I/O         (placeholder device: stores, logs)
 *   0x00007000-0x00007FFF  flash control        (placeholder device: stores, logs)
 *   0x0003C000-0x0003FFFF  internal RAM, 16 KiB
 *   0x000C0000-0x000FFFFF  internal flash, 256 KiB; vector table at TBR 0x000FFC00
 *
 * Reset (MB91F610A datasheet, interrupt vector table: Reset uses offset 3FCH of the table at
 * 000FFC00H): PC = word at 0x000FFFFC, TBR = 0x000FFC00, ILM = 15, I = 0, S = 0.
 *
 * Opt-in: FRN_COMPANION=1. FRN_COMPANION_IOLOG=1 logs on-chip I/O accesses (first 400).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/qdev.h"
#include "hw/core/cpu.h"
#include "system/memory.h"
#include "cpu.h"
#include "k10d_companion.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */

#define SUB_IO_BASE     0x00000000u
#define SUB_IO_SIZE     0x00001000u
#define SUB_FLCTL_BASE  0x00007000u
#define SUB_FLCTL_SIZE  0x00001000u
#define SUB_RAM_BASE    0x0003C000u
#define SUB_RAM_SIZE    0x00004000u
#define SUB_FLASH_BASE  0x000C0000u
#define SUB_FLASH_SIZE  0x00040000u
#define SUB_TBR_RESET   0x000FFC00u
#define SUB_IMG_OFFSET  0x00800000u   /* companion program inside FWDC162B.BIN */

CPUFRNState *k10d_companion_env;

static MemoryRegion sub_root, sub_ram, sub_flash, sub_io, sub_flctl;
static uint8_t sub_io_store[SUB_IO_SIZE], sub_flctl_store[SUB_FLCTL_SIZE];

/* ---- placeholder byte-store devices (replaced by the real peripherals) ---- */

static int sub_iolog_left(void)
{
    static int left = -1;
    if (left < 0) left = getenv("FRN_COMPANION_IOLOG") ? 400 : 0;
    return left > 0 ? left-- : 0;
}

static uint64_t sub_store_read(uint8_t *store, const char *name, hwaddr base, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) v = (v << 8) | store[off + i];
    if (sub_iolog_left())
        fprintf(stderr, "[companion] rd %s 0x%05x sz%u = 0x%0*llx pc 0x%05x\n", name,
                (unsigned)(base + off), size, size * 2, (unsigned long long)v,
                k10d_companion_env ? k10d_companion_env->pc : 0);
    return v;
}

static void sub_store_write(uint8_t *store, const char *name, hwaddr base, hwaddr off, uint64_t v,
                            unsigned size)
{
    for (unsigned i = 0; i < size; i++) store[off + i] = v >> (8 * (size - 1 - i));
    if (sub_iolog_left())
        fprintf(stderr, "[companion] wr %s 0x%05x sz%u = 0x%0*llx pc 0x%05x\n", name,
                (unsigned)(base + off), size, size * 2, (unsigned long long)v,
                k10d_companion_env ? k10d_companion_env->pc : 0);
}

static uint64_t sub_io_read(void *o, hwaddr off, unsigned size)
{ return sub_store_read(sub_io_store, "io", SUB_IO_BASE, off, size); }
static void sub_io_write(void *o, hwaddr off, uint64_t v, unsigned size)
{ sub_store_write(sub_io_store, "io", SUB_IO_BASE, off, v, size); }
static uint64_t sub_flctl_read(void *o, hwaddr off, unsigned size)
{ return sub_store_read(sub_flctl_store, "flctl", SUB_FLCTL_BASE, off, size); }
static void sub_flctl_write(void *o, hwaddr off, uint64_t v, unsigned size)
{ sub_store_write(sub_flctl_store, "flctl", SUB_FLCTL_BASE, off, v, size); }

static const MemoryRegionOps sub_io_ops = {
    .read = sub_io_read, .write = sub_io_write, .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};
static const MemoryRegionOps sub_flctl_ops = {
    .read = sub_flctl_read, .write = sub_flctl_write, .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1, .valid.max_access_size = 4,
};

/* ---- creation ---- */

int k10d_companion_enabled(void)
{
    static int on = -1;
    if (on < 0) on = getenv("FRN_COMPANION") && getenv("FRN_COMPANION")[0] != '0';
    return on;
}

void k10d_companion_init(const char *cpu_type, const uint8_t *image, size_t image_len)
{
    if (!k10d_companion_enabled()) return;
    if (image_len < SUB_IMG_OFFSET + SUB_FLASH_SIZE) {
        error_report("k10d: FRN_COMPANION needs the full image (companion program at 0x%x)",
                     SUB_IMG_OFFSET);
        exit(1);
    }

    memory_region_init(&sub_root, NULL, "k10d.companion", 0x100000000ULL);
    memory_region_init_io(&sub_io, NULL, &sub_io_ops, NULL, "k10d.companion.io", SUB_IO_SIZE);
    memory_region_add_subregion(&sub_root, SUB_IO_BASE, &sub_io);
    memory_region_init_io(&sub_flctl, NULL, &sub_flctl_ops, NULL, "k10d.companion.flctl",
                          SUB_FLCTL_SIZE);
    memory_region_add_subregion(&sub_root, SUB_FLCTL_BASE, &sub_flctl);
    memory_region_init_ram(&sub_ram, NULL, "k10d.companion.ram", SUB_RAM_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_RAM_BASE, &sub_ram);
    memory_region_init_ram(&sub_flash, NULL, "k10d.companion.flash", SUB_FLASH_SIZE, &error_fatal);
    memory_region_add_subregion(&sub_root, SUB_FLASH_BASE, &sub_flash);
    memcpy(memory_region_get_ram_ptr(&sub_flash), image + SUB_IMG_OFFSET, SUB_FLASH_SIZE);

    /* the reset state lives in the CPU (survives reset); FR reset loads PC from the vector */
    Object *obj = object_new(cpu_type);
    CPUFRNState *env = &FRN_CPU(obj)->env;
    const uint8_t *vec = image + SUB_IMG_OFFSET + (SUB_TBR_RESET + 0x3FC - SUB_FLASH_BASE);
    env->reset_pc = (uint32_t)vec[0] << 24 | vec[1] << 16 | vec[2] << 8 | vec[3];
    env->reset_tbr = SUB_TBR_RESET;
    env->reset_state_set = true;
    env->board_main = false;
    env->code_lo = SUB_FLASH_BASE;
    env->code_hi = SUB_FLASH_BASE + SUB_FLASH_SIZE;
    object_property_set_link(obj, "memory", OBJECT(&sub_root), &error_fatal);
    object_property_set_bool(obj, "start-powered-off", true, &error_fatal);
    qdev_realize(DEVICE(obj), NULL, &error_fatal);
    object_unref(obj);
    cpu_reset(CPU(obj));                 /* ILM 15, I = 0, S = 0, PC/TBR from the reset state */
    k10d_companion_env = env;
    fprintf(stderr, "[companion] FR CPU up: reset PC 0x%05x, TBR 0x%05x\n", env->pc, env->tbr);
}

const uint8_t *k10d_companion_flash(void)
{
    return k10d_companion_env ? memory_region_get_ram_ptr(&sub_flash) : NULL;
}
