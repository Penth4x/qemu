/*
 * Pentax K10D (Fujitsu Milbeaut MB91683 / FR60Lite) bare-metal board.
 * Minimal bring-up board for the K10D firmware (FWDC162B.BIN). Maps the ROM,
 * SDRAM and work RAM, loads the firmware with -bios, and enters at the known
 * K10D entry point. Peripherals (Milbeaut timer, the stateful 0x67000000 block,
 * LCD) are added incrementally; unmapped MMIO reads-as-zero via an unimplemented
 * catch region for bring-up.
 * SPDX-License-Identifier: LGPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/core/boards.h"
#include "hw/core/loader.h"
#include "hw/core/qdev.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/memory.h"
#include "qemu/timer.h"
#include "cpu.h"
#include "k10d_display.h"
#include "hw/frn/k10d_board.h"
#include "frn_i2c_rtc.h"
#include "k10d_lcd.h"
#include "k10d_usb.h"
#include "k10d_sd.h"
#include "k10d_prime_irq.h"
#include "k10d_sound.h"
#include "hw/block/flash.h"
#include "k10d_companion.h"
#include "hw/core/qdev-properties.h"
#include "hw/frn/frn_env.h"   /* last: caches every getenv */
uint8_t *k10d_host_lowram, *k10d_host_rom, *k10d_host_sdram, *k10d_host_wram;
/* FRN_SDRAM_SIZE: real backed SDRAM size (power-of-2, <= 256 MiB). Default 256 MiB = the real K10D.
 * CORRECTION (d361, live !peek over USB): the K10D has the FULL 256 MiB (0x80000000..0x8FFFFFFF),
 * PROVEN -- 0x84080000/0x88080000/0x8C080000 read distinct from 0x80080000 (zero aliasing at 64/128/
 * 192 MiB), and Layer A@250.5MiB + Layer B@251.1MiB are both live distinct backed RAM. 0x40070014 =
 * 0x07FFFFFF is a HALFWORD count (x2 = 256 MiB), not a 128 MiB cap as first read. The d361 green-blink
 * bug was NOT an SDRAM alias -- it was the OSD Layer-B alpha-bit0 blink attribute (see k10d_display.c).
 * This FRN_SDRAM_SIZE<256 aliasing model is therefore a generic what-if (a smaller hypothetical SDRAM),
 * NOT the real K10D; the default 256 MiB is the measured hardware. Kept for modelling other configs. */
uint32_t k10d_sdram_size = 0x10000000u;
uint8_t *k10d_host_blk5c;   /* 0x5c000000 RAM block (holds the reload-timer bank at +0x2000) */
static uint8_t *k10d_host_sram6b; /* 0x6b000000 IRQ mux mask/status block (imaging_irq_mux50) */
uint32_t k10d_dev_irq_bits = 0;   /* Event-driven level-IRQ summary (K10D_DEV_IRQ_*) */
int k10d_sd_eject_active = 0;     /* 1 only when FRN_SD_EJECT_MS is set (gates k10d_sd_tick) */
/* The low 8 MiB of the ROM window is the main flash chip (k10d_flash_mr): k10d_host_rom points at
 * its storage and is only used while the chip is in read-array mode (k10d_flash_array_mode);
 * k10d_host_rom_hi is the plain-RAM upper 8 MiB (0x10800000). */
uint8_t *k10d_host_rom_hi;
MemoryRegion *k10d_flash_mr;

#define K10D_FLASH_SIZE 0x00800000u
#define K10D_IMG_SIZE   0x00840000u         /* FWDC162B.BIN as loaded with -bios */
static uint8_t *k10d_flash_orig;            /* the chip's contents at power-on */

int k10d_flash_array_mode(void)
{
    return !k10d_flash_mr || memory_region_is_romd(k10d_flash_mr);
}

/* FRN_FLASH_SAVE=path: when the flash (or the companion CPU's ROM) changed, write the image at exit
 * (SIGTERM included) in the -bios layout, so it can be booted again (settings kept) or compared
 * against what a reflash was given: the chip's 8 MiB, then the companion ROM (0x40000) when that
 * CPU is modelled, else the rest of the loaded image. */
static void k10d_flash_save(void)
{
    const char *p = getenv("FRN_FLASH_SAVE");
    const uint8_t *fl = memory_region_get_ram_ptr(k10d_flash_mr);
    const uint8_t *sub = k10d_companion_enabled() ? k10d_companion_flash() : NULL;
    int dirty = memcmp(fl, k10d_flash_orig, K10D_FLASH_SIZE) != 0 || (sub && k10d_companion_flash_dirty());
    FILE *f = (p && dirty) ? fopen(p, "wb") : NULL;
    if (!f) return;
    fwrite(fl, 1, K10D_FLASH_SIZE, f);
    fwrite(sub ? sub : k10d_host_rom_hi, 1, K10D_IMG_SIZE - K10D_FLASH_SIZE, f);
    fclose(f);
    fprintf(stderr, "[flash] image saved to %s%s\n", p, sub ? " (main+companion)" : "");
}

/*
 * Background MMIO: everything that is not RAM/ROM reads as 0xffffffff and
 * ignores writes — matching fremu.py's mmio_default ("all ready bits set",
 * benign for status polls). Stateful peripherals (timer, 0x67000000 block,
 * LCD) are added later as higher-priority device regions over this.
 */
/* Unmapped-access trap (FRN_LOG_UNMAPPED): every access that falls through to the
 * background handler is to a region we have NOT modeled -- reads return what was
 * written there, else a default (all-ones or 0); see frn_bg_store below. Log each distinct address once, with the
 * firmware PC, so missing peripheral/RAM regions announce themselves instead of
 * silently misbehaving (Andrew d308). */
static inline uint32_t frn_cur_pc(void)
{
    return current_cpu ? FRN_CPU(current_cpu)->env.pc : 0;
}
static void frn_log_unmapped(const char *kind, uint32_t addr, uint32_t val, unsigned size)
{
    static int on = -1;
    if (on < 0) on = getenv("FRN_LOG_UNMAPPED") ? 1 : 0;
    if (!on) return;
    static uint32_t seen[2048]; static int ns, nlog;
    if (nlog > 16000) return;
    for (int i = 0; i < ns; i++) if (seen[i] == addr) return;   /* dedup by addr */
    if (ns < 2048) seen[ns++] = addr;
    /* tag: is it in the "all-ones default MMIO" window (partly expected) or truly dark? */
    int periph = (addr >= 0x40000000 && addr < 0x50000000) ||
                 (addr >= 0x67000000 && addr < 0x67001000);
    fprintf(stderr, "[UNMAPPED %s%s] 0x%08x = 0x%08x (sz%u) pc~0x%08x\n",
            kind, periph ? "/periph" : "/DARK", addr, val, size, frn_cur_pc());
    nlog++;
}

/* Read-your-writes for unmodelled addresses (Andrew: "the firmware should be able to
 * read its own writes ... or simply treated as ram"). Every byte the firmware writes to
 * an address no device model claims is kept in a sparse store and read back exactly;
 * bytes never written keep the old defaults (all-ones in the MMIO windows, 0 elsewhere).
 * First writes per address are still reported by FRN_LOG_UNMAPPED. FRN_BG_RAM=0 restores
 * the old drop-writes behaviour. */
static GHashTable *frn_bg_store;          /* addr+1 -> byte+1 */
static int frn_bg_ram_on(void)
{
    static int on = -1;
    if (on < 0) { const char *s = getenv("FRN_BG_RAM"); on = !(s && s[0] == '0'); }
    return on;
}

/*
 * Strict-silicon mode models real-FR60Lite ordering/behaviour that QEMU's forgiving emulation
 * would otherwise mask -- the bug-detectors (B1 one-shot, K12 8-bit GPIO, B2 VCC discharge, U2
 * EP wedge, OSD-blink, uninit reads) that each turned a real silicon bug RED on the K10D.
 *
 * DEFAULT: ON (silicon-faithful). Every forgiveness that reached real hardware this campaign
 * (CH1 timer, B1, USB EP0 poll, OSD alpha-blink) passed because the emulator was forgiving by
 * default; strict-by-default means routine testing catches this class before a physical flash.
 * Opt OUT with FRN_FORGIVING=1 (or FRN_STRICT_SILICON=0) for fast/loose dev iteration.
 * NOTE: the CH0 timer-accuracy prescaler is NOT part of this -- it is on its own FRN_CH0_TIMING
 * flag (default off) because it slows the hot normal-boot path ~16x; it is fidelity, not a detector.
 *
 * HARD RULE for every strict detector (why default-on is safe): it MUST pass unmodified stock 1.3x
 * with 0 violations BOTH no-card AND card-inserted, AND turn a known-buggy firmware RED -- a check
 * that stock trips is wrong, a check with no RED firmware is unvalidated.
 *
 * (A reverted R1 "SDHCI card-detect before clock init" gate lived here. Running stock WITH a card
 * under strict FALSIFIED it: card-detect is physical-pin-driven, clock-independent per SDHCI 2.2.9.
 * R1 was a misdiagnosis the strict test itself caught. 0x6b000004 bit25 is an ImagingIrqMux SD IRQ
 * mask, not a clock gate.)
 */
static int frn_strict_silicon(void)
{
    /* UNCONDITIONAL (d361): these are PROVEN silicon behaviours (B1 one-shot, K12 8-bit GPIO, B2 VCC
     * discharge) -- there is no reason to let the emulator permit what the hardware does not, so the
     * former FRN_FORGIVING/FRN_STRICT_SILICON opt-out is retired. The one genuinely-costly check (CH0
     * timer /16) keeps its own FRN_CH0_TIMING opt-in; everything here is cheap and always on. */
    return 1;
}
static uint64_t frn_bg_stored(hwaddr addr, unsigned size, uint64_t dflt, int *any)
{
    uint64_t v = 0; *any = 0;
    for (unsigned i = 0; i < size; i++) {
        gpointer p = frn_bg_store ? g_hash_table_lookup(frn_bg_store, GUINT_TO_POINTER((uint32_t)addr + i + 1)) : NULL;
        uint8_t b = p ? (uint8_t)(GPOINTER_TO_UINT(p) - 1) : (uint8_t)(dflt >> (8 * (size - 1 - i)));
        if (p) *any = 1;
        v = (v << 8) | b;
    }
    return v;
}
static uint64_t frn_bg_read(void *opaque, hwaddr addr, unsigned size)
{
    static int dbg_keyrd = -1;
    if (dbg_keyrd < 0) dbg_keyrd = getenv("FRN_DBG_KEYRD") ? 1 : 0;
    if (dbg_keyrd) {
        static uint32_t seen2[64]; static int ns2;
        int f=0; for(int i=0;i<ns2;i++) if(seen2[i]==(uint32_t)addr){f=1;break;}
        if(!f && ns2<64){ seen2[ns2++]=(uint32_t)addr;
            fprintf(stderr, "[bgrd] 0x%08x sz%u\n", (uint32_t)addr, size); }
    }
    /* FRN_MMIO_ZERO=lo-hi : return 0 instead of all-ones in that range (test a
     * "first-boot blank persistent store" hypothesis for where the date-set flag
     * is sourced). */
    static long zlo = -2, zhi = 0;
    if (zlo == -2) {
        const char *s = getenv("FRN_MMIO_ZERO"); zlo = -1;
        if (s) { char *e; zlo = strtol(s, &e, 16); if (*e=='-') zhi = strtol(e+1, NULL, 16); }
    }
    if (zlo >= 0 && addr >= (uint64_t)zlo && addr < (uint64_t)zhi) {
        return 0;
    }
    /* FRN_LOG_RD=lo-hi : log each distinct read address in range (capped) to find
     * the key/button input poll register. */
    {
        static long rlo = -2, rhi = 0; static uint32_t seen[512]; static int ns, nlog;
        if (rlo == -2) { const char *s = getenv("FRN_LOG_RD"); rlo = -1;
            if (s) { char *e; rlo = strtol(s,&e,16); if (*e=='-') rhi = strtol(e+1,NULL,16); } }
        if (rlo >= 0 && addr >= (uint64_t)rlo && addr < (uint64_t)rhi && nlog < 4000) {
            int f = 0; for (int i=0;i<ns;i++) if (seen[i]==(uint32_t)addr){f=1;break;}
            if (!f && ns<512) { seen[ns++]=(uint32_t)addr;
                fprintf(stderr, "[rd] 0x%08x\n", (uint32_t)addr); nlog++; }
        }
    }
    /* FRN_KEYPULSE=addr:andmask:after:dur[,addr:...] — edge-triggered key
     * injection into the 0x40060000 GPIO key-port block. The key driver
     * (0x10451100-0x10451230) reads each 16-bit port every scan and detects a
     * press as an active-low HIGH->LOW transition (debounced over several
     * scans). A static FRN_FORCE can't make an edge, so we PULSE: counting reads
     * of the exact `addr`, for reads [after, after+dur) we return
     * (0xffff & ~andmask) (masked bits driven LOW = pressed); otherwise 0xffff
     * (released). That yields release->press->release so the debounce fires.
     * Units of after/dur = number of reads of that addr (~1 per frame scan). */
    {
        static int kp_init = 0;
        static uint32_t kp_a[8], kp_m[8]; static long kp_after[8], kp_dur[8], kp_cnt[8];
        static int kp_n = 0;
        if (!kp_init) { kp_init = 1;
            const char *s = getenv("FRN_KEYPULSE");
            while (s && *s && kp_n < 8) {
                char *e; uint32_t a = (uint32_t)strtoul(s, &e, 16);
                if (e == s || *e != ':') break;
                uint32_t m = (uint32_t)strtoul(e+1, &e, 16); if (*e==':') e++;
                long af = strtol(e, &e, 0); if (*e==':') e++;
                long du = strtol(e, &e, 0);
                kp_a[kp_n]=a; kp_m[kp_n]=m; kp_after[kp_n]=af; kp_dur[kp_n]=du; kp_cnt[kp_n]=0; kp_n++;
                s = (*e==',') ? e+1 : e;
            }
        }
        for (int i = 0; i < kp_n; i++) {
            if ((uint32_t)addr == kp_a[i]) {
                long c = kp_cnt[i]++;
                if (c >= kp_after[i] && c < kp_after[i] + kp_dur[i]) {
                    static int logged[8];
                    if (!logged[i]) { logged[i] = 1;
                        fprintf(stderr, "[keypulse] 0x%08x driven LOW (0x%04x) at read #%ld\n",
                                kp_a[i], (unsigned)(0xffffu & ~kp_m[i]), c); }
                    return (uint64_t)(0xffffu & ~kp_m[i]);
                }
                return 0xffffu;
            }
        }
    }
    /* fremu: MMIO ranges read as all-ones (mmio_default); everything else is
     * RAM that reads 0 when unwritten. */
    int mmio = (addr >= 0x01000000 && addr < 0x10000000) ||
               (addr >= 0x40000000 && addr < 0x50000000) ||
               (addr >= 0x67000000 && addr < 0x67001000);
    uint64_t dflt = mmio ? 0xffffffffffffffffULL : 0;
    if (frn_bg_ram_on() && frn_bg_store) {
        int any; uint64_t v = frn_bg_stored(addr, size, dflt, &any);
        if (any) {
            static int lg = -1; static int nl;
            if (lg < 0) lg = getenv("FRN_LOG_BGRAM") ? 1 : 0;
            uint64_t m = size >= 8 ? ~0ULL : ((1ULL << (8 * size)) - 1);
            if (lg && v != (dflt & m) && nl++ < 200)
                fprintf(stderr, "[bgram] rd 0x%08x sz%u = 0x%llx (default 0x%llx) pc~0x%08x\n",
                        (uint32_t)addr, size, (unsigned long long)v, (unsigned long long)(dflt & m), frn_cur_pc());
            return v;
        }
    }
    if (mmio) return dflt;
    frn_log_unmapped("RD", (uint32_t)addr, 0, size);   /* truly-dark read -> 0 */
    return 0;
}
static void frn_bg_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    /*
     * Display-controller write logging (inspectability). FRN_LOG_DISP logs every
     * write into the 0x40000000 peripheral window — in particular the OSDC plane
     * base registers (0x40000000/0x40004000/0x40008000) and palette (~0x40040390)
     * — so we can find where the firmware points the real (planar) framebuffer
     * and recover the CLUT. Values that look like SDRAM pointers are flagged.
     */
    static int on = -1;
    if (on < 0) {
        on = getenv("FRN_LOG_DISP") ? 1 : 0;
    }
    if (on && addr >= 0x40000000 && addr < 0x40100000) {
        const char *tag = "";
        if ((val & 0xff000000u) == 0x80000000u || (val & 0xff000000u) == 0x6a000000u) {
            tag = "  <-- RAM ptr";
        }
        fprintf(stderr, "[disp] wr 0x%08x = 0x%08x (sz%u)%s\n",
                (uint32_t)addr, (uint32_t)val, size, tag);
    }
    /* FRN_LOG_WR=lo-hi : log each distinct write address in range (capped). */
    {
        static long wlo = -2, whi = 0; static uint32_t wseen[512]; static int wns, wnlog;
        if (wlo == -2) { const char *s = getenv("FRN_LOG_WR"); wlo = -1;
            if (s) { char *e; wlo = strtol(s,&e,16); if (*e=='-') whi = strtol(e+1,NULL,16); } }
        if (wlo >= 0 && addr >= (uint64_t)wlo && addr < (uint64_t)whi && wnlog < 4000) {
            int f = 0; for (int i=0;i<wns;i++) if (wseen[i]==(uint32_t)addr){f=1;break;}
            if (!f && wns<512) { wseen[wns++]=(uint32_t)addr;
                fprintf(stderr, "[wr] 0x%08x = 0x%08x (sz%u)\n", (uint32_t)addr, (uint32_t)val, size); wnlog++; }
        }
    }
    frn_log_unmapped("WR", (uint32_t)addr, (uint32_t)val, size);  /* first write per address */
    if (frn_bg_ram_on()) {
        if (!frn_bg_store) frn_bg_store = g_hash_table_new(g_direct_hash, g_direct_equal);
        for (unsigned i = 0; i < size; i++)
            g_hash_table_insert(frn_bg_store, GUINT_TO_POINTER((uint32_t)addr + i + 1),
                                GUINT_TO_POINTER((uint32_t)((val >> (8 * (size - 1 - i))) & 0xff) + 1));
    }
}
static const MemoryRegionOps frn_bg_ops = {
    .read = frn_bg_read,
    .write = frn_bg_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* Key/GPIO port device at 0x40060000 (0x40 bytes). Unlike frn_bg (which DROPS
 * writes), this PERSISTS the firmware's writes - essential because the key driver
 * read-modify-writes a key-state accumulator (0x4006001e) each scan; with dropped
 * writes it never accumulates -> no key CHANGE is ever seen -> the change-triggered
 * key decode never fires. Backing bytes init to 0xff (active-low keys = idle/not
 * pressed). FRN_KEYPULSE drives chosen offsets LOW on read (a press edge) - matched
 * on the ABSOLUTE address (0x40060000+off) to keep the env format consistent. */
static uint8_t frn_keyram[0x40];
static int frn_keyram_init;
static uint64_t frn_key_read(void *opaque, hwaddr off, unsigned size)
{
    if (!frn_keyram_init) { memset(frn_keyram, 0xff, sizeof frn_keyram); frn_keyram_init = 1; }
    uint32_t abs = 0x40060000u + (uint32_t)off;
    /* FRN_KEYPULSE edge injection (same syntax as frn_bg_read, absolute addr). */
    static int kp_init = 0;
    static uint32_t kp_a[8], kp_m[8]; static long kp_after[8], kp_dur[8], kp_cnt[8];
    static int kp_n = 0;
    if (!kp_init) { kp_init = 1; const char *s = getenv("FRN_KEYPULSE");
        while (s && *s && kp_n < 8) { char *e; uint32_t a = (uint32_t)strtoul(s,&e,16);
            if (e==s || *e!=':') break;
            uint32_t m=(uint32_t)strtoul(e+1,&e,16); if(*e==':')e++;
            long af=strtol(e,&e,0); if(*e==':')e++; long du=strtol(e,&e,0);
            kp_a[kp_n]=a; kp_m[kp_n]=m; kp_after[kp_n]=af; kp_dur[kp_n]=du; kp_cnt[kp_n]=0; kp_n++;
            s=(*e==',')?e+1:e; } }
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        uint32_t ba = abs + i; uint8_t byte = frn_keyram[(off + i) & 0x3f];
        for (int k = 0; k < kp_n; k++) if (kp_a[k] == ba) {
            long c = kp_cnt[k]++;
            if (c >= kp_after[k] && c < kp_after[k] + kp_dur[k]) byte = (uint8_t)(0xff & ~kp_m[k]);
        }
        v = (v << 8) | byte;       /* big-endian */
    }
    return v;
}
static void frn_key_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (!frn_keyram_init) { memset(frn_keyram, 0xff, sizeof frn_keyram); frn_keyram_init = 1; }
    for (unsigned i = 0; i < size; i++)
        frn_keyram[(off + size - 1 - i) & 0x3f] = (uint8_t)(val >> (8 * i));  /* big-endian */
}
static const MemoryRegionOps frn_key_ops = {
    .read = frn_key_read,
    .write = frn_key_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * 0x67000000 = SD card host controller, standard SDHCI register layout (the firmware's
 * accessors: +0x04 block size, +0x08 argument, +0x0C transfer mode, +0x0E command
 * (index<<8 | response flags; 0x0802 CMD8, 0x371a CMD55, 0x2902 ACMD41, 0x333a ACMD51,
 * 0x061a ACMD6, 0x063a CMD6), +0x10..+0x1C response, +0x20 buffer data port, +0x24
 * present state, +0x28 host control (bit 1 = 4-bit bus), +0x30 normal interrupt
 * status (bit 0 command complete, bit 1 transfer complete, bit 5 buffer read ready,
 * bit 15 error interrupt)). Model: a 0x1000 register file, big-endian. Writes store,
 * then force "all operations complete": present state 0x24=0x01F70F00 (bit 16 card
 * inserted), 0x28-0x33 cleared, then the 0x30 read path below synthesises status.
 */
static uint8_t frn_p67[0x1000];
/* Present-state bits 16-23 (+0x25): 16 card inserted, 17 card state stable, 18 card-detect
 * pin, 19 write-enable pin (1 = writable), 20-23 DAT line levels. No card unless an image is
 * given (FRN_SD=path); FRN_SD_PRESENT=1 keeps the old "inserted, write-protected, no data"
 * card. */
static uint8_t frn_sd_present_bits(void)
{
    static int st = -1; static int64_t t0 = -1, eject_ms = -2;
    if (st < 0) st = k10d_sd_present() ? 2 : getenv("FRN_SD_PRESENT") ? 1 : 0;
    /* FRN_SD_EJECT_MS=n: the card is "pulled" n ms of EMULATED time (frn_clock_ns) after the first poll. The boot-block
     * recovery loader waits for card inserted (bit 16) to clear (">>> EJECT SD CARD <<<")
     * before it runs the flasher. */
    if (eject_ms == -2) { const char *e = getenv("FRN_SD_EJECT_MS"); eject_ms = e ? atoi(e) : -1; }
    if (eject_ms >= 0 && st == 2) {
        int64_t now = frn_clock_ns() / 1000000;     /* emulated ms: deterministic, unlike the host clock */
        if (t0 < 0) t0 = now;
        if (now - t0 >= eject_ms) return 0xf2;
    }
    return st == 2 ? (k10d_sd_write_protected() ? 0xf7 : 0xff) : st == 1 ? 0xf7 : 0xf2;
}

/*
 * SDHCI Slot 1 (0x67000000) latched interrupt status registers (SDHCI 2.00 + stock
 * sdhc_regs.c @ 0x1044b32c..0x1044b50a, reset_sdhc_controller_regs @ 0x1044898a,
 * sdhc_ctrl_irq_handler @ 0x1044796c, sdhc_ctrl_set_card_irq_enable @ 0x10447bdc):
 *   +0x30/+0x31 normal_int_status  (W1C & 0x81ff: b0 CMD_DONE, b1 XFER_DONE, b6 CARD_INS, b7 CARD_REM, b15 ERR)
 *   +0x32/+0x33 error_int_status   (W1C & 0x01ff: b0..3 CMD err, b4..6 DAT err, b7 cur-lim, b8 ACMD12)
 *   +0x34/+0x35 normal_int_stat_en (& 0x81ff)
 *   +0x36/+0x37 error_int_stat_en  (& 0x01ff)
 *   +0x38/+0x39 normal_int_sig_en  (& 0x81ff; stock enables 0x00c0 = Card Insert/Remove)
 *   +0x3a/+0x3b error_int_sig_en   (& 0x01ff; stock disables 0x0000 = errors polled)
 * Level-triggered IRQ -> FR30 Vector 49 (ICR33 @ 0x461, irq_idx 0x1e).
 */
static uint16_t p67_norm_st = 0;
static uint16_t p67_err_st  = 0;
static int p67_last_present = -1;
static uint32_t p67_tick_div = 0;

static inline void frn_sd_update_irq_bit(void)
{
    k10d_dev_irq_set(K10D_DEV_IRQ_SD, k10d_sd_irq49());
}

static void frn_sd_check_cd(void)
{
    int cur = (frn_sd_present_bits() & 0x01u) ? 1 : 0;
    if (p67_last_present < 0) {
        p67_last_present = cur;
        return;
    }
    if (cur != p67_last_present) {
        p67_last_present = cur;
        uint16_t norm_en = ((uint16_t)frn_p67[0x34] << 8) | frn_p67[0x35];
        if (!cur) {
            if (norm_en & 0x0080u) {
                p67_norm_st |= 0x0080u; /* Card Removal Interrupt */
            }
            if (getenv("FRN_SD_LOG") || getenv("FRN_LOG_P67")) {
                fprintf(stderr, "[sd] card removed -> p67_norm_st=0x%04x (stat_en=0x%04x sig_en=0x%04x)\n",
                        p67_norm_st, norm_en, ((uint16_t)frn_p67[0x38] << 8) | frn_p67[0x39]);
            }
        } else {
            if (norm_en & 0x0040u) {
                p67_norm_st |= 0x0040u; /* Card Insertion Interrupt */
            }
        }
        frn_sd_update_irq_bit();
    }
}

void k10d_sd_tick(void)
{
    if (!k10d_sd_eject_active) {
        return;
    }
    if ((++p67_tick_div & 0x0fffu) == 0u) {
        frn_sd_check_cd();
    }
}

int k10d_sd_irq49(void)
{
    if ((p67_norm_st | p67_err_st) == 0u) {
        return 0;
    }
    uint16_t norm_en  = ((uint16_t)frn_p67[0x34] << 8) | frn_p67[0x35];
    uint16_t err_en   = ((uint16_t)frn_p67[0x36] << 8) | frn_p67[0x37];
    uint16_t norm_sig = ((uint16_t)frn_p67[0x38] << 8) | frn_p67[0x39];
    uint16_t err_sig  = ((uint16_t)frn_p67[0x3a] << 8) | frn_p67[0x3b];
    if ((p67_norm_st & norm_en & norm_sig & 0x01ffu) != 0u) {
        return 1;
    }
    if ((p67_err_st & err_en & err_sig & 0x01ffu) != 0u) {
        return 1;
    }
    return 0;
}

/* Interrupt status (+0x30) combines polled command/transfer/buffer readiness with
 * real latched W1C card-detect (bits 6-7) and error summary (bit 15 = p67_err_st != 0). */
/* FRN_P67_371A_DG diagnostic flag: set true while a 0x371a command txn is in flight
 * (see the 0x30 read handler + the 0x0e command-write handler). */
int frn_p67_371a_dg = 0;
static uint64_t frn_p67_read(void *opaque, hwaddr off, unsigned size)
{
    /* FRN_P67BTN="off:val,off:val" : override p67 bytes on read (inject button
     * state). Lets us test whether the 0x67000000 chip is the button source and
     * find the MENU/4-way bits, to drive menus in-emulator. */
    static int btn_init = 0; static uint8_t btn_val[0x40]; static uint8_t btn_set[0x40];
    if (!btn_init) { btn_init = 1;
        const char *s = getenv("FRN_P67BTN");
        while (s && *s) { char *e; long o = strtol(s,&e,16); if (e==s||*e!=':') break;
            long v = strtol(e+1,&e,16); if (o>=0&&o<0x40){btn_val[o]=(uint8_t)v;btn_set[o]=1;}
            s = (*e==',')?e+1:e; }
    }
    if (off < 0x40) { for (unsigned i=0;i<size;i++) if (btn_set[(off+i)&0x3f]) {
        /* a byte in this access is overridden: build the value with overrides */
        uint64_t v=0; for (unsigned j=0;j<size;j++){ uint32_t a=(off+j)&0xfff;
            uint8_t b = (a<0x40 && btn_set[a])?btn_val[a]:frn_p67[a]; v=(v<<8)|b; }
        return v; } }
    static int p67log = -1;
    if (p67log < 0) p67log = getenv("FRN_LOG_P67") ? 1 : 0;
    if (p67log && !(off >= 0x24 && off <= 0x33)) {   /* skip the status/handshake block */
        uint64_t rv = 0;
        for (unsigned i = 0; i < size; i++) rv = (rv << 8) | frn_p67[(off + i) & 0xfff];
        fprintf(stderr, "[p67rd] off 0x%03x sz%u = 0x%0*llx\n",
                (unsigned)off, size, size * 2, (unsigned long long)rv);
    }
    if (off <= 0x25 && off + size > 0x25) {
        frn_sd_check_cd();
        frn_p67[0x25] = frn_sd_present_bits();
    }
    if (off <= 0x31 && off + size > 0x30) {
        frn_sd_check_cd();
        static uint32_t frame;
        frame++;
        /* bit 15 = SDHCI error interrupt: sdhc_error_interrupt_pending FUN_1044b35e
         * fails every command while it is set. Clear unless FRN_P67_READY or p67_err_st sets it. */
        static int ready = -1;
        if (ready < 0) ready = getenv("FRN_P67_READY") ? 0x8000 : 0;
        /* bits 0-1 command/transfer complete: sticky-latched in p67_norm_st until W1C
         * (merged below) on top of the legacy poll toggle; bit 5 buffer read ready
         * (sdhc_read_buffer waits for it before reading the data port). */
        uint16_t sync = (uint16_t)ready | 0x0020 | ((frame & 1) ? 0x0003 : 0x0000);
        if (k10d_sd_present())           /* image-backed card: real buffer-ready bits */
            sync = (uint16_t)ready | ((frame & 1) ? 0x0003 : 0x0000)
                 | (k10d_sd_read_ready() ? 0x0020 : 0) | (k10d_sd_write_ready() ? 0x0010 : 0);
        /* Merge real latched W1C status bits (Card Insert/Remove bits 6-7, CMD/XFER) and error summary */
        sync |= (p67_norm_st & 0x01ffu);
        if (p67_err_st & 0x01ffu) {
            /* A latched error must NOT be masked by the synthetic CMD/XFER-complete frame
             * toggle: on a real CMD_TIMEOUT, CMD_COMPLETE (bit0) is NEVER set, so stock
             * sdhc_wait_int_status loops and returns 0 (it never enters the cmd-error path).
             * Drop the fake 0x0003 toggle; expose only the real latched bits + error summary.
             * Zero behavior change when p67_err_st == 0. (Caught by FRN_SD_DEAD vs stock 1.31.) */
            sync = (p67_norm_st & 0x01ffu) | 0x8000u;
        }
        /* FRN_P67_371A_DG (diagnostic): raise the error interrupt during CMD55, so the
         * card does not answer APP_CMD and sd_card_init_worker takes the MMC init table. */
        if (frn_p67_371a_dg) sync |= 0x8000;
        frn_p67[0x30] = sync >> 8;
        frn_p67[0x31] = sync & 0xff;
    }
    if (off <= 0x33 && off + size > 0x32) {
        uint16_t es = p67_err_st & 0x01ffu;
        frn_p67[0x32] = es >> 8;
        frn_p67[0x33] = es & 0xff;
    }
    /* 0x67000020 = SDHCI buffer data port: data-transfer commands are read from it word by
     * word (sdhc_read_buffer FUN_104499ca). The data depends on the command (last write to
     * +0x0E). CMD6 SWITCH_FUNC (0x063a) status: bit 0x20000 set (function supported),
     * bits 24-27 != 0xf. */
    if (off == 0x20 && size == 4) { uint32_t dv; if (k10d_sd_data_read32(&dv)) return dv; }
    if (off == 0x20 && size == 4) {
        uint16_t lastcmd = ((uint16_t)frn_p67[0x0e] << 8) | frn_p67[0x0f];
        if (lastcmd == 0x063a) return 0x00020000u;
        /* ACMD51 SEND_SCR (0x333a, sd_acmd51_read_scr FUN_104485ce): the 8-byte SCR.
         * Byte 1 low nibble = SD_BUS_WIDTHS (bit 0 1-bit, bit 2 4-bit); sd_select_bus_width
         * fails the card if neither is set. byte 1 = 0x01: a 1-bit-only card. */
        if (lastcmd == 0x333a) return 0x00010000u;
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | frn_p67[(off + i) & 0xfff];   /* big-endian */
    }
    return v;
}
static void frn_p67_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    { static int wl = -1; if (wl < 0) wl = getenv("FRN_LOG_P67") ? 1 : 0;
      if (wl && off < 0x40) fprintf(stderr, "[p67wr] off 0x%03x sz%u = 0x%0*llx\n",
          (unsigned)off, size, size*2, (unsigned long long)val); }
    if (off == 0x20 && size == 4 && k10d_sd_data_write32((uint32_t)val)) return;   /* card data */
    /* W1C interrupt status registers (+0x30/+0x32) and software reset (+0x2f) */
    if (off == 0x30 && size == 2) {
        p67_norm_st &= ~(uint16_t)(val & 0x81ffu);
        frn_p67[0x30] = p67_norm_st >> 8;
        frn_p67[0x31] = p67_norm_st & 0xff;
        frn_sd_update_irq_bit();
        return;
    }
    if (off == 0x32 && size == 2) {
        p67_err_st &= ~(uint16_t)(val & 0x01ffu);
        frn_p67[0x32] = p67_err_st >> 8;
        frn_p67[0x33] = p67_err_st & 0xff;
        frn_sd_update_irq_bit();
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        frn_p67[(off + size - 1 - i) & 0xfff] = (val >> (8 * i)) & 0xff;
    }
    if (off <= 0x2f && off + size > 0x2f) {
        uint8_t rst = frn_p67[0x2f];
        if (rst & 0x01u) {
            p67_norm_st = 0;
            p67_err_st = 0;
            memset(&frn_p67[0x34], 0, 8); /* SDHCI RESET_ALL zeroes +0x34..+0x3b enables */
        }
        if (rst & 0x02u) { p67_err_st &= ~0x000fu; }
        if (rst & 0x04u) { p67_err_st &= ~0x0070u; }
        frn_p67[0x2f] = 0; /* software reset self-clears immediately */
    }
    /* SD command response. Writing the command register (+0x0E) issues the command whose
     * argument is at +0x08; the response lands in +0x10..+0x1C (sdhc_latch_response copies
     * it to host+0x3b4..). Per command (index = high byte):
     *  - CMD8  SEND_IF_COND 0x0802: R7 echoes the argument (check pattern 0xAA).
     *  - ACMD41 0x2902: OCR, bit 31 (byte 0 bit 7) = card power-up done.
     *  - CMD1 (MMC) 0x0102: OCR, same busy bit.
     *  - everything else: R1 card status with no error bits (mask 0xfdf90008). */
    if (off <= 0x0e && off + size > 0x0e) {       /* a command was written to 0x0e */
        uint16_t cmd = ((uint16_t)frn_p67[0x0e] << 8) | frn_p67[0x0f];
        /* FRN_P67_371A_DG: mark a 0x371a txn in-flight so the 0x30 read asserts the
         * draw-guard bit15 -> build_hw_txn returns 0 -> worker takes build PATH A. */
        { static int dg = -1; if (dg < 0) dg = getenv("FRN_P67_371A_DG") ? 1 : 0;
          if (dg) frn_p67_371a_dg = (cmd == 0x371a); }
        uint32_t sd_arg = (uint32_t)frn_p67[0x08] << 24 | frn_p67[0x09] << 16 | frn_p67[0x0a] << 8 | frn_p67[0x0b];
        uint32_t sd_bs = ((uint32_t)frn_p67[0x04] << 8 | frn_p67[0x05]) & 0xfff;
        {
          k10d_sd_dbg_regs[0] = (uint32_t)frn_p67[0] << 24 | frn_p67[1] << 16 | frn_p67[2] << 8 | frn_p67[3];
          k10d_sd_dbg_regs[1] = (uint32_t)frn_p67[0x0c] << 8 | frn_p67[0x0d];
          k10d_sd_dbg_regs[2] = (uint32_t)frn_p67[0x06] << 8 | frn_p67[0x07]; }
        { static int wpc = -1; if (wpc < 0) wpc = getenv("FRN_SD_WIPEPC") ? 1 : 0;
          int wi = cmd >> 8;   /* CMD24=0x18 single write, CMD25=0x19 multi write */
          if (wpc && (wi == 24 || wi == 25) && sd_arg < 0x20000 && current_cpu) {
              CPUFRNState *e = &FRN_CPU(current_cpu)->env;
              fprintf(stderr, "[sdwipe] CMD%d arg 0x%08x (sector %u) PC 0x%08x rp 0x%08x sp 0x%08x\n",
                      wi, sd_arg, sd_arg >> 9, e->pc, e->rp, e->regs[15]);
              fprintf(stderr, "[sdwipe]   stack:");
              for (int k = 0; k < 128; k++) {
                  uint8_t b[4]; address_space_read(&address_space_memory, e->regs[15] + k*4,
                      MEMTXATTRS_UNSPECIFIED, b, 4);
                  uint32_t sv = (uint32_t)b[0]<<24|b[1]<<16|b[2]<<8|b[3];
                  if (sv >= 0x10000000u && sv < 0x11000000u) fprintf(stderr, " 0x%08x", sv);
              }
              fprintf(stderr, "\n"); } }
        int sd_r = k10d_sd_command(cmd, sd_arg, &frn_p67[0x10], sd_bs);
        if (sd_r < 0) {
            /* [torture] CMD_TIMEOUT (dead card / strict-SDXC HCS=0 ACMD41): raise the error
             * status + error-interrupt summary, with NO CMD_COMPLETE, so the firmware's bounded
             * error-exit path (sdhc_error_interrupt_pending) fires instead of waiting forever. */
            p67_err_st |= 0x0001;        /* Command Timeout Error */
            frn_sd_update_irq_bit();
        } else if (sd_r) {
            /* image-backed card (k10d_sd.c) answered */
        } else
        if (cmd == 0x0802) {                 /* ping: echo the 0x08 data (0xaa marker) */
            frn_p67[0x10] = frn_p67[0x08]; frn_p67[0x11] = frn_p67[0x09];
            frn_p67[0x12] = frn_p67[0x0a]; frn_p67[0x13] = frn_p67[0x0b];
        } else if (cmd == 0x2902) {          /* ACMD41: OCR power-up done */
            frn_p67[0x10] = 0x80; frn_p67[0x11] = 0; frn_p67[0x12] = 0; frn_p67[0x13] = 0;
        } else if (cmd == 0x0102) {
            /* CMD1 (MMC init table): OCR with bit 31 power-up done; bits 30:29 (byte 0
             * bits 6:5) = access mode, selectable via FRN_P67_BODYMODE (0..3, default 0). */
            static int bm = -2; if (bm == -2) { const char *e = getenv("FRN_P67_BODYMODE"); bm = e ? atoi(e) : 0; }
            uint8_t b0 = 0x80 | ((bm & 2) ? 0x40 : 0) | ((bm & 1) ? 0x20 : 0);
            frn_p67[0x10] = b0; frn_p67[0x11] = 0; frn_p67[0x12] = 0; frn_p67[0x13] = 0;
        } else {                             /* status/control query: clean, no error bits */
            frn_p67[0x10] = 0; frn_p67[0x11] = 0; frn_p67[0x12] = 0; frn_p67[0x13] = 0;
        }
        /* The command has now positioned the card (load_block for a read / xfer_addr+wr_active
         * for a write). Run any port DMA that was armed before this command, so it transfers
         * THIS command's data rather than the previous command's stale position (see
         * k10d_sddma_start). */
        if (sd_r >= 0) { int ri = cmd >> 8;   /* [torture] no DMA flush on a CMD_TIMEOUT */
          if (current_cpu) {
              CPUFRNState *de = &FRN_CPU(current_cpu)->env;
              if (ri == 17 || ri == 18) k10d_sddma_flush_read(de);
              if (ri == 24 || ri == 25) k10d_sddma_flush_write(de);
          } }
        /* Latch real SDHCI command/transfer completion (and optional FRN_SD_ERR fault injection).
         * [torture] skipped entirely on a CMD_TIMEOUT (sd_r < 0): no CMD_COMPLETE bit0, only the
         * err-status + ERR_INT set above, matching real SDHCI. */
        if (sd_r >= 0) {
            uint16_t norm_en = ((uint16_t)frn_p67[0x34] << 8) | frn_p67[0x35];
            uint16_t err_en  = ((uint16_t)frn_p67[0x36] << 8) | frn_p67[0x37];
            uint16_t done_bits = 0x0001u | ((cmd & 0x20u) ? 0x0002u : 0u);
            p67_norm_st |= (done_bits & norm_en);
            /* Optional fault injection FRN_SD_ERR=<hex_mask>[,<cmd_idx>]: inject SDHCI +0x32
             * error bits (e.g. 0x0001 CMD timeout, 0x0020 DATA CRC) on command execution. */
            static int err_init = 0;
            static uint16_t err_mask = 0;
            static int err_cmd = -1;
            if (!err_init) {
                err_init = 1;
                const char *es = getenv("FRN_SD_ERR");
                if (es && *es) {
                    char *ep = NULL;
                    err_mask = (uint16_t)(strtoul(es, &ep, 0) & 0x01ffu);
                    if (ep && *ep == ',') {
                        err_cmd = (int)strtol(ep + 1, NULL, 0);
                    }
                }
            }
            if (err_mask && (err_cmd < 0 || (cmd >> 8) == err_cmd)) {
                p67_err_st |= (err_mask & err_en);
            }
        }
    }
    frn_p67[0x24] = 0x01; frn_p67[0x25] = frn_sd_present_bits();
    frn_p67[0x26] = 0x0f; frn_p67[0x27] = 0x00;
    frn_p67[0x2d] |= 0x02; /* internal clock stable */
    frn_sd_update_irq_bit();
}
static const MemoryRegionOps frn_p67_ops = {
    .read = frn_p67_read,
    .write = frn_p67_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * 0x40090000: PRIME RAW Lossless Huffman (PEF) Codec (PrimeIspSub27a8Driver,
 * prime_isp_sub_27a8_driver.c @ 0x10456ff0..0x10457200; Vec 41 / irq_idx 0x19 /
 * ICR25 0x459 -> asic_irq_handle_watch_counter @ 0x104fae06 -> event 0x80000013 ->
 * prime_huff_sched_on_irq @ 0x10503b58).
 *
 * Historically misidentified as a "watch-counter / RTC" (real RTC is Ricoh R2025S
 * I2C at 0x5c005000). When FRN_CAP_MODEL=1, target/frn/k10d_capture.c owns this
 * register bank and raises real Vec 41 (DS_C41) on PEF encode/decode completion.
 * When FRN_CAP_MODEL=0, keep an idle register file (+0x04 enable R/W & 0x8000,
 * +0x06 status W1C default 0) so reads never see the old hardcoded +0x06=0x8000.
 */
static uint8_t frn_rawhuff_reg[0x40];
static uint64_t frn_rawhuff_read(void *opaque, hwaddr off, unsigned size)
{
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | frn_rawhuff_reg[(off + i) & 0x3fu];
    }
    return v;
}
static void frn_rawhuff_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (size == 4 && off == 0x04) {
        frn_rawhuff_write(opaque, 0x04, val >> 16, 2);
        frn_rawhuff_write(opaque, 0x06, val & 0xffffu, 2);
        return;
    }
    if (size == 2 && off == 0x04) {
        uint16_t m = (uint16_t)(val & 0x8000u);
        frn_rawhuff_reg[0x04] = (uint8_t)(m >> 8);
        frn_rawhuff_reg[0x05] = 0;
        return;
    }
    if (size == 2 && off == 0x06) {
        uint16_t cur = (uint16_t)((frn_rawhuff_reg[0x06] << 8) | frn_rawhuff_reg[0x07]);
        cur &= (uint16_t)~(val & 0x8000u);
        frn_rawhuff_reg[0x06] = (uint8_t)(cur >> 8);
        frn_rawhuff_reg[0x07] = (uint8_t)cur;
        return;
    }
    for (unsigned i = 0; i < size; i++) {
        frn_rawhuff_reg[(off + size - 1 - i) & 0x3fu] = (uint8_t)(val >> (8 * i));
    }
}
static const MemoryRegionOps frn_rawhuff_ops = {
    .read = frn_rawhuff_read,
    .write = frn_rawhuff_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};



/* 0x66000000 = SDHCI slot 0 (unpopulated on K10D PCB; ROM table 0x105a1888 entry 0:
 * mmio=0x66000000, irq=0x3f, reg_svc=0xa0, gpio_svc=0x6f; touched at +0x38 by
 * sdhc_disable_int_signal @ 0x1044b43a). Persists register writes and reports an empty
 * stable slot (present_state +0x24 = 0x01f20f00: bit 17 stable, bit 16 card inserted = 0). */
static uint8_t frn_p66[0x1000];
static uint64_t frn_p66_read(void *opaque, hwaddr off, unsigned size)
{
    frn_p66[0x24] = 0x01; frn_p66[0x25] = 0xf2;
    frn_p66[0x26] = 0x0f; frn_p66[0x27] = 0x00;
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | frn_p66[(off + i) & 0xfff];
    }
    return v;
}
static void frn_p66_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    for (unsigned i = 0; i < size; i++) {
        frn_p66[(off + size - 1 - i) & 0xfff] = (uint8_t)(val >> (8 * i));
    }
}
static const MemoryRegionOps frn_p66_ops = {
    .read = frn_p66_read,
    .write = frn_p66_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* 0x401c0000 = PRIME system/ASIC IRQ status & enable block (Vector 43 / irq_idx 0x1b):
 * Derived from prime_sys_irq_driver.c @ 0x104528a6..0x10452930 and
 * asic_irq_handlers.c @ 0x104faea6 (asic_irq_handle_rtc):
 *   +0x104 / +0x124 (16-bit BE, bits 0..1): W1C IRQ status (default 0)
 *   +0x106 / +0x126 (16-bit BE, bits 0..1): R/W IRQ enable mask (ae_ev_offset_control_ops)
 * Optional diagnostic seed: FRN_PRIME_IRQ43=<hex> sets initial stat0=(v>>8)&3, stat1=v&3. */
static uint8_t frn_prime_irq_mem[0x200];
static uint16_t frn_prime_irq_stat0, frn_prime_irq_stat1;
static uint16_t frn_prime_irq_mask0, frn_prime_irq_mask1;
static int frn_prime_irq43_seeded;
static inline void frn_p43_update_irq_bit(void)
{
    k10d_dev_irq_set(K10D_DEV_IRQ_P43, k10d_prime_irq43());
}
static void frn_prime_irq43_seed(void)
{
    if (frn_prime_irq43_seeded) {
        return;
    }
    frn_prime_irq43_seeded = 1;
    const char *s = getenv("FRN_PRIME_IRQ43");
    if (s && s[0]) {
        unsigned long v = strtoul(s, NULL, 0);
        frn_prime_irq_stat0 = (uint16_t)((v >> 8) & 3u);
        frn_prime_irq_stat1 = (uint16_t)(v & 3u);
    }
    frn_p43_update_irq_bit();
}
int k10d_prime_irq43(void)
{
    return (((frn_prime_irq_stat0 & frn_prime_irq_mask0) & 3u) != 0) ||
           (((frn_prime_irq_stat1 & frn_prime_irq_mask1) & 3u) != 0);
}
static uint64_t frn_prime_irq_read(void *opaque, hwaddr off, unsigned size)
{
    /* Optional legacy FRN_SDDOOR override if explicitly set in env */
    static int sddoor_init; static int sddoor_has; static long sddoor_v;
    if (!sddoor_init) {
        const char *s = getenv("FRN_SDDOOR");
        sddoor_has = (s && s[0]) ? 1 : 0;
        sddoor_v = sddoor_has ? strtol(s, NULL, 0) : 0;
        sddoor_init = 1;
    }
    if (size == 2) {
        if (off == 0x104) return frn_prime_irq_stat0 & 3u;
        if (off == 0x124) return frn_prime_irq_stat1 & 3u;
        if (off == 0x106) return sddoor_has ? (uint64_t)(sddoor_v & 3u) : (frn_prime_irq_mask0 & 3u);
        if (off == 0x126) return sddoor_has ? (uint64_t)(sddoor_v & 3u) : (frn_prime_irq_mask1 & 3u);
        return (frn_prime_irq_mem[off] << 8) | frn_prime_irq_mem[off + 1];
    }
    if (size == 1) {
        if (off == 0x105) return frn_prime_irq_stat0 & 3u;
        if (off == 0x125) return frn_prime_irq_stat1 & 3u;
        if (off == 0x107) return sddoor_has ? (uint64_t)(sddoor_v & 3u) : (frn_prime_irq_mask0 & 3u);
        if (off == 0x127) return sddoor_has ? (uint64_t)(sddoor_v & 3u) : (frn_prime_irq_mask1 & 3u);
        return frn_prime_irq_mem[off];
    }
    if (size == 4) {
        return (frn_prime_irq_mem[off] << 24) | (frn_prime_irq_mem[off + 1] << 16) |
               (frn_prime_irq_mem[off + 2] << 8) | frn_prime_irq_mem[off + 3];
    }
    return 0;
}
static void frn_prime_irq_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (size == 2) {
        if (off == 0x104) {
            frn_prime_irq_stat0 &= (uint16_t)~(val & 3u);
        } else if (off == 0x124) {
            frn_prime_irq_stat1 &= (uint16_t)~(val & 3u);
        } else if (off == 0x106) {
            frn_prime_irq_mask0 = (uint16_t)(val & 3u);
        } else if (off == 0x126) {
            frn_prime_irq_mask1 = (uint16_t)(val & 3u);
        } else {
            frn_prime_irq_mem[off] = (uint8_t)(val >> 8);
            frn_prime_irq_mem[off + 1] = (uint8_t)val;
            return;
        }
        frn_p43_update_irq_bit();
        return;
    }
    if (size == 1) {
        if (off == 0x105) {
            frn_prime_irq_stat0 &= (uint16_t)~(val & 3u);
        } else if (off == 0x125) {
            frn_prime_irq_stat1 &= (uint16_t)~(val & 3u);
        } else if (off == 0x107) {
            frn_prime_irq_mask0 = (uint16_t)(val & 3u);
        } else if (off == 0x127) {
            frn_prime_irq_mask1 = (uint16_t)(val & 3u);
        } else {
            frn_prime_irq_mem[off] = (uint8_t)val;
            return;
        }
        frn_p43_update_irq_bit();
    } else if (size == 4) {
        frn_prime_irq_mem[off] = (uint8_t)(val >> 24);
        frn_prime_irq_mem[off + 1] = (uint8_t)(val >> 16);
        frn_prime_irq_mem[off + 2] = (uint8_t)(val >> 8);
        frn_prime_irq_mem[off + 3] = (uint8_t)val;
    }
}
static const MemoryRegionOps frn_prime_irq_ops = {
    .read = frn_prime_irq_read,
    .write = frn_prime_irq_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * PRIME ASIC Vector 50 (irq_idx 0x1f, ICR34 0x462) interrupt sub-sources:
 * Derived from aeev_hw_irq_source_demux @ 0x104f94a0 (case 0x1f),
 * asic_irq_handlers.c (@ 0x104faf48, 0x104faf98, 0x104fafea), and
 * asic_irq_regs.c (@ 0x1045299e..0x10452a68):
 *   1. 0x400403f4 (R/W mask & 0xb802) / 0x400403f6 (W1C status & 0xb802)
 *   2. 0x40050008 (R/W mask & 0x8800) / 0x4005000a (W1C status & 0x8800)
 *   3. 0x4007000c (b15 enable, b7 pending W1C) / 0x4007000e (b7 start latches +0x0c b7;
 *      boot init @ 0x100f031c & 0x10439594 writes +0x0c=0, +0x0e=0x80, polls +0x0c & 0x80).
 * Optional diagnostic seed: FRN_PRIME_IRQ50=4004:<hex>[,4005:<hex>] seeds status bits.
 */
static uint16_t frn_p50_4004_mask, frn_p50_4004_stat;
static uint16_t frn_p50_4005_mask, frn_p50_4005_stat;
static uint16_t frn_p50_4007_ctl;
static uint8_t  frn_p50_4007_en, frn_p50_4007_st, frn_p50_4007_fired;
/* 0x4007000e bit7 START. Real Milbeaut M-4 silicon: a ONE-SHOT cold SDRAM init. The first START
 * latches +0x0c bit7 (fired). If bit7 is then W1C-cleared and START is written AGAIN, the one-shot
 * does NOT re-fire -- bit7 stays clear and a poll of +0x0c bit7 spins forever. Stock (0x100f0848)
 * deliberately LEAVES bit7 latched so its second init at 0x10439594 exits at once; Rev 7/8's B1
 * "fix" W1C-acked bit7 before handoff, re-armed the one-shot, and HUNG on physical silicon (proved
 * d360: "3 flashes and boots" only after Rev 9/10 dropped the W1C-ack). Under FRN_STRICT_SILICON we
 * model the one-shot so Rev 7/8 reproduces the hang RED and stock/Rev 9/10 pass GREEN. */
static void frn_p50_4007_start(void)
{
    if (frn_strict_silicon() && frn_p50_4007_fired && !frn_p50_4007_st) {
        static int b1r = 0;
        if (!b1r++) fprintf(stderr,
            "[STRICT B1-REARM] 0x4007000e START after +0x0c bit7 was W1C-cleared; the cold-init "
            "one-shot does NOT re-latch -> +0x0c bit7 poll hangs forever (pc~0x%08x). Real silicon "
            "requires bit7 stay latched across handoff to 0x10439594.\n", frn_cur_pc());
        /* do NOT re-latch bit7 -> reproduce the physical hang */
    } else {
        frn_p50_4007_st = 1;   /* first fire, still-latched, or non-strict: bit7 set */
    }
    frn_p50_4007_fired = 1;
}
static inline void frn_p50_update_irq_bit(void)
{
    k10d_dev_irq_set(K10D_DEV_IRQ_P50, k10d_prime_irq50());
}
static void frn_prime_irq50_seed(void)
{
    const char *s = getenv("FRN_PRIME_IRQ50");
    while (s && *s) {
        char *e = NULL;
        unsigned long blk = strtoul(s, &e, 16);
        if (e == s || *e != ':') {
            break;
        }
        unsigned long v = strtoul(e + 1, &e, 16);
        if (blk == 0x4004u) {
            frn_p50_4004_stat |= (uint16_t)(v & 0xb802u);
        } else if (blk == 0x4005u) {
            frn_p50_4005_stat |= (uint16_t)(v & 0x8800u);
        }
        s = (*e == ',') ? e + 1 : e;
    }
    frn_p50_update_irq_bit();
}
static uint64_t frn_p50_4004_read(void *opaque, hwaddr off, unsigned size)
{
    uint16_t w = (off < 2) ? (frn_p50_4004_mask & 0xb802u) : (frn_p50_4004_stat & 0xb802u);
    if (size == 2) {
        return w;
    }
    if (size == 1) {
        return (off & 1u) ? (w & 0xffu) : (w >> 8);
    }
    return ((uint64_t)(frn_p50_4004_mask & 0xb802u) << 16) | (frn_p50_4004_stat & 0xb802u);
}
static void frn_p50_4004_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (size == 2) {
        if (off == 0) {
            frn_p50_4004_mask = (uint16_t)(val & 0xb802u);
        } else if (off == 2) {
            frn_p50_4004_stat &= (uint16_t)~(val & 0xb802u);
        }
    } else if (size == 4 && off == 0) {
        frn_p50_4004_mask = (uint16_t)((val >> 16) & 0xb802u);
        frn_p50_4004_stat &= (uint16_t)~(val & 0xb802u);
    } else if (size == 1) {
        uint16_t b = (uint16_t)((off & 1u) ? (val & 0xffu) : ((val & 0xffu) << 8));
        uint16_t m = (uint16_t)((off & 1u) ? 0x00ffu : 0xff00u);
        if (off < 2) {
            frn_p50_4004_mask = (uint16_t)(((frn_p50_4004_mask & ~m) | b) & 0xb802u);
        } else {
            frn_p50_4004_stat &= (uint16_t)~(b & 0xb802u);
        }
    }
    frn_p50_update_irq_bit();
}
static const MemoryRegionOps frn_p50_4004_ops = {
    .read = frn_p50_4004_read,
    .write = frn_p50_4004_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint64_t frn_p50_4005_read(void *opaque, hwaddr off, unsigned size)
{
    uint16_t w = (off < 2) ? (frn_p50_4005_mask & 0x8800u) : (frn_p50_4005_stat & 0x8800u);
    if (size == 2) {
        return w;
    }
    if (size == 1) {
        return (off & 1u) ? (w & 0xffu) : (w >> 8);
    }
    return ((uint64_t)(frn_p50_4005_mask & 0x8800u) << 16) | (frn_p50_4005_stat & 0x8800u);
}
static void frn_p50_4005_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (size == 2) {
        if (off == 0) {
            frn_p50_4005_mask = (uint16_t)(val & 0x8800u);
        } else if (off == 2) {
            frn_p50_4005_stat &= (uint16_t)~(val & 0x8800u);
        }
    } else if (size == 4 && off == 0) {
        frn_p50_4005_mask = (uint16_t)((val >> 16) & 0x8800u);
        frn_p50_4005_stat &= (uint16_t)~(val & 0x8800u);
    } else if (size == 1) {
        uint16_t b = (uint16_t)((off & 1u) ? (val & 0xffu) : ((val & 0xffu) << 8));
        uint16_t m = (uint16_t)((off & 1u) ? 0x00ffu : 0xff00u);
        if (off < 2) {
            frn_p50_4005_mask = (uint16_t)(((frn_p50_4005_mask & ~m) | b) & 0x8800u);
        } else {
            frn_p50_4005_stat &= (uint16_t)~(b & 0x8800u);
        }
    }
    frn_p50_update_irq_bit();
}
static const MemoryRegionOps frn_p50_4005_ops = {
    .read = frn_p50_4005_read,
    .write = frn_p50_4005_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

static uint16_t frn_p50_4007_reg0c(void)
{
    return (uint16_t)((frn_p50_4007_en ? 0x8000u : 0u) | (frn_p50_4007_st ? 0x0080u : 0u));
}
static uint64_t frn_p50_4007_read(void *opaque, hwaddr off, unsigned size)
{
    uint16_t w = (off < 2) ? frn_p50_4007_reg0c() : frn_p50_4007_ctl;
    if (size == 2) {
        return w;
    }
    if (size == 1) {
        return (off & 1u) ? (w & 0xffu) : (w >> 8);
    }
    return ((uint64_t)frn_p50_4007_reg0c() << 16) | frn_p50_4007_ctl;
}
static void frn_p50_4007_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (size == 2) {
        if (off == 0) {
            frn_p50_4007_en = (val & 0x8000u) ? 1 : 0;
            if (val & 0x0080u) {
                frn_p50_4007_st = 0; /* W1C ack per asic_irq_4007_ack_pending @ 0x104529de */
            }
        } else if (off == 2) {
            frn_p50_4007_ctl = (uint16_t)val;
            if (val & 0x0080u) {
                frn_p50_4007_start();   /* one-shot cold-init latch (see frn_p50_4007_start) */
            }
        }
    } else if (size == 4 && off == 0) {
        frn_p50_4007_write(opaque, 0, val >> 16, 2);
        frn_p50_4007_write(opaque, 2, val & 0xffffu, 2);
    } else if (size == 1) {
        if (off == 0) {
            frn_p50_4007_en = (val & 0x80u) ? 1 : 0;
        } else if (off == 1 && (val & 0x80u)) {
            frn_p50_4007_st = 0;
        } else if (off == 2) {
            frn_p50_4007_ctl = (uint16_t)((frn_p50_4007_ctl & 0x00ffu) | ((val & 0xffu) << 8));
        } else if (off == 3) {
            frn_p50_4007_ctl = (uint16_t)((frn_p50_4007_ctl & 0xff00u) | (val & 0xffu));
            if (val & 0x80u) {
                frn_p50_4007_start();   /* one-shot cold-init latch (see frn_p50_4007_start) */
            }
        }
    }
    frn_p50_update_irq_bit();
}
static const MemoryRegionOps frn_p50_4007_ops = {
    .read = frn_p50_4007_read,
    .write = frn_p50_4007_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

int k10d_prime_irq50(void)
{
    return ((frn_p50_4004_mask & frn_p50_4004_stat & 0xb802u) != 0) ||
           ((frn_p50_4005_mask & frn_p50_4005_stat & 0x8800u) != 0) ||
           (frn_p50_4007_en && frn_p50_4007_st);
}

int k10d_csio_irq53(void)
{
    if (!k10d_host_sram6b) {
        return 0;
    }
    uint32_t pend = (~(uint32_t)ldl_be_p(k10d_host_sram6b + 0x0c)) &
                    (uint32_t)ldl_be_p(k10d_host_sram6b + 0x2c);
    if (!pend) {
        return 0;
    }
    if ((pend & 0x01000000u) && k10d_lcd_csio0_irq()) {
        return 1;
    }
    if (k10d_host_blk5c) {
        if ((pend & 0x02000000u) && ((lduw_be_p(k10d_host_blk5c + 0x4020) & 0x1800u) == 0x1800u)) {
            return 1;
        }
        if ((pend & 0x04000000u) && ((lduw_be_p(k10d_host_blk5c + 0x4040) & 0x1800u) == 0x1800u)) {
            return 1;
        }
    }
    return 0;
}

/* Thin write-through overlays for CSIO ch1 (0x5c004020) and ch2 (0x5c004040)
 * backed by k10d_host_blk5c so k10d_dev_irq_bits tracks all three CSIO channels. */
static uint64_t frn_csio12_read(void *opaque, hwaddr off, unsigned size)
{
    uintptr_t ch = (uintptr_t)opaque;
    hwaddr base = (ch == 1) ? 0x4020u : 0x4040u;
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        v = (v << 8) | k10d_host_blk5c[base + off + i];
    }
    return v;
}
static void frn_csio12_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    uintptr_t ch = (uintptr_t)opaque;
    hwaddr base = (ch == 1) ? 0x4020u : 0x4040u;
    for (unsigned i = 0; i < size; i++) {
        k10d_host_blk5c[base + off + size - 1 - i] = (uint8_t)(val >> (8 * i));
    }
    uint16_t ctrl = lduw_be_p(k10d_host_blk5c + base);
    uint32_t bit = (ch == 1) ? K10D_DEV_IRQ_CSIO1 : K10D_DEV_IRQ_CSIO2;
    k10d_dev_irq_set(bit, (ctrl & 0x1800u) == 0x1800u);
}
static const MemoryRegionOps frn_csio12_ops = {
    .read = frn_csio12_read,
    .write = frn_csio12_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/*
 * Boot-block recovery strap inputs, 0x50000106 / 0x50000107 (read by the boot block at
 * 0x100F08A8 / 0x100F08C4; the application reads 0x107 bit 6 as its mode-1 service-updater
 * selector, active low, and uses 0x106 for the control-CPU handshake). The boot-block SD recovery
 * loader needs 0x50000107 bit 6 LOW and 0x50000106 bit 3 HIGH. What drives them on the real
 * board is unknown. The whole port bank 0x50000100-0F is a byte store here (the application
 * uses it as GPIO ports); the two strap bits are only forced when FRN_STRAP_BITS or
 * FRN_RECOVERY_STRAPS is set, so normal boots behave as before.
 */
static uint8_t frn_port_mem[0x10];
static int frn_port_log(void) { static int on = -1; if (on < 0) on = getenv("FRN_LOG_PORTS") ? 1 : 0; return on; }
static uint64_t frn_strap_read(void *opaque, hwaddr off, unsigned size)
{
    /* [K12 strict] the 0x50000100-0F GPIO port bank is 8-bit-only on silicon (stock 1.31 does
     * zero 16/32-bit accesses). A wider access reads/writes adjacent ports' bytes -> wrong. */
    if (frn_strict_silicon() && size != 1) {
        static int k12r = 0;
        if (!k12r++) fprintf(stderr,
            "[STRICT K12] 0x%08x read as %u-bit; 0x50000100-0F is 8-bit-only GPIO pc~0x%08x\n",
            (unsigned)(0x50000100 + off), size * 8, frn_cur_pc());
    }
    /* FRN_STRAP_BITS="3" / "6" / "36" / "" : assert only the listed recovery/factory straps
     * (3 = 0x106 bit 3 HIGH, 6 = 0x107 bit 6 LOW); FRN_RECOVERY_STRAPS=1 is "36".
     * Default (unset): bit 6 reads HIGH (unstrapped real hardware, external pull-up, so normal
     * boots do not spuriously enter mode-1 KB421B update), while 0x106 bit 3 stays unforced so
     * the companion's P3.0 link drives it. */
    static int force3 = -1, s3, s6;
    if (force3 < 0) {
        const char *e = getenv("FRN_STRAP_BITS");
        if (!e && getenv("FRN_RECOVERY_STRAPS")) e = "36";
        force3 = e != NULL;
        s3 = e && strchr(e, '3') ? 1 : 0; s6 = e && strchr(e, '6') ? 1 : 0;
    }
    /* FRN_PORT9_IN="0xf0" / "0x10": drive port 9 (0x50000109) input pins bits 4-7
     * (DDR9 = 0x05 -> bits 4-7 are hardware board-revision strap inputs). */
    static int p9_in = -2;
    if (p9_in == -2) {
        const char *e = getenv("FRN_PORT9_IN");
        p9_in = e ? (int)(strtoul(e, NULL, 0) & 0xf0) : -1;
    }
    uint64_t v = 0;
    for (unsigned i = 0; i < size; i++) {
        unsigned a = (off + i) & 0xf;
        uint8_t b = frn_port_mem[a];
        if (force3 && a == 6) b = s3 ? (b | 0x08) : (b & ~0x08);
        if (a == 7) b = s6 ? (b & ~0x40) : (b | 0x40);
        if (p9_in >= 0 && a == 9) b = (b & 0x0f) | (uint8_t)p9_in;
        v = (v << 8) | b;
    }
    if (frn_port_log() || getenv("FRN_LOG_STRAPS"))
        fprintf(stderr, "[port] rd 0x%08x sz%u = 0x%0*x pc 0x%08x\n",
                (unsigned)(0x50000100 + off), size, size * 2, (unsigned)v, frn_cur_pc());
    return v;
}
/* The SD-card access LED is port 0x5000010E bit 0 (1 = lit): the update flasher blinks it forever once
 * the update is done (stock flasher ROM 0x10008512 borl #1 / 0x1000854a bandl #14, after drawing COMPLETE);
 * the boot-block recovery loader lights it before it runs its flasher. FRN_LED_LOG=1 logs every change. */
static unsigned k10d_led_ons;
unsigned k10d_sd_led_ons(void) { return k10d_led_ons; }
static void frn_strap_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    if (frn_strict_silicon() && size != 1) {   /* [K12] 0x50000100-0F is 8-bit-only GPIO */
        static int k12w = 0;
        if (!k12w++) fprintf(stderr,
            "[STRICT K12] 0x%08x write as %u-bit; 0x50000100-0F is 8-bit-only GPIO pc~0x%08x\n",
            (unsigned)(0x50000100 + off), size * 8, frn_cur_pc());
    }
    uint8_t led_was = frn_port_mem[0xe] & 1;
    uint8_t vcc_was = frn_port_mem[0xe] & 0x04;   /* [B2] 0x5000010e bit2 = SD VCC (active-high) */
    for (unsigned i = 0; i < size; i++)
        frn_port_mem[(off + i) & 0xf] = (val >> (8 * (size - 1 - i))) & 0xff;
    /* [B2 strict] SD VCC must stay off >= 15 ms (stock sdhc_ctrl_set_power(0) delay) before it is
     * re-enabled, so the card discharges -- otherwise a brownout glitch. Rev 5 cleanup drops VCC
     * then hw_boot_init re-raises pdr_e=4 ~<1 ms later; Rev 6 inserts 0x100f1c5e(20) = 20 ms. */
    uint8_t vcc = frn_port_mem[0xe] & 0x04;
    if (frn_strict_silicon() && vcc != vcc_was) {
        static int64_t vcc_off_ns = -1;
        if (!vcc) {                               /* 1->0: VCC turned off, start the discharge clock */
            vcc_off_ns = frn_clock_ns();
        } else if (vcc_off_ns >= 0) {             /* 0->1: VCC re-enabled */
            int64_t dt = frn_clock_ns() - vcc_off_ns;
            if (dt < 15000000LL) {
                static int b2 = 0;
                if (!b2++) fprintf(stderr,
                    "[STRICT B2] 0x5000010e SD VCC re-enabled %lld ns (< 15 ms) after disable "
                    "pc~0x%08x -> brownout glitch (needs >= 15 ms discharge)\n",
                    (long long)dt, frn_cur_pc());
            }
            vcc_off_ns = -1;
        }
    }
    uint8_t led = frn_port_mem[0xe] & 1;
    if (led != led_was) {
        if (led) k10d_led_ons++;
        if (getenv("FRN_LED_LOG"))
            fprintf(stderr, "[led] SD access LED %s (#%u) pc 0x%08x\n", led ? "on" : "off", k10d_led_ons, frn_cur_pc());
    }
    if (frn_port_log())
        fprintf(stderr, "[port] wr 0x%08x sz%u = 0x%0*x pc 0x%08x\n",
                (unsigned)(0x50000100 + off), size, size * 2, (unsigned)val, frn_cur_pc());
}
static const MemoryRegionOps frn_strap_ops = {
    .read = frn_strap_read,
    .write = frn_strap_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* K10D memory map (from fremu.py / RE) */
#define K10D_ROM_BASE   0x10000000
#define K10D_ROM_SIZE   0x01000000      /* 16 MiB window (firmware ~8.4 MiB) */
#define K10D_SDRAM_BASE 0x80000000
#define K10D_SDRAM_SIZE 0x10000000      /* 256 MiB: firmware writes task stacks/TCB
                                         * pointers up to ~0x8fffffff (kernel init
                                         * pc 0x1000e858/e876); 64 MiB dropped them
                                         * -> corrupt kernel structs -> reloop (d308) */
#define K10D_WRAM_BASE  0x6a000000
#define K10D_WRAM_SIZE  0x00100000      /* 1 MiB work RAM */
#define K10D_ENTRY      0x10008000
#define K10D_SP         0x8003F000

/* Framebuffer dump: FRN_FB_DUMP=/tmp/screen.ppm dumps the SDRAM framebuffer
 * region to a PPM file every 5 seconds. The framebuffer is at
 * K10D_SDRAM_BASE + offset, where offset is determined by the OSDC config.
 * For now, we dump the first 640x480 region of SDRAM as RGB24. */
static void frn_fb_dump_timer(void *opaque)
{
    static int dump_count = 0;
    const char *path = getenv("FRN_FB_DUMP");
    if (!path) return;
    
    dump_count++;
    char filename[256];
    snprintf(filename, sizeof(filename), "%s.%d", path, dump_count);
    
    /* Framebuffer params: 640x480 RGB24 (assumed from OSDC config) */
    int width = 640, height = 480;
    size_t fb_size = width * height * 3;
    
    /* Read from SDRAM at the framebuffer location.
     * The OSDC config suggests the framebuffer is in the 0x80008000 range
     * (per prior analysis: dense, structured UI data).
     * Use address_space_read to read from the physical address. */
    uint8_t *fb = g_malloc(fb_size);
    
    /* Framebuffer physical address: 0x80008000 (SDRAM) */
    hwaddr fb_phys = 0x80008000;
    AddressSpace *as = &address_space_memory;
    MemTxResult result = address_space_read(as, fb_phys, MEMTXATTRS_UNSPECIFIED, fb, fb_size);
    if (result == MEMTX_OK) {
        fprintf(stderr, "[frn-fb] read framebuffer from 0x%lx (%zu bytes)\n", 
                (unsigned long)fb_phys, fb_size);
    } else {
        fprintf(stderr, "[frn-fb] ERROR: address_space_read failed at 0x%lx\n", 
                (unsigned long)fb_phys);
        /* Fill with test pattern as fallback */
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                fb[(y * width + x) * 3 + 0] = x & 0xff;     /* R */
                fb[(y * width + x) * 3 + 1] = y & 0xff;     /* G */
                fb[(y * width + x) * 3 + 2] = (x ^ y) & 0xff; /* B */
            }
        }
    }
    
    FILE *f = fopen(filename, "wb");
    if (f) {
        fprintf(f, "P6\n%d %d\n255\n", width, height);
        fwrite(fb, 1, fb_size, f);
        fclose(f);
        fprintf(stderr, "[frn-fb] dumped framebuffer to %s (%dx%d)\n", filename, width, height);
    }
    g_free(fb);
}

static void k10d_init(MachineState *machine)
{
    MemoryRegion *sysmem = get_system_memory();
    MemoryRegion *rom = g_new(MemoryRegion, 1);
    MemoryRegion *sdram = g_new(MemoryRegion, 1);
    MemoryRegion *wram = g_new(MemoryRegion, 1);
    FRNCPU *cpu;
    int sz;

    k10d_sound_init();

    cpu = FRN_CPU(cpu_create(machine->cpu_type));

    /* Background default-MMIO over the whole 32-bit space (low priority). */
    MemoryRegion *bg = g_new(MemoryRegion, 1);
    memory_region_init_io(bg, NULL, &frn_bg_ops, NULL, "frn.mmio-default",
                          0x100000000ULL);
    memory_region_add_subregion_overlap(sysmem, 0, bg, -1);

    /* Low memory [0, 0x01000000): fremu treats this as RAM (control regs like
     * DICR 0x44, timer 0x48-0x4F, ICR table 0x440.. live here and must persist
     * across writes). Timer/DICR hardware side-effects are layered in the
     * interpreter helper. */
    MemoryRegion *lowram = g_new(MemoryRegion, 1);
    memory_region_init_ram(lowram, NULL, "k10d.lowram", 0x01000000, &error_fatal);
    memory_region_add_subregion(sysmem, 0, lowram);

    /* 0x67000000 SD host controller (SDHCI layout): present state from frn_sd_present_bits. */
    k10d_sd_eject_active = getenv("FRN_SD_EJECT_MS") ? 1 : 0;
    if (getenv("FRN_CLOCK_SET")) {
        fprintf(stderr, "[k10d] warning: FRN_CLOCK_SET is deprecated and ignored "
                "(0x40090000 is the PRIME RAW PEF codec; use FRN_RTC_TIME for the Ricoh R2025S RTC)\n");
    }
    frn_p67[0x24] = 0x01; frn_p67[0x25] = frn_sd_present_bits();
    frn_p67[0x26] = 0x0f; frn_p67[0x27] = 0x00;
    frn_p67[0x2d] |= 0x02;
    MemoryRegion *p67 = g_new(MemoryRegion, 1);
    memory_region_init_io(p67, NULL, &frn_p67_ops, NULL, "frn.sdhc", 0x1000);
    memory_region_add_subregion(sysmem, 0x67000000, p67);

    /* PRIME RAW Lossless Huffman (PEF) codec idle register block at 0x40090000 (active path in k10d_capture.c). */
    MemoryRegion *rawhuff = g_new(MemoryRegion, 1);
    memory_region_init_io(rawhuff, NULL, &frn_rawhuff_ops, NULL, "frn.rawhuff", 0x40);
    memory_region_add_subregion_overlap(sysmem, 0x40090000, rawhuff, 1);

    /* 0x401c0000 PRIME system/ASIC IRQ status (+0x104/+0x124 W1C) & mask (+0x106/+0x126 R/W). */
    frn_prime_irq43_seed();
    MemoryRegion *prime_irq = g_new(MemoryRegion, 1);
    memory_region_init_io(prime_irq, NULL, &frn_prime_irq_ops, NULL, "frn.prime_irq", 0x200);
    memory_region_add_subregion_overlap(sysmem, 0x401c0000, prime_irq, 1);

    /* PRIME Vector 50 sub-sources: 0x400403f4/f6, 0x40050008/0a, 0x4007000c/0e */
    frn_prime_irq50_seed();
    MemoryRegion *p50_4004 = g_new(MemoryRegion, 1);
    memory_region_init_io(p50_4004, NULL, &frn_p50_4004_ops, NULL, "frn.prime50.4004", 4);
    memory_region_add_subregion_overlap(sysmem, 0x400403f4, p50_4004, 1);
    MemoryRegion *p50_4005 = g_new(MemoryRegion, 1);
    memory_region_init_io(p50_4005, NULL, &frn_p50_4005_ops, NULL, "frn.prime50.4005", 4);
    memory_region_add_subregion_overlap(sysmem, 0x40050008, p50_4005, 1);
    MemoryRegion *p50_4007 = g_new(MemoryRegion, 1);
    memory_region_init_io(p50_4007, NULL, &frn_p50_4007_ops, NULL, "frn.prime50.4007", 4);
    memory_region_add_subregion_overlap(sysmem, 0x4007000c, p50_4007, 1);

    /* ROM window. The low 8 MiB is the main flash chip, an AMD-command-set 64 Mbit dual-boot part (8 x 8 KiB,
     * 126 x 64 KiB, 8 x 8 KiB; 16-bit big-endian bus; unlock 0x555/0x2AA). Its CFI boot-sector
     * flag (0x4F) reads 1: the flashers (boot block 0x100F07DC, main 0x10008154) query it and
     * only then split the top 64 KiB into 8 KiB sectors. The upper 8 MiB (0x10800000, the
     * companion-CPU image) is RAM. Erase/program time runs on the instruction time base
     * (frn_clock_ns), like the reload timers, so a run is deterministic. */
    {
        DeviceState *fl = qdev_new(TYPE_PFLASH_CFI02);
        qdev_prop_set_uint32(fl, "num-blocks0", 8);
        qdev_prop_set_uint32(fl, "sector-length0", 0x2000);
        qdev_prop_set_uint32(fl, "num-blocks1", 126);
        qdev_prop_set_uint32(fl, "sector-length1", 0x10000);
        qdev_prop_set_uint32(fl, "num-blocks2", 8);
        qdev_prop_set_uint32(fl, "sector-length2", 0x2000);
        qdev_prop_set_uint8(fl, "width", 2);
        qdev_prop_set_uint8(fl, "mappings", 1);
        qdev_prop_set_uint8(fl, "big-endian", 1);
        /* the update driver reads the ID and CFI (0x90, then 0x98) and sends ONE reset before erasing:
         * on this chip that reset returns to read array (with the datasheet's "back to autoselect"
         * the erase's first unlock cycle is swallowed and the sector is never erased) */
        qdev_prop_set_bit(fl, "cfi-reset-to-array", true);
        qdev_prop_set_uint16(fl, "id0", 0x0004);      /* Fujitsu */
        qdev_prop_set_uint16(fl, "id1", 0x227e);
        qdev_prop_set_uint16(fl, "id2", 0x2202);
        qdev_prop_set_uint16(fl, "id3", 0x2201);
        qdev_prop_set_uint16(fl, "unlock-addr0", 0x555);
        qdev_prop_set_uint16(fl, "unlock-addr1", 0x2aa);
        qdev_prop_set_uint8(fl, "boot-flag", 1);
        qdev_prop_set_string(fl, "name", "k10d.flash");
        sysbus_realize_and_unref(SYS_BUS_DEVICE(fl), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(fl), 0, K10D_ROM_BASE);
        k10d_flash_mr = sysbus_mmio_get_region(SYS_BUS_DEVICE(fl), 0);
        pflash_cfi02_set_clock(PFLASH_CFI02(fl), frn_clock_ns);
        memory_region_init_ram(rom, NULL, "k10d.rom.hi", K10D_ROM_SIZE / 2, &error_fatal);
        memory_region_add_subregion(sysmem, K10D_ROM_BASE + K10D_ROM_SIZE / 2, rom);
    }

    { const char *ss = getenv("FRN_SDRAM_SIZE");
      if (ss) { uint32_t v = (uint32_t)strtoul(ss, NULL, 0);
          if (v >= 0x00100000u && v <= K10D_SDRAM_SIZE && (v & (v - 1)) == 0) k10d_sdram_size = v;
          else fprintf(stderr, "[sdram] FRN_SDRAM_SIZE=0x%x invalid (need power-of-2 <= 0x%x); keeping 0x%x\n",
                       v, (unsigned)K10D_SDRAM_SIZE, k10d_sdram_size); } }
    memory_region_init_ram(sdram, NULL, "k10d.sdram", k10d_sdram_size, &error_fatal);
    memory_region_add_subregion(sysmem, K10D_SDRAM_BASE, sdram);
    /* Model the SDRAM-controller address aliasing: the 256 MiB CPU window above the real size wraps
     * back into [base, base+size) (one alias per wrap copy). On default 256 MiB this loop is a no-op. */
    for (uint32_t off = k10d_sdram_size; off < K10D_SDRAM_SIZE; off += k10d_sdram_size) {
        MemoryRegion *al = g_new(MemoryRegion, 1);
        memory_region_init_alias(al, NULL, "k10d.sdram.alias", sdram, 0, k10d_sdram_size);
        memory_region_add_subregion(sysmem, K10D_SDRAM_BASE + off, al);
        if (k10d_sdram_size != K10D_SDRAM_SIZE)
            fprintf(stderr, "[sdram] %u MiB backed; 0x%08x aliases to 0x%08x (FRN_SDRAM_SIZE)\n",
                    k10d_sdram_size >> 20, (unsigned)(K10D_SDRAM_BASE + off), (unsigned)K10D_SDRAM_BASE);
    }

    memory_region_init_ram(wram, NULL, "k10d.wram", K10D_WRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, K10D_WRAM_BASE, wram);

    /* State/SRAM banks the firmware WRITES during app-main init and the peripheral
     * ISR handlers READ back (d308). Previously unmapped -> writes dropped, reads 0,
     * so every handler status-gate failed and no task ever woke. 0x6b000000 is a 2nd
     * SRAM bank adjacent to WRAM (written @app-main 0x10439558..); 0x5c000000 is a
     * display/peripheral state block (written @0x1043ec6e/0x10440488). Back them as
     * RAM so the firmware's own writes persist and the handlers read real state. */
    MemoryRegion *sram6b = g_new(MemoryRegion, 1);
    memory_region_init_ram(sram6b, NULL, "k10d.sram6b", 0x00100000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x6b000000, sram6b);
    k10d_host_sram6b = memory_region_get_ram_ptr(sram6b);
    MemoryRegion *blk5c = g_new(MemoryRegion, 1);
    memory_region_init_ram(blk5c, NULL, "k10d.blk5c", 0x00100000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x5c000000, blk5c);
    k10d_host_blk5c = memory_region_get_ram_ptr(blk5c);
    {
        MemoryRegion *csio1 = g_new(MemoryRegion, 1);
        memory_region_init_io(csio1, NULL, &frn_csio12_ops, (void *)(uintptr_t)1, "frn.csio1", 8);
        memory_region_add_subregion_overlap(sysmem, 0x5c004020, csio1, 1);
        MemoryRegion *csio2 = g_new(MemoryRegion, 1);
        memory_region_init_io(csio2, NULL, &frn_csio12_ops, (void *)(uintptr_t)2, "frn.csio2", 8);
        memory_region_add_subregion_overlap(sysmem, 0x5c004040, csio2, 1);
    }
    frn_i2c_rtc_init(sysmem, 0x5c005000);
    /* 0x5c002000-0x5c00203f is a bank of four reload timers (firmware timer class,
     * vtable 0x105a05a0), not OSDC status. Their behavior is modeled in
     * target/frn/op_helper.c (frn_tmr_*); here they are plain RAM in blk5c. */
    /* More dark regions the firmware uses (found via FRN_LOG_UNMAPPED, d308):
     * 0x50000000 written first in app-main (0x10439428, 3-channel controller);
     * 0x66000000 / 0x68000000 read by 0x1044b/0x104ab code. Back as RAM. */
    MemoryRegion *blk50 = g_new(MemoryRegion, 1);
    memory_region_init_ram(blk50, NULL, "k10d.blk50", 0x00100000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x50000000, blk50);
    MemoryRegion *strap = g_new(MemoryRegion, 1);
    memory_region_init_io(strap, NULL, &frn_strap_ops, NULL, "frn.ports", 0x10);
    memory_region_add_subregion_overlap(sysmem, 0x50000100, strap, 1);
    MemoryRegion *blk66 = g_new(MemoryRegion, 1);
    memory_region_init_ram(blk66, NULL, "k10d.blk66", 0x00100000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x66000000, blk66);
    MemoryRegion *p66 = g_new(MemoryRegion, 1);
    memory_region_init_io(p66, NULL, &frn_p66_ops, NULL, "frn.sdhc0", 0x1000);
    memory_region_add_subregion_overlap(sysmem, 0x66000000, p66, 1);
    MemoryRegion *blk68 = g_new(MemoryRegion, 1);
    memory_region_init_ram(blk68, NULL, "k10d.blk68", 0x00100000, &error_fatal);
    memory_region_add_subregion(sysmem, 0x68000000, blk68);
    k10d_usb_init(sysmem);

    /* OSDC (on-screen display controller) register file at 0x40000000 (d309).
     * Plane-base regs 0x40000000/0x40004000/0x40008000, control+palette ~0x40040000.
     * Previously these READ as 0xffffffff (frn_bg_read fallthrough), so the firmware's
     * display-config read-modify-write operated on garbage. Back the CONFIG sub-range
     * 0x40000000..0x40070000 (plane bases 0x40000000/4000/8000, control+palette
     * ~0x40040000) as RAM so reads return written values. Deliberately stop at
     * 0x40070000: the status register 0x4007000c is POLLED by app-main (pc 0x10439600)
     * and must read "ready" — leaving 0x40070000+ to fall through to the 0xffffffff
     * background keeps that poll passing (readback-0 there regresses app-main into an
     * infinite spin). Priority 0 sits below the 0x40090000 watch-counter overlay. */
    MemoryRegion *osdc = g_new(MemoryRegion, 1);
    /* 0x00060000 (NOT 0x70000): stop before the 0x40060000 key/GPIO port so it is
     * NOT shadowed by this RAM (RAM regions take a direct TLB path that bypasses the
     * keyport overlay). 0x40060000+ then falls to frn_bg_read (all-ones idle + keypulse). */
    memory_region_init_ram(osdc, NULL, "k10d.osdc", 0x00060000, &error_fatal);
    memory_region_add_subregion_overlap(sysmem, 0x40000000, osdc, 0);
    k10d_lcd_init(sysmem);

    /* Key/GPIO port device at 0x40060000: persists the key driver's RMW accumulator
     * (frn_bg drops writes, which breaks key detection) + honors FRN_KEYPULSE. OSDC
     * above is sized to 0x60000 so it does not overlap this. */
    MemoryRegion *keyport = g_new(MemoryRegion, 1);
    memory_region_init_io(keyport, NULL, &frn_key_ops, NULL, "frn.keyport", 0x40);
    memory_region_add_subregion_overlap(sysmem, 0x40060000, keyport, 1);

    if (!machine->firmware) {
        error_report("k10d: supply the firmware with -bios FWDC162B.BIN");
        exit(1);
    }
    {
        /* straight into the chip's storage: a bus write would be a flash command */
        gchar *img = NULL; gsize len = 0;
        if (!g_file_get_contents(machine->firmware, &img, &len, NULL)) {
            sz = -1;
        } else {
            gsize lo = MIN(len, (gsize)K10D_ROM_SIZE / 2);
            memcpy(memory_region_get_ram_ptr(k10d_flash_mr), img, lo);
            if (len > lo) {
                memcpy(memory_region_get_ram_ptr(rom), img + lo,
                       MIN(len - lo, (gsize)K10D_ROM_SIZE / 2));
            }
            sz = len;
            /* the companion MCU as a second FR CPU, its program from this image (FRN_COMPANION=0: off) */
            k10d_companion_init(machine->cpu_type, (const uint8_t *)img, len, 0x00800000u);
            g_free(img);
        }
    }
    if (sz < 0) {
        error_report("k10d: could not load firmware '%s'", machine->firmware);
        exit(1);
    }

    /* Rear display window + buttons (-display gtk/sdl/vnc; inert with -display none). */
    k10d_display_init();

    /* Host pointers for the interpreter's fast paths (target/frn/op_helper.c): plain RAM
     * regions with no device overlays inside them. */
    k10d_host_lowram = memory_region_get_ram_ptr(lowram);
    k10d_host_rom = memory_region_get_ram_ptr(k10d_flash_mr);
    k10d_host_rom_hi = memory_region_get_ram_ptr(rom);
    k10d_flash_orig = g_memdup2(k10d_host_rom, K10D_FLASH_SIZE);
    if (getenv("FRN_FLASH_SAVE")) atexit(k10d_flash_save);
    k10d_host_sdram = memory_region_get_ram_ptr(sdram);
    k10d_host_wram = memory_region_get_ram_ptr(wram);
    /* [Wave 4] FRN_SDRAM_POISON=<pat>: cold-boot poison. Real SDRAM is RANDOM at power-on, so
     * firmware MUST zero its own .bss and must not rely on QEMU's zero-fill. Filling the 256 MiB
     * SDRAM with a non-zero pattern catches any uninitialized .bss/global/stack read (e.g. an
     * early-boot hook or stripped-stub log reading ___custom_bss before k10d_libc_shim zeroes it).
     * =1 -> 0xA5A5A5A5; =<hex> -> that 32-bit pattern. Opt-in; default off = zero-filled as before. */
    { const char *pe = getenv("FRN_SDRAM_POISON");
      if (pe && pe[0] && pe[0] != '0') {
          uint32_t pat = (uint32_t)strtoul(pe, NULL, 0);
          if (pat == 0 || pat == 1) pat = 0xA5A5A5A5u;
          uint32_t *sp = (uint32_t *)k10d_host_sdram;
          for (size_t i = 0; i < (size_t)k10d_sdram_size / 4; i++) sp[i] = pat;
          fprintf(stderr, "[poison] SDRAM 0x%08x..+0x%x filled 0x%08x (FRN_SDRAM_POISON)\n",
                  (unsigned)K10D_SDRAM_BASE, (unsigned)k10d_sdram_size, pat);
      } }

    /* FRN_ENTRY=hex: start elsewhere, e.g. 0x100F0000 = the boot block (reset path). */
    cpu->env.pc = getenv("FRN_ENTRY") ? (uint32_t)strtoul(getenv("FRN_ENTRY"), NULL, 16)
                                      : K10D_ENTRY;
    cpu->env.regs[15] = K10D_SP;
    /* the main CPU runs the built-in main-board model; its handlers live in the ROM window */
    cpu->env.board_main = true;
    cpu->env.board = &k10d_board;
    /* the interpreter's direct memory, tried in this order: SDRAM (aliased above the backed size), the
     * flash (direct only in read-array mode), the plain upper ROM, work RAM; and the on-chip registers */
    const FrnMemWindow win[] = {
        { K10D_SDRAM_BASE, K10D_SDRAM_SIZE, k10d_sdram_size, k10d_host_sdram, NULL, 0, k10d_host_sdram },
        { K10D_ROM_BASE, K10D_FLASH_SIZE, K10D_FLASH_SIZE, k10d_host_rom, k10d_flash_mr, FRN_WIN_FLASH16, NULL },
        { K10D_ROM_BASE + K10D_FLASH_SIZE, K10D_ROM_SIZE / 2, K10D_ROM_SIZE / 2, k10d_host_rom_hi, NULL, 0, NULL },
        { K10D_WRAM_BASE, K10D_WRAM_SIZE, K10D_WRAM_SIZE, k10d_host_wram, NULL, 0, k10d_host_wram },
    };
    frn_set_windows(&cpu->env, win, ARRAY_SIZE(win));
    frn_set_rtos_taskvar(0x6a003758u, 0);   /* stock firmware: the RTOS current-task variable (halfword; 0 = idle) */
    cpu->env.onchip_host = k10d_host_lowram;
    cpu->env.onchip_size = 0x01000000u;
    cpu->env.code_lo = K10D_ROM_BASE;
    cpu->env.code_hi = K10D_ROM_BASE + K10D_ROM_SIZE;
    
    /* Framebuffer dump timer: FRN_FB_DUMP=/tmp/screen.ppm */
    if (getenv("FRN_FB_DUMP")) {
        QEMUTimer *fb_timer = timer_new_ns(QEMU_CLOCK_REALTIME, frn_fb_dump_timer, NULL);
        timer_mod(fb_timer, qemu_clock_get_ns(QEMU_CLOCK_REALTIME) + 5000000000LL); /* 5 seconds */
    }
}

static void k10d_machine_init(MachineClass *mc)
{
    mc->desc = "Pentax K10D (Fujitsu MB91683 / FR60Lite)";
    mc->init = k10d_init;
    mc->default_cpu_type = TYPE_FRN_CPU;
    mc->default_ram_size = K10D_SDRAM_SIZE;
    mc->no_parallel = 1;
    mc->no_floppy = 1;
    mc->no_cdrom = 1;
}

DEFINE_MACHINE("k10d", k10d_machine_init)
