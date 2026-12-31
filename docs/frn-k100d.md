# qemu-frn: running the Pentax K100D firmware (`-machine k100d`)

How to run and test the stock Pentax K100D v1.02 firmware (`FWDC156B.BIN`) on the `k100d`
machine. Shared CPU-side tracing and `FRN_INPUT` syntax are documented in
`docs/frn-k10d-debugging.md`.

## Requirements

- **Firmware image**: the `0x440000`-byte stock K100D v1.02 update image (`FWDC156B.BIN`), which
  contains the 4 MiB main FR firmware followed by the 256 KiB companion FR60 MCU flash at offset
  `0x400000`. Pass it with `-bios FWDC156B.BIN`.
- **Companion MCU**: enabled by default on `-machine k100d` (`FRN_COMPANION=0` disables it).
- **Card tools** (for SD card creation and the check script): `sfdisk` and `mtools` (`mformat`,
  `mdir`, `mcopy`).

## Quick start

Prepare a 32 MiB FAT16 SD card image (single partition at sector 63):

```bash
truncate -s 32M card.img
printf 'start=63, type=6\n' | sfdisk -q card.img
mformat -i card.img@@32256 -N 4b313030 -v K100D ::
```

Run interactively (rear 2.5" LCD, top status LCD, viewfinder strip with 11-point AF indicators,
shutter/mirror/beeper audio):

```bash
FRN_SD=card.img build/qemu-system-frn -machine k100d -bios FWDC156B.BIN -display sdl
```

On first boot the firmware shows **Initial Settings** (press `Enter` for OK), then **Date Adjust**
(press `Enter` again) before entering shooting mode. To extract captured photos from the card:

```bash
mdir  -i card.img@@32256 ::/DCIM/100PENTX/
mcopy -i card.img@@32256 ::/DCIM/100PENTX/IMGP0001.JPG .
```

Run headlessly with scripted input and frame capture:

```bash
FRN_SD=card.img FRN_FRAMES=/tmp/k100d_frames FRN_UART_OFF=1 FRN_MAXINSN=300000000 \
  FRN_INPUT='pc=0x101fdad2:key=ok;insns=50000000:key=ok;insns=150000000:key=m' \
  build/qemu-system-frn -machine k100d -bios FWDC156B.BIN -display none -audiodev none,id=n
```

## Controls and key bindings

Keys work in both interactive SDL mode and `FRN_INPUT` (`key=`, `down=`, `up=`).

### Momentary buttons

| Key(s) | Camera control |
|---|---|
| `ok`, `ret`, `kp_enter` | OK |
| `s`, `sws` | Shutter half-press (metering / AF) |
| `spc`, `swr` | Shutter full-press (release) |
| `e`, `ael` | AE-L |
| `w`, `prv` | Preview lever (spring-return) |
| `i`, `info` | INFO |
| `d`, `v`, `disp` | Playback |
| `backspace`, `delete`, `erase` | Delete |
| `m`, `esc`, `menu` | MENU |
| `up`, `down`, `left`, `right` | 4-way pad |
| `z`, `xv`, `av` | Av / exposure compensation (`+/-`) |
| `f`, `fn`, `func` | Fn |
| `popup` | Flash pop-up button (solenoid) |

### Dials and flash head

| Key(s) | Camera control |
|---|---|
| `comma` / `dot` | Rear e-dial CCW / CW |
| `pgup` / `pgdn` | Mode dial step |
| `u`, `flpop` | Pop up built-in flash (press again to close) |
| `flclose` | Close built-in flash head |
| `p` | Power off |

### Latching body switches

These toggle on key-down and hold their position until pressed again, matching the physical slide
switches on the body:

| Key(s) | Switch | Boot state | Indicator |
|---|---|---|---|
| `x`, `is`, `sr` | Shake Reduction | OFF | Viewfinder `SR` icon (on half-press) |
| `a`, `af`, `afmd`, `mf` | Focus mode (`AF` / `MF`) | `MF` | Top LCD `MF` / `AF.C` |
| `c`, `carddoor` | SD card door | Closed | — |

Raw 9-byte companion switch records can also be initialised with `FRN_KEYREC_INIT=byte:val,...` or
patched mid-run via `FRN_INPUT` action `rec<byte>_<mask>_<val>`.

## Feeding real sensor raw frames (`FRN_SRAW`)

By default, captures use a built-in synthetic Bayer test scene. Set `FRN_SRAW=<file>` to feed a
real Bayer frame into both JPEG and RAW (PEF) capture:

- **Native K100D 6 MP**: `3040x2024`
- **K10D 10 MP**: `3936x2624` (resampled from the active `3896x2616` area preserving RGGB Bayer
  phase, so the same raw files feed both `-machine k10d` and `-machine k100d`)
- **Pixel packing**: 16-bit little-endian (`w * h * 2` bytes; the bit depth is detected once per
  file from its maximum: 14-bit data is shifted right by 2, 16-bit by 4) or 12-bit big-endian packed (`(w * 3 / 2) * h` bytes)

## USB 2.0 Mass Storage (`FRN_USB_SOCK`)

The K100D USB device controller (`0x73000000`) shares the opt-in `FRN_USB_SOCK=<unix_socket_path>`
transport with `-machine k10d`. To exercise USB enumeration, SCSI `READ(10)`, and `WRITE(10)`
round-trips against a card image:

```bash
python3 scripts/frn_usb_msc_test.py \
  --qemu build/qemu-system-frn --machine k100d --fw FWDC156B.BIN --card card.img
```

Pass `--hotplug` to verify booting to Initial Settings before attaching the USB host socket.

## Regression check

`scripts/frn_parity.sh` covers the K10D; `scripts/frn_k100d_check.sh` is the K100D regression
check. It builds fresh deterministic 32 MiB cards and verifies four scenarios (`setup`, `menu`,
`playback` screen hashes, and `shot` `IMGP0001.JPG` SHA-256):

```bash
scripts/frn_k100d_check.sh build/qemu-system-frn FWDC156B.BIN
```

Use `--record` to print the four expected values after reviewing an intended change.

## Useful environment variables

| Variable | Meaning |
|---|---|
| `FRN_SD=file` | Standard-capacity SD card image (sets card-present unless `FRN_CARD_SLOT=0`) |
| `FRN_SRAW=file` | External Bayer raw sensor input (`3040x2024` or `3936x2624`, u16 LE or 12-bit BE) |
| `FRN_USB_SOCK=path` | Enable USB 2.0 MSC over a UNIX stream socket |
| `FRN_FRAMES=dir` | Save composed rear-LCD `frame_NNNN.ppm` and `frames.txt` hashes |
| `FRN_SOUND_WAV=file` | Record shutter, mirror motor, and beeper audio at emulated time (mono 16-bit WAV) |
| `FRN_SOUND_LOG=1` | Log sound events with emulated timestamps |
| `FRN_LCDLOG=1` | Log top-LCD and viewfinder segment RAM writes |
| `FRN_LCD_LOG=1` | Log every write to the rear display controller block (`0x50060000..0x5006ffff`) and each fill-engine job |
| `FRN_CAP_LOG=1` | Log CCD, ISP, JPEG codec, and 2D DMA activity |
| `FRN_LINK_LOG=1` | Log main-to-companion CPUCOM exchanges |
| `FRN_LOG_UNMAPPED=1` | Log each unmodelled bus address once |
| `FRN_COMPANION=0` | Disable the companion FR60 MCU |
| `FRN_K100D_BODY=minimal` | Run without the K100D companion board model |
| `FRN_SDRAM_SIZE=bytes` | Override SDRAM size (default 64 MiB; power of two up to the 256 MiB window) |

## Current emulation notes

- **Lens & AF**: the body answers lens queries with the companion ROM's built-in 50 mm KAF
  reference packet (`0xe022a..0xe027a`), and SAFOX VIII phase-detect AF receives a synthetic
  in-focus bar target.
- **Highlight warning**: when *Bright Portion* is enabled in Playback Display Method, pixels above
  the `0x50060088` high threshold blink red (a visible placeholder; the K100D manual documents
  blinking without specifying a fill colour, and shadow-warning appearance is not modelled).
