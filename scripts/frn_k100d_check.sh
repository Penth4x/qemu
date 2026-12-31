#!/bin/sh
# frn_k100d_check.sh <qemu-system-frn> <FWDC156B.BIN> [--record]
#
# K100D regression check (the parity gate, frn_parity.sh, covers only the K10D). Runs the stock K100D v1.02
# firmware through four scripted scenarios on a freshly made, deterministic card image and compares:
#   setup     boot -> Initial Settings -> OK -> Date Adjust        (FRN_FRAMES screen hashes)
#   menu      ... -> shooting mode -> MENU -> Rec. Mode menu       (last screen hash)
#   playback  ... -> shooting mode -> DISP -> "No image"           (last screen hash)
#   shot      ... -> shooting mode -> half press + release         (SHA-256 of the JPEG written to the card)
# Exit 0 when every value matches the expected ones below; --record prints the values instead, for updating
# them after an intended change (review the new screens / photo first, as with the parity reference).
# Needs mtools and sfdisk. Scratch files go under $TMPDIR (default /var/tmp).
set -u
QEMU=${1:?usage: $0 <qemu-system-frn> <FWDC156B.BIN> [--record]}
FW=${2:?usage: $0 <qemu-system-frn> <FWDC156B.BIN> [--record]}
RECORD=${3:-}

EXP_SETUP="db4bea8d7c8d7145 d3bf09f5ab03d3aa"
EXP_MENU="c6122cdb0342cf3f"
EXP_PLAYBACK="c0c157fb9372724d"
EXP_SHOT="d494f6ea67b2e6c8"

W=$(mktemp -d "${TMPDIR:-/var/tmp}/frn_k100d.XXXXXX") || exit 2
trap 'rm -rf "$W"' EXIT

# 32 MiB card: one FAT16 partition at sector 63, fixed volume serial, nothing on it (the camera makes DCIM)
mkcard() {
    truncate -s 32M "$1"
    printf 'start=63, type=6\n' | sfdisk -q "$1" >/dev/null 2>&1 || { echo "sfdisk failed" >&2; exit 2; }
    mformat -i "$1@@32256" -N 4b313030 -v K100D :: || { echo "mformat failed" >&2; exit 2; }
}

SETUP_KEYS="pc=0x101fdad2:key=ok;insns=50000000:key=ok"
run() {   # name, input script, max instructions
    mkcard "$W/$1.img"
    FRN_FRAMES="$W/$1" FRN_SD="$W/$1.img" FRN_INPUT="$2" FRN_COMPANION=1 FRN_UART_OFF=1 FRN_MAXINSN="$3" \
        "$QEMU" -M k100d -display none -audiodev none,id=n -bios "$FW" >"$W/$1.log" 2>&1
}
run setup    "pc=0x101fdad2:key=ok"                                  60000000 &
run menu     "$SETUP_KEYS;insns=150000000:key=m"                     300000000 &
run playback "$SETUP_KEYS;insns=150000000:key=d"                     300000000 &
run shot     "$SETUP_KEYS;insns=150000000:down=s;insns=20000000:down=spc;insns=20000000:up=spc;insns=5000000:up=s" \
             1200000000 &
wait

hashes() { awk '{print $3}' "$W/$1/frames.txt" 2>/dev/null; }
GOT_SETUP=$(hashes setup | sed -n '2,3p' | tr '\n' ' ' | sed 's/ $//')
GOT_MENU=$(hashes menu | tail -1)
GOT_PLAYBACK=$(hashes playback | tail -1)
GOT_SHOT=$(mtype -i "$W/shot.img@@32256" ::/DCIM/100PENTX/IMGP0001.JPG 2>/dev/null | sha256sum | cut -c1-16)
[ "$(mtype -i "$W/shot.img@@32256" ::/DCIM/100PENTX/IMGP0001.JPG 2>/dev/null | wc -c)" -gt 0 ] || GOT_SHOT="(no photo)"

if [ "$RECORD" = "--record" ]; then
    printf 'EXP_SETUP="%s"\nEXP_MENU="%s"\nEXP_PLAYBACK="%s"\nEXP_SHOT="%s"\n' \
        "$GOT_SETUP" "$GOT_MENU" "$GOT_PLAYBACK" "$GOT_SHOT"
    exit 0
fi
fail=0
check() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1: expected '$2', got '$3'"; fail=1; fi; }
check setup "$EXP_SETUP" "$GOT_SETUP"
check menu "$EXP_MENU" "$GOT_MENU"
check playback "$EXP_PLAYBACK" "$GOT_PLAYBACK"
check shot "$EXP_SHOT" "$GOT_SHOT"
[ $fail = 0 ] && echo "K100D OK" || echo "K100D FAILED"
exit $fail
