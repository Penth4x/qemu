#!/bin/sh
# Bit-exact parity check between two qemu-frn binaries (refactor gate).
#
# Runs the same K10D scenarios on a reference binary and a candidate, with FRN_ENDSTATE (main and companion
# CPU registers plus FNV hashes of every RAM region at exit), and passes only if every end state is
# identical and every run reached its exit step. The stock-neutral check only proves a run executes; this
# proves it executes the same.
#
# Usage: frn_parity.sh <reference-binary> [candidate=build/qemu-system-frn]
# Env:   FW_DIR (default /home/memorai/k10d-emu/nojig-ladder-v3), FW (default dirty_stock_131.bin)
set -u
REF=$1
HERE=$(cd "$(dirname "$0")/.." && pwd)
CAND=${2:-$HERE/build/qemu-system-frn}
case $REF in /*) ;; *) REF=$(pwd)/$REF ;; esac
case $CAND in /*) ;; *) CAND=$(pwd)/$CAND ;; esac
FW_DIR=${FW_DIR:-/home/memorai/k10d-emu/nojig-ladder-v3}
FW=${FW:-dirty_stock_131.bin}
SD_IMG=${SD_IMG:-/home/memorai/qemu-frn-perf/frn-perf/inputs/card.img}
OUT=$(mktemp -d "${TMPDIR:-/tmp}/frn_parity.XXXXXX")
cd "$FW_DIR" || { echo "FAIL: no firmware dir $FW_DIR"; exit 2; }

# name|FRN_MAXINSN|FRN_INPUT   (jit-*: the same with FRN_JIT=1, the lean interpreter path; nocomp-*: without the
# companion CPU model (FRN_COMPANION=0: the black-box DSP message model answers the link); sd-*: with an SD
# card inserted (a fresh copy of $SD_IMG per run; the card images must also end identical); lens-*: with the
# K10D Tamron KAF lens + SAFOX VIII + AF motor enabled (default 50 mm, or 28/80 mm; the original 7 scenarios
# pin FRN_LENS=none so body-only parity stays covered too). FRN_MAXINSN ends the run -- the only exit that
# writes FRN_ENDSTATE -- at the first 2^20-instruction boundary at or after it. sd-shot900M and lens-shot900M
# take a photo: past the first-boot screens, shutter half then full press through the companion CPU, so the
# capture path (AF, CCD readout, B2Y develop, JPEG encode, the file written to the card) is compared too. The
# reference must be a build that already develops photos the way the candidate should: when the capture model
# changes on purpose, review the change, then move the reference.
SCEN='boot270M|270000000|
keys|330000000|insns=120000000:key=down;insns=12000000:key=right;insns=12000000:key=ret;insns=40000000:key=m;insns=40000000:key=down;insns=20000000:key=dot;insns=20000000:key=bracket_right
jit-boot270M|270000000|
nocomp-boot200M|200000000|
sd-boot330M|330000000|
sd-shot900M|900000000|insns=270000000:key=ret;insns=40000000:key=ret;insns=40000000:key=ret;insns=60000000:down=s;insns=20000000:down=spc;insns=40000000:up=spc;insns=5000000:up=s
jit-keys|330000000|insns=120000000:key=down;insns=12000000:key=right;insns=12000000:key=ret;insns=40000000:key=m;insns=40000000:key=down;insns=20000000:key=dot;insns=20000000:key=bracket_right
lens-shot900M|900000000|insns=270000000:key=ret;insns=40000000:key=ret;insns=40000000:key=ret;insns=60000000:down=s;insns=20000000:down=spc;insns=40000000:up=spc;insns=5000000:up=s
jit-lens28-af500M|500000000|insns=270000000:key=ret;insns=40000000:key=ret;insns=40000000:key=ret;insns=60000000:down=s;insns=60000000:up=s
jit-lens80-af500M|500000000|insns=270000000:key=ret;insns=40000000:key=ret;insns=40000000:key=ret;insns=60000000:down=s;insns=60000000:up=s'

fail=0
echo "$SCEN" | while IFS='|' read -r name maxi input; do
    for side in ref cand; do
        bin=$REF; [ $side = cand ] && bin=$CAND
        jit=; comp=1; sd=; lens=none
        case $name in jit-*) jit=1 ;; esac
        case $name in nocomp-*) comp=0 ;; esac
        case $name in sd-*|lens-shot*) sd="$OUT/$name.$side.img" ;; esac
        case $name in lens-*) lens= ;; jit-lens28-*) lens=28mm ;; jit-lens80-*) lens=80mm ;; esac
        [ -n "$sd" ] && cp "$SD_IMG" "$sd"
        env ${jit:+FRN_JIT=1} ${sd:+FRN_SD="$sd" FRN_CARD_SLOT=1} ${lens:+FRN_LENS="$lens"} FRN_ENTRY=0x100F0000 FRN_COMPANION=$comp FRN_CAP_MODEL=1 ${input:+FRN_INPUT="$input"} FRN_MAXINSN="$maxi" \
            FRN_ENDSTATE="$OUT/$name.$side.end" \
            timeout 900 "$bin" -M k10d -display none -audiodev none,id=nosnd -bios "$FW" \
            > "$OUT/$name.$side.log" 2>&1
        echo "$?" > "$OUT/$name.$side.rc"
    done
    r=$(cat "$OUT/$name.ref.rc"); c=$(cat "$OUT/$name.cand.rc")
    ric=$(grep -ao 'FRN_MAXINSN reached at [0-9]*' "$OUT/$name.ref.log" | grep -ao '[0-9]*$')
    cic=$(grep -ao 'FRN_MAXINSN reached at [0-9]*' "$OUT/$name.cand.log" | grep -ao '[0-9]*$')
    nk=$(grep -ac '\[input\] step' "$OUT/$name.ref.log")
    if [ "$r" != 0 ] || [ "$c" != 0 ] || [ -z "$ric" ] || [ "$ric" != "$cic" ] \
       || [ ! -s "$OUT/$name.ref.end" ] || ! cmp -s "$OUT/$name.ref.end" "$OUT/$name.cand.end" \
       || { [ -e "$OUT/$name.ref.img" ] && ! cmp -s "$OUT/$name.ref.img" "$OUT/$name.cand.img"; }; then
        echo "FAIL $name: rc ref=$r cand=$c, exit ref=${ric:-none} cand=${cic:-none}"
        diff "$OUT/$name.ref.end" "$OUT/$name.cand.end" | head -8
        echo fail > "$OUT/FAILED"
    else
        echo "ok   $name: stopped at $ric, $nk input steps, end state identical ($(wc -l < "$OUT/$name.ref.end") lines)"
    fi
done
if [ -e "$OUT/FAILED" ]; then echo "PARITY FAIL (logs in $OUT)"; exit 1; fi
echo "PARITY OK (logs in $OUT)"
