#!/bin/sh
# Stock-boot neutrality check for qemu-frn K10D changes.
#
# Boots stock firmware for N instructions and passes only if the run really executed
# (the "[input] step" line reports ic >= 90% of N; insns=N counts on the call clock, so
# 270M lands near ic=264M), exited cleanly, and logged no STRICT / BADPC lines.
#
# Usage: frn_stock_neutral.sh [N=270000000] [firmware=dirty_stock_131.bin]
# Env:   QEMU (default: build/qemu-system-frn next to this script), FW_DIR (firmware dir).
set -u
N=${1:-270000000}
FW=${2:-dirty_stock_131.bin}
HERE=$(cd "$(dirname "$0")/.." && pwd)
QEMU=${QEMU:-$HERE/build/qemu-system-frn}
case $QEMU in /*) ;; *) QEMU=$(pwd)/$QEMU ;; esac   # the run cds to FW_DIR below
FW_DIR=${FW_DIR:-/home/memorai/k10d-emu/nojig-ladder-v3}
LOG=$(mktemp "${TMPDIR:-/tmp}/frn_stock_neutral.XXXXXX")

cd "$FW_DIR" || { echo "FAIL: no firmware dir $FW_DIR"; exit 2; }
env FRN_ENTRY=0x100F0000 FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_INPUT="insns=$N:exit" \
    timeout 900 "$QEMU" -M k10d -display none -audiodev none,id=nosnd -bios "$FW" > "$LOG" 2>&1
rc=$?
ic=$(grep -ao '\[input\] step 0 .* ic=[0-9]*' "$LOG" | grep -ao 'ic=[0-9]*' | tail -1 | cut -d= -f2)
strict=$(grep -ac STRICT "$LOG")
badpc=$(grep -ac BADPC "$LOG")
min=$((N / 10 * 9))
echo "stock-neutral: exit=$rc ic=${ic:-none} (need >= $min) STRICT=$strict BADPC=$badpc log=$LOG"
if [ "$rc" -ne 0 ];            then echo "FAIL: qemu exit $rc"; exit 1; fi
if [ -z "$ic" ];               then echo "FAIL: no [input] step line, the run never reached its exit"; exit 1; fi
if [ "$ic" -lt "$min" ];       then echo "FAIL: only $ic instructions executed"; exit 1; fi
if [ "$strict" -ne 0 ] || [ "$badpc" -ne 0 ]; then echo "FAIL: STRICT/BADPC lines logged"; exit 1; fi
echo "PASS"
