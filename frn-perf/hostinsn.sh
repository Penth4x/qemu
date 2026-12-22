#!/bin/bash
# Deterministic cost: host user-mode instructions to execute a fixed number of guest instructions.
# Wall-clock rates on a shared machine swing by tens of percent between runs; this count does not depend on
# load, so small changes (a few percent) are measurable.  FRN_MAXINSN bounds the run untraced (exit at the
# first 2^20-instruction boundary at or past N); without it (older binaries) FRN_HOSTINSN_TRACED=1 bounds it
# with a /dev/null trace instead, whose overhead dilutes the differences.
# Usage: hostinsn.sh <qemu-binary> [config: plain|interactive] [guest insns, default 60M]
set -u
Q="$(readlink -f "$1")"; CFG="${2:-interactive}"; N="${3:-60000000}"
IN="${FRN_PERF_INPUTS:-$(cd "$(dirname "$0")" && pwd)/inputs}"
d=$(mktemp -d "${TMPDIR:-/home/memorai/.claude/jobs/738fb4a6/tmp}/hostinsn.XXXXXX")
if [ "$CFG" = interactive ]; then
    cp "$IN/custom.BIN" "$d/state.BIN"; cp "$IN/card.img" "$d/card.img"
    set -- FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_SD="$d/card.img" FRN_CARD_SLOT=1 FRN_FLASH_SAVE="$d/state.BIN"
else
    cp "$IN/stock.BIN" "$d/state.BIN"; set --
fi
( cd "$d" && env -i PATH="$PATH" HOME="$HOME" FRN_INPUT_IDLE_IGNORE=2,5,6,23 \
    $( [ "${FRN_HOSTINSN_TRACED:-0}" = 1 ] && echo "FRN_ETRACE=/dev/null FRN_ETRACE_MAXINSN=$N" || echo "FRN_MAXINSN=$N" ) "$@" \
    perf stat -x, -e instructions:u -o "$d/stat" "$Q" -M k10d -bios "$d/state.BIN" -display none -audio none >/dev/null 2>&1 )
h=$(grep instructions "$d/stat" | cut -d, -f1)
printf '%-12s %s host insns / %s guest = %.1f per guest insn\n' "$CFG" "$h" "$N" "$(echo "$h / $N" | bc -l)"
rm -rf "$d"
