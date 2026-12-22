#!/bin/bash
# Exactness harness for qemu-frn performance work.
# Usage: validate.sh <qemu-binary> <outdir> [insns]
# Runs three traced configurations and records, per config: trace md5, stderr md5,
# final flash-save md5, final SD image md5, and wall time.  Two binaries are
# equivalent for tracing/debug/stock-comparison use iff every md5 matches.
set -u
Q="$1"; O="$2"; N="${3:-60000000}"
mkdir -p "$O"
# frozen inputs (frn-perf/inputs): the live copies elsewhere change under a comparison
IN="${FRN_PERF_INPUTS:-$(dirname "$0")/inputs}"
STOCK="$IN/stock.BIN"; CAND="$IN/cand.BIN"; CUST="$IN/custom.BIN"; CARD="$IN/card.img"

run() {  # name bin  [extra env...]
    local name="$1" bin="$2"; shift 2
    local d="$O/$name"; rm -rf "$d"; mkdir -p "$d"
    cp "$bin" "$d/state.BIN"; cp "$CARD" "$d/card.img"
    local t0=$(date +%s.%N)
    ( cd "$d" && env -i PATH="$PATH" HOME="$HOME" ${FRN_PERF_EXTRA_ENV:-} \
        FRN_ETRACE="$d/trace.etr" FRN_ETRACE_MAXINSN="$N" FRN_INPUT_IDLE_IGNORE=2,5,6,23 "$@" \
        timeout 900 "$Q" -M k10d -bios "$d/state.BIN" -display none -audio none \
        > "$d/stdout.log" 2> "$d/stderr.log" ); local rc=$?
    local t1=$(date +%s.%N)
    printf '%-10s rc=%-3s %7.2fs trace=%s err=%s flash=%s card=%s\n' "$name" "$rc" \
        "$(echo "$t1-$t0" | bc)" \
        "$(md5sum < "$d/trace.etr" | cut -c1-12)" "$(sed "s#$O#<OUT>#g" "$d/stderr.log" | md5sum | cut -c1-12)" \
        "$(md5sum < "$d/state.BIN" | cut -c1-12)" "$(md5sum < "$d/card.img" | cut -c1-12)"
}

run stock  "$STOCK"
run cand   "$CAND"
run custom "$CUST" FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_SD="$O/custom/card.img" FRN_CARD_SLOT=1 \
                   FRN_FLASH_SAVE="$O/custom/state.BIN"
