#!/bin/bash
# Profile-guided build, training step: run an instrumented (b_pgo=generate) qemu-system-frn over the
# workloads it is used for, so the profile reflects both uses -- traced gate boots and the untraced
# interactive emulator.  Counters are written at process exit (*.gcda next to the objects), so every
# run must exit normally: FRN_ETRACE_MAXINSN exits by itself, untraced runs get SIGTERM (QEMU shuts down
# cleanly).  Runs are sequential so no two processes update the same counter files at once.
# Usage: pgo-train.sh <instrumented qemu-system-frn> <scratch dir>
set -u
Q="$1"; O="$2"
IN="${FRN_PERF_INPUTS:-$(cd "$(dirname "$0")" && pwd)/inputs}"
mkdir -p "$O"

run() {  # name bin trace(0/1) insns-or-seconds [extra env...]
    local name="$1" bin="$2" traced="$3" n="$4"; shift 4
    local d="$O/$name"; mkdir -p "$d"; cp "$bin" "$d/state.BIN"; cp "$IN/card.img" "$d/card.img"
    local s=$(date +%s)
    if [ "$traced" = 1 ]; then
        ( cd "$d" && env -i PATH="$PATH" HOME="$HOME" FRN_INPUT_IDLE_IGNORE=2,5,6,23 \
            FRN_ETRACE="$d/trace.etr" FRN_ETRACE_MAXINSN="$n" "$@" \
            timeout 1800 "$Q" -M k10d -bios "$d/state.BIN" -display none -audio none >/dev/null 2>&1 )
    else
        ( cd "$d" && env -i PATH="$PATH" HOME="$HOME" FRN_INPUT_IDLE_IGNORE=2,5,6,23 "$@" \
            timeout -s TERM "$n" "$Q" -M k10d -bios "$d/state.BIN" -display none -audio none >/dev/null 2>&1 )
    fi
    echo "$name rc=$? $(( $(date +%s) - s ))s"
    rm -f "$d/trace.etr"
}

run gate_stock  "$IN/stock.BIN"  1 300000000
run gate_cand   "$IN/cand.BIN"   1 100000000
run interactive "$IN/custom.BIN" 0 300 FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_SD="$O/interactive/card.img" FRN_CARD_SLOT=1 \
                                      FRN_FLASH_SAVE="$O/interactive/state.BIN"
run plain_stock "$IN/stock.BIN"  0 120
echo "TRAINDONE"
