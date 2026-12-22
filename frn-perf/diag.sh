#!/bin/bash
# Debug-knob exactness: the same traced stock run with many diagnostics switched ON.
# Usage: diag.sh <qemu-binary> <outdir> [insns]
# Prints one md5 per produced file (trace, stderr, and every file the knobs write); two binaries
# are equivalent for debugging use iff the listings match.
set -u
Q="$1"; O="$2"; N="${3:-40000000}"
rm -rf "$O"; mkdir -p "$O"
cp "${FRN_PERF_INPUTS:-$(dirname "$0")/inputs}/stock.BIN" "$O/state.BIN"
( cd "$O" && env -i PATH="$PATH" HOME="$HOME" FRN_INPUT_IDLE_IGNORE=2,5,6,23 \
    FRN_ETRACE="$O/trace.etr" FRN_ETRACE_MAXINSN="$N" FRN_ETRACE_REGS=1 FRN_ETRACE_STKARGS=1 \
    FRN_ARITY="$O/arity.txt" FRN_ARGS="$O/args.txt" \
    FRN_IOCENSUS="$O/ioc.tsv" FRN_TASKS="$O/tasks.txt" \
    FRN_SNAP="$O/snap" FRN_SNAP_AT=20 FRN_HIST=1 \
    FRN_POKE=6a0ff000:5a5aa5a5 FRN_POKE_ANYPC=1 FRN_POKE_AT=3000000 FRN_POKE_PERIOD=2000000 FRN_POKE_MAXFIRES=4 \
    FRN_FIRE_VECS=46 FRN_FIRE_PERIOD=150000 \
    FRN_FT="$O/ft.txt" FRN_FT_FROM=30000000 FRN_FT_TO=30002000 \
    timeout 900 "$Q" -M k10d -bios "$O/state.BIN" -display none -audio none > "$O/stdout.log" 2> "$O/stderr.log" )
echo "rc=$?"
sed -i "s#$O#<OUT>#g" "$O/stderr.log"
( cd "$O" && for f in $(ls | sort); do printf '%-22s %s\n' "$f" "$(md5sum < "$f" | cut -c1-12)"; done )
