#!/bin/bash
# Plain-mode (untraced) throughput: instructions executed in a fixed wall time.
# Usage: bench.sh <qemu-binary> <outdir> [seconds]
# Configs: plain stock boot, and the interactive config used by /tmp/k10d-run/run.sh
# (companion MCU + capture model + SD card), display/audio off.
set -u
Q="$1"; O="$2"; S="${3:-20}"
mkdir -p "$O"
STOCK=/tmp/k10d-run/stock_1.31.BIN
CUST=/tmp/k10d-run/k10d_custom_lvgl_lua.BIN
CARD=/tmp/k10d-run/custom_card.pristine.img

bench() {  # name bin [extra env...]
    local name="$1" bin="$2"; shift 2
    local d="$O/$name"; rm -rf "$d"; mkdir -p "$d"
    cp "$bin" "$d/state.BIN"; cp "$CARD" "$d/card.img"
    ( cd "$d" && exec env -i PATH="$PATH" HOME="$HOME" FRN_INPUT_IDLE_IGNORE=2,5,6,23 "$@" \
        gdb -q -batch -ex 'handle SIGINT stop print' -ex run -ex 'print (long)frn_ic' -ex "print *(long *)&'frn_ic.lto_priv.0'" \
            --args "$Q" -M k10d -bios "$d/state.BIN" -display none -audio none > "$d/gdb.out" 2>&1 ) &
    local g=$!
    local c=""; for _ in $(seq 50); do c=$(pgrep -P $g); [ -n "$c" ] && break; sleep 0.1; done
    sleep "$S"; kill -INT "$c" 2>/dev/null; wait $g
    local ic=$(grep -aoE '^\$[0-9]+ = [0-9]+' "$d/gdb.out" | head -1 | awk '{print $3}')
    printf '%-8s %12s insns / %ss = %6.2f M insn/s\n' "$name" "$ic" "$S" "$(echo "${ic:-0}/$S/1000000" | bc -l)"
}

bench plain  "$STOCK"
bench interactive "$CUST" FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_SD="$O/interactive/card.img" FRN_CARD_SLOT=1 \
                          FRN_FLASH_SAVE="$O/interactive/state.BIN"
