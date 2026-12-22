#!/bin/bash
# Device-model exactness on a real camera scenario (shutter release, capture pipeline, JPEG to card):
# the boot-only runs in validate.sh never reach the capture/develop/codec blocks.
# Runs a k10d-firmware-c scenario file through input_run.py on the stock image with the harness's
# "full" environment (companion MCU + capture model) and prints md5s of the card image, flash and every
# screenshot.  Two binaries are equivalent on this scenario iff the listings match.
# Usage: scenario.sh <qemu-binary> <outdir> <scenario.txt> [extra KEY=VALUE env...]
set -u
Q="$1"; O="$2"; SCN="$3"; shift 3
FW=/home/memorai/k10d-firmware-c
IN="${FRN_PERF_INPUTS:-$(cd "$(dirname "$0")" && pwd)/inputs}"
mkdir -p "$O"; rm -f "$O"/*.ppm "$O"/*.png "$O"/state.BIN "$O"/card.img
cp "$IN/stock.BIN" "$O/state.BIN"
env_lines=$(sed -nE 's/^#env +([A-Za-z0-9_]+)=(.*)$/\1=\2/p' "$SCN")
card_spec=$(echo "$env_lines" | sed -nE 's/^FRN_SD=(.*)$/\1/p')
case "$card_spec" in
    @blankcard) cp /home/memorai/k10d-re/traces/harness_blankcard.img "$O/card.img" ;;
    "") ;;
    *) echo "unsupported card spec: $card_spec" >&2; exit 2 ;;
esac
scenario_env=()
while IFS= read -r kv; do
    [ -z "$kv" ] && continue
    case "$kv" in FRN_SD=*) scenario_env+=("FRN_SD=$O/card.img") ;; *) scenario_env+=("$kv") ;; esac
done <<< "$env_lines"
script=$(grep -vE '^\s*(#|$)' "$SCN" | tr -d '\n')
s=$(date +%s)
( cd "$O" && env -i PATH="$PATH" HOME="$HOME" FRN_COMPANION=1 FRN_CAP_MODEL=1 FRN_INPUT_IDLE_IGNORE=2,5,6,23 \
    FRN_FLASH_SAVE="$O/state.BIN" "${scenario_env[@]}" "$@" \
    python3 "$FW/scripts/input_run.py" "$O/state.BIN" "$O/shot" "$script" --qemu "$Q" --timeout 1500 \
    > "$O/run.out" 2>&1 )
rc=$?
echo "rc=$rc $(( $(date +%s) - s ))s  stderr: $(grep -cE 'IRQCACHE|abort' "$O/shot.log" 2>/dev/null) abort lines"
[ -f "$O/card.img" ] && echo "card  $(md5sum < "$O/card.img" | cut -c1-12)"
echo "flash $(md5sum < "$O/state.BIN" | cut -c1-12)"
for f in "$O"/shot*.p?m "$O"/shot*.png; do [ -f "$f" ] && echo "$(basename "$f") $(md5sum < "$f" | cut -c1-12)"; done
