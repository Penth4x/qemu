#!/bin/bash
# qemu-system-frn for the browser: Emscripten wasm64 + TCI into <qemu>/build-wasm. Run build-deps.sh first.
set -euo pipefail
Q=$(cd "$(dirname "$0")/../.." && pwd)
EMSDK_DIR=${EMSDK_DIR:-$HOME/emsdk}; cd $EMSDK_DIR && ./emsdk activate 5.0.2 >/dev/null && source ./emsdk_env.sh >/dev/null 2>&1
export TARGET=${WASM_DEPS:-$HOME/tools/wasm64-deps}/target
export CPATH="$TARGET/include" PKG_CONFIG_LIBDIR="$TARGET/lib/pkgconfig" PKG_CONFIG_PATH="$TARGET/lib/pkgconfig"
export CFLAGS="-O3 -pthread -DWASM_BIGINT" CXXFLAGS="-O3 -pthread -DWASM_BIGINT"
export LDFLAGS="-sWASM_BIGINT -sASYNCIFY=1 -L$TARGET/lib"
mkdir -p $Q/build-wasm; cd $Q/build-wasm
emconfigure ../configure --static --cpu=wasm64 --disable-tools --enable-tcg-interpreter \
    --target-list=frn-softmmu --disable-docs --disable-werror --disable-debug-info
ninja -j$(nproc) qemu-system-frn.js
ls -la qemu-system-frn.js qemu-system-frn.wasm
