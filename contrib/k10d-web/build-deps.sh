#!/bin/bash
# Native (no-container) port of tests/docker/dockerfiles/emsdk-wasm64-cross.docker:
# zlib, libffi, pixman, glib for Emscripten wasm64, installed into $WASM_DEPS/target (default
# ~/tools/wasm64-deps). Needs emsdk with 5.0.2 installed in $EMSDK_DIR (default ~/emsdk), plus meson,
# ninja, autotools and pkg-config on the host.
set -euo pipefail
EMSDK_DIR=${EMSDK_DIR:-$HOME/emsdk}; EMSDK_HOME_DIR=$EMSDK_DIR   # kept: sourcing emsdk_env.sh may unset EMSDK_DIR
cd $EMSDK_DIR && ./emsdk activate 5.0.2 >/dev/null && source ./emsdk_env.sh >/dev/null 2>&1
D=${WASM_DEPS:-$HOME/tools/wasm64-deps}; S=$D/src; mkdir -p $S; export TARGET=$D/target; mkdir -p $TARGET/lib
export CPATH="$TARGET/include" PKG_CONFIG_LIBDIR="$TARGET/lib/pkgconfig" PKG_CONFIG_PATH="$TARGET/lib/pkgconfig"   # LIBDIR: no host .pc leaks EM_PKG_CONFIG_PATH="$TARGET/lib/pkgconfig"
export CFLAGS="-O3 -pthread -DWASM_BIGINT -sMEMORY64=1" CXXFLAGS="-O3 -pthread -DWASM_BIGINT -sMEMORY64=1"
export LDFLAGS="-sWASM_BIGINT -sASYNCIFY=1 -L$TARGET/lib -sMEMORY64=1"
N=$(nproc)
cross() {   # $1 = extra CFLAGS for meson built-in options
  local cf="$CFLAGS $1"
  { echo "[host_machine]"; echo "system = 'emscripten'"; echo "cpu_family = 'wasm64'"; echo "cpu = 'wasm64'"; echo "endian = 'little'"
    echo "[binaries]"; echo "c = 'emcc'"; echo "cpp = 'em++'"; echo "ar = 'emar'"; echo "ranlib = 'emranlib'"; echo "pkgconfig = ['pkg-config', '--static']"
    echo "[built-in options]"
    echo "c_args = [$(printf "'%s', " $cf | sed 's/, $//')]"; echo "cpp_args = [$(printf "'%s', " $cf | sed 's/, $//')]"
    echo "c_link_args = [$(printf "'%s', " $LDFLAGS | sed 's/, $//')]"; echo "cpp_link_args = [$(printf "'%s', " $LDFLAGS | sed 's/, $//')]"
  } > $S/cross.meson
}
echo "== zlib"; [ -f $S/zlib.tar.xz ] || curl -Lfs -o $S/zlib.tar.xz https://github.com/madler/zlib/releases/download/v1.3.2/zlib-1.3.2.tar.xz
mkdir -p $S/zlib && tar xJf $S/zlib.tar.xz -C $S/zlib --strip-components=1
( cd $S/zlib && emconfigure ./configure --prefix=$TARGET --static && emmake make install -j$N )
# the release tarball ships a generated configure: no autoreconf, so no dependency on the host's libtool/ltdl macros
# (Ubuntu's autoreconf failed on LT_SYS_SYMBOL_USCORE without libltdl-dev)
# libjpeg: the cameras' JPEG codec model (hw/frn/k10d_capture.c, CONFIG_VNC_JPEG) encodes and decodes with it; without
# it the browser build cannot store or play back photos ("the image is not stored")
echo "== libjpeg-turbo"; [ -f $S/libjpeg-turbo.tar.gz ] || curl -Lfs -o $S/libjpeg-turbo.tar.gz https://github.com/libjpeg-turbo/libjpeg-turbo/releases/download/3.1.0/libjpeg-turbo-3.1.0.tar.gz
echo "9564c72b1dfd1d6fe6274c5f95a8d989b59854575d4bbee44ade7bc17aa9bc93  $S/libjpeg-turbo.tar.gz" | sha256sum -c - >/dev/null
rm -rf $S/libjpeg-turbo && mkdir -p $S/libjpeg-turbo && tar xzf $S/libjpeg-turbo.tar.gz -C $S/libjpeg-turbo --strip-components=1
( cd $S/libjpeg-turbo && emcmake cmake -S . -B _build -G Ninja -DCMAKE_INSTALL_PREFIX=$TARGET -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_BUILD_TYPE=Release -DENABLE_SHARED=OFF -DENABLE_STATIC=ON -DWITH_SIMD=OFF -DWITH_TURBOJPEG=OFF -DCMAKE_C_FLAGS="$CFLAGS" \
  && cmake --build _build -j$N && cmake --install _build )
echo "== libffi"; [ -f $S/libffi.tar.gz ] || curl -Lfs -o $S/libffi.tar.gz https://github.com/libffi/libffi/releases/download/v3.5.2/libffi-3.5.2.tar.gz
echo "f3a3082a23b37c293a4fcd1053147b371f2ff91fa7ea1b2a52e335676bac82dc  $S/libffi.tar.gz" | sha256sum -c - >/dev/null
rm -rf $S/libffi && mkdir -p $S/libffi && tar xzf $S/libffi.tar.gz -C $S/libffi --strip-components=1
( cd $S/libffi && emconfigure ./configure --host=wasm64-unknown-linux --prefix=$TARGET \
    --enable-static --disable-shared --disable-dependency-tracking --disable-builddir --disable-multi-os-directory --disable-raw-api --disable-docs \
  && emmake make install SUBDIRS='include' -j$N )
echo "== pixman"; [ -d $S/pixman ] || git clone -q https://gitlab.freedesktop.org/pixman/pixman $S/pixman
cross ""; ( cd $S/pixman && git checkout -q pixman-0.44.2 && rm -rf _build && meson setup _build --prefix=$TARGET --cross-file=$S/cross.meson \
    --default-library=static --buildtype=release -Dtests=disabled -Ddemos=disabled && meson install -C _build )
echo "== libresolv stub"
printf '#include <netdb.h>\nint res_query(const char *n,int c,int t,unsigned char *d,int l){h_errno=HOST_NOT_FOUND;return -1;}\n' > $S/res_query.c
emcc $CFLAGS -c $S/res_query.c -fPIC -o $S/libresolv.o && emar rcs $TARGET/lib/libresolv.a $S/libresolv.o
# glib 2.84 needs meson >= 1.4; older hosts (Ubuntu 24.04 ships 1.3.2) get one from pip in a venv under $D
if ! meson --version | awk -F. '{ exit !($1 > 1 || ($1 == 1 && $2 >= 4)) }'; then
  echo "== meson >= 1.4 (host has $(meson --version))"
  [ -x $D/venv/bin/meson ] || { python3 -m venv $D/venv && $D/venv/bin/pip install -q 'meson>=1.4,<2'; }
  export PATH=$D/venv/bin:$PATH
fi
echo "== glib"; mkdir -p $S/glib && curl -Lks https://download.gnome.org/sources/glib/2.84/glib-2.84.0.tar.xz | tar xJC $S/glib --strip-components=1
cross "-Wno-incompatible-function-pointer-types"
( cd $S/glib && rm -rf _build && meson setup _build --prefix=$TARGET --cross-file=$S/cross.meson --default-library=static --buildtype=release \
    --force-fallback-for=pcre2 -Dselinux=disabled -Dxattr=false -Dlibmount=disabled -Dnls=disabled -Dtests=false -Dglib_debug=disabled \
    -Dglib_assert=false -Dglib_checks=false -Dsysprof=disabled -Dlibelf=disabled \
  && sed -i -E "/#define HAVE_POSIX_SPAWN 1/d; /#define HAVE_PTHREAD_GETNAME_NP 1/d" _build/config.h && meson install -C _build )
# emconfigure resets PKG_CONFIG_LIBDIR to the emscripten sysroot: make the .pc files visible there
P=$EMSDK_HOME_DIR/upstream/emscripten/cache/sysroot/local/lib/pkgconfig; mkdir -p $P && ln -sf $TARGET/lib/pkgconfig/*.pc $P/
echo "DEPS DONE"
