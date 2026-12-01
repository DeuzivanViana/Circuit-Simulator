#!/usr/bin/env bash
# Build a portable Linux x86_64 release (glibc >= 2.30: Debian 11/12/13, Ubuntu 20.04+)
# and package it in dist/circuit-sim/.
#
# Requires: Rust, cargo-zigbuild and zig (pip install ziglang), cmake, clang (bindgen)
# and the X11 development headers (libx11-dev libxrandr-dev libxinerama-dev
# libxcursor-dev libxi-dev libgl-dev). Without zig, set NATIVE=1 to build against the
# host glibc instead.
set -euo pipefail
cd "$(dirname "$0")/.."
ROOT=$PWD
TARGET=x86_64-unknown-linux-gnu

if [[ "${NATIVE:-0}" == 1 ]]; then
    cargo build --release -p circuit-sim
    BIN=target/release/circuit-sim
else
    # cargo-zigbuild's CMake toolchain hides host libraries; GLFW only needs the X11
    # headers (it dlopens libX11), so wrap the toolchain and give the linker a stub dir.
    ZIG_TC=$(ls -d "$HOME"/.cache/cargo-zigbuild/*/wrappers/*/cmake/$TARGET-toolchain.cmake 2>/dev/null | head -1 || true)
    if [[ -z "$ZIG_TC" ]]; then
        # First run generates the wrappers; it is expected to fail at the CMake step.
        cargo zigbuild --release -p circuit-sim --target $TARGET.2.31 >/dev/null 2>&1 || true
        ZIG_TC=$(ls -d "$HOME"/.cache/cargo-zigbuild/*/wrappers/*/cmake/$TARGET-toolchain.cmake | head -1)
        rm -rf target/$TARGET/release/build/raylib-sys-*
    fi
    mkdir -p target/linkstub
    ln -sf "$(ls /usr/lib/x86_64-linux-gnu/libX11.so* | head -1)" target/linkstub/libX11.so
    export ZIG_CMAKE_TOOLCHAIN="$ZIG_TC"
    export CMAKE_TOOLCHAIN_FILE_x86_64_unknown_linux_gnu="$ROOT/tools/zig-toolchain.cmake"
    export RUSTFLAGS="-L native=$ROOT/target/linkstub"
    cargo zigbuild --release -p circuit-sim --target $TARGET.2.31
    BIN=target/$TARGET/release/circuit-sim
fi

DIST=dist/circuit-sim
rm -rf "$DIST"
mkdir -p "$DIST"
cp "$BIN" "$DIST/"
strip "$DIST/circuit-sim" 2>/dev/null || true
cp -r assets "$DIST/assets"
"$DIST/circuit-sim" --export-examples "$DIST/assets/projects" >/dev/null
cp LICENSE README.md "$DIST/"
cp tools/circuit-sim.desktop "$DIST/"
echo "Max glibc symbol version: $(objdump -T "$DIST/circuit-sim" | grep -o 'GLIBC_[0-9.]*' | sort -t. -k2 -n -u | tail -1)"
(cd dist && tar czf circuit-sim-linux-x86_64.tar.gz circuit-sim)
echo "Packaged dist/circuit-sim-linux-x86_64.tar.gz"
