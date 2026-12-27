#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export PATH="$ROOT/.venv/bin:$PATH"
"$ROOT/tools/fetch_firmware_tools.sh"

build() {
  cmake -S "$ROOT" -B "$1" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUCK_USE_FLOAT="$2" \
    -DCMAKE_TOOLCHAIN_FILE="$ROOT/firmware/arm-none-eabi.cmake" > /dev/null
  cmake --build "$1"
}

build "$ROOT/build/firmware" OFF
build "$ROOT/build/firmware-float" ON
