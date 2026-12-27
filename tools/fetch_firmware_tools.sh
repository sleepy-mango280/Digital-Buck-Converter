#!/usr/bin/env bash
set -euo pipefail
TOOLS="$(cd "$(dirname "$0")/.." && pwd)/.tools"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

fetch() {
  curl -fsSL -o "$WORK/archive" "$1"
  echo "$2  $WORK/archive" | shasum -a 256 -c - > /dev/null
  rm -rf "$3"
  mkdir -p "$3"
  tar -xf "$WORK/archive" -C "$3" --strip-components=1
  echo "installed $3"
}

ST=https://github.com/STMicroelectronics
[ -d "$TOOLS/cmsis/cmsis-device-g4" ] || fetch "$ST/cmsis-device-g4/archive/refs/tags/v1.2.6.tar.gz" \
  a150d4b334610d8d8445385e9104d08aa7ae8c4e443b2a7dc6f19c9711d8bb4c "$TOOLS/cmsis/cmsis-device-g4"
[ -d "$TOOLS/cmsis/cmsis-core" ] || fetch "$ST/cmsis-core/archive/refs/tags/v5.9.0_20250520.tar.gz" \
  da3e50301da157f322dba1d63bab3851c7ac8d793e3b13d7f621270d130aebd3 "$TOOLS/cmsis/cmsis-core"

if command -v arm-none-eabi-gcc > /dev/null || [ -x "$TOOLS/arm-gnu-toolchain/bin/arm-none-eabi-gcc" ]; then
  exit 0
fi
if [ "$(uname -sm)" != "Darwin arm64" ]; then
  echo "install arm-none-eabi-gcc and put it on PATH" >&2
  exit 1
fi
fetch https://developer.arm.com/-/media/Files/downloads/gnu/14.3.rel1/binrel/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi.tar.xz \
  30f4d08b219190a37cded6aa796f4549504902c53cfc3c7e044a8490b6eba1f7 "$TOOLS/arm-gnu-toolchain"
