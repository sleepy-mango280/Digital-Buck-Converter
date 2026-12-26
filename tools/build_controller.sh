#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export PATH="$ROOT/.venv/bin:$PATH"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

echo 'int main(void){return 0;}' > "$WORK/probe.c"
if [ "$(uname)" = Darwin ] && ! cc "$WORK/probe.c" -o "$WORK/probe" 2>/dev/null; then
  for sdk in $(ls -d /Library/Developer/CommandLineTools/SDKs/MacOSX*.sdk | sort -rV); do
    if SDKROOT="$sdk" cc "$WORK/probe.c" -o "$WORK/probe" 2>/dev/null; then
      export SDKROOT="$sdk"; break
    fi
  done
fi

build() {
  cmake -S "$ROOT" -B "$1" -G Ninja -DCMAKE_BUILD_TYPE="$2" -DBUCK_SANITIZE="$3" > "$WORK/$3.log" 2>&1 \
    && cmake --build "$1" >> "$WORK/$3.log" 2>&1 \
    && ctest --test-dir "$1" --output-on-failure >> "$WORK/$3.log" 2>&1 \
    || { cat "$WORK/$3.log"; return 1; }
  tail -4 "$WORK/$3.log"
}

build "$ROOT/build/controller" RelWithDebInfo OFF & first=$!
build "$ROOT/build/controller-sanitized" Debug ON & second=$!
wait "$first"
wait "$second"
