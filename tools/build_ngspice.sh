#!/usr/bin/env bash
# Builds a batch-mode ngspice into .tools/ngspice inside this repository.
# Only needed where no package exists (e.g. Apple Silicon without Homebrew);
# otherwise install ngspice normally and make sure it is on PATH.
set -euo pipefail
VERSION=47
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PREFIX="$ROOT/.tools/ngspice"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# Command Line Tools can ship a default SDK newer than their own linker reads.
# If linking fails, fall back to the newest installed SDK that works.
echo 'int main(void){return 0;}' > "$WORK/probe.c"
if [ "$(uname)" = Darwin ] && ! cc "$WORK/probe.c" -o "$WORK/probe" 2>/dev/null; then
  for sdk in $(ls -d /Library/Developer/CommandLineTools/SDKs/MacOSX*.sdk | sort -rV); do
    if SDKROOT="$sdk" cc "$WORK/probe.c" -o "$WORK/probe" 2>/dev/null; then
      export SDKROOT="$sdk"; echo "using SDK $sdk"; break
    fi
  done
fi

curl -fsSL -o "$WORK/ngspice.tar.gz" \
  "https://downloads.sourceforge.net/project/ngspice/ng-spice-rework/$VERSION/ngspice-$VERSION.tar.gz"
echo "894e649651f1838a14095e5a5439e7d3aa63e87ede14d283173fda4fcdef675f  $WORK/ngspice.tar.gz" | shasum -a 256 -c -
mkdir "$WORK/src" "$WORK/obj"
tar -xzf "$WORK/ngspice.tar.gz" -C "$WORK/src" --strip-components=1
cd "$WORK/obj"
# No GUI, no readline: every simulation here runs in batch mode.
"$WORK/src/configure" --prefix="$PREFIX" --without-x --with-readline=no \
  --disable-debug --disable-openmp CFLAGS="-O2" > configure.log 2>&1 || { tail -30 configure.log; exit 1; }
make -j"${JOBS:-6}" > make.log 2>&1 || { grep -iE 'error' make.log | head; tail -20 make.log; exit 1; }
make install > install.log 2>&1 || { tail -20 install.log; exit 1; }
"$PREFIX/bin/ngspice" --version | sed -n '2p'
