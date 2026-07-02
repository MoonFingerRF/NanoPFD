#!/usr/bin/env bash
# Build + run the PackRLE / NanoCanvas fuzz suite (SPEC §4).
#
# Compiles the REAL /MyCanvas8.h on the host with the same recipe as tools/svggen
# (Arduino shim + Adafruit_GFX, -DARDUINO so GFX pulls the shim's Arduino.h) but
# WITHOUT -DSVG_RENDER, so the real packed4 pixel paths are what we test against.
# MyCanvas8 binds PackCanvas unconditionally for every non-SVG build, so the suite
# tests the shipped canvas under any board selection — repo untouched.
#
# Two passes: full iteration counts at -O2, then a reduced-count pass under
# ASan+UBSan (catches OOB writes and misaligned loads the fast pass can't).
#
# Usage: tools/gfxbench/run_tests.sh [path-to-Adafruit_GFX_Library]
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
GFX="${1:-$HOME/Documents/Arduino/libraries/Adafruit_GFX_Library}"
NANOGFX="${NANOGFX:-$ROOT/../NanoGFX/src}"   # the NanoGFX library (sibling checkout)

if [ ! -f "$GFX/Adafruit_GFX.cpp" ]; then
  echo "Adafruit_GFX not found at: $GFX" >&2
  echo "Pass the library path as the first argument." >&2
  exit 1
fi

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
COMMON=(-std=c++17 -DARDUINO=10819
        -I"$ROOT" -I"$NANOGFX" -I"$ROOT/tools/svggen/shim" -I"$GFX")

echo "== PackRLE.h self-test =="
g++ -std=c++17 -O2 -DPRLE_TEST_MAIN -x c++ "$HERE/PackRLE.h" -o "$TMP/prletest"
"$TMP/prletest"

echo "== full fuzz run (-O2) =="
g++ "${COMMON[@]}" -O2 "$HERE/test_packrle.cpp" "$GFX/Adafruit_GFX.cpp" -o "$TMP/t_full"
"$TMP/t_full"

echo "== sanitizer run (ASan+UBSan, reduced iters) =="
g++ "${COMMON[@]}" -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all \
    -DPRLE_QUICK "$HERE/test_packrle.cpp" "$GFX/Adafruit_GFX.cpp" -o "$TMP/t_asan"
"$TMP/t_asan"

echo "ALL GREEN"
