#!/usr/bin/env bash
# ============================================================================
#  tools/gfxbench/build.sh — build (and run) the three bench configs (SPEC §5)
#
#    A — 8-bit MyCanvas8 draw + RLE332 rle332_encode_indexed   (today's BOARD_D)
#    B — real MyCanvas8 packed4=true draw + prle_encode_flat   (4-bit flat)
#    C — nano_shadow NanoCanvas draw + encodeFrame             (dual-mode)
#
#  Same host recipe as tools/svggen (Arduino shim + Adafruit_GFX + the real
#  instrument_drawer.ino) but WITHOUT -DSVG_RENDER, and with one fix svggen
#  gets away without: config.h and MyCanvas8.h use #pragma once, and a root
#  header's `#include "config.h"` resolves to the file NEXT TO IT (repo root)
#  before any -I path — so a sed'd BOARD_C config.h in a temp dir is silently
#  overridden by the repo's current board. We therefore copy BOTH the patched
#  config.h AND MyCanvas8.h into build/cfg so the neighbour-file rule lands on
#  the patched config everywhere. (Nothing else in the bench's include closure
#  quote-includes "config.h" from the repo root.)
#
#  Mode C swaps in tools/gfxbench/nano_shadow/MyCanvas8.h purely by putting its
#  -I FIRST (bench.cpp lives in tools/gfxbench, so its `#include "MyCanvas8.h"`
#  is resolved by -I order; instrument_drawer.ino never includes it itself).
#
#  Usage:  tools/gfxbench/build.sh [A|B|C ...]      (default: A B C)
#          GFX=<path-to-Adafruit_GFX_Library>  to override the library path.
#  Each mode builds independently: a missing prerequisite (PackRLE.h /
#  nano_shadow — written by a parallel step) or a compile error skips that
#  mode with a warning instead of aborting the others.
# ============================================================================
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
GFX="${GFX:-$HOME/Documents/Arduino/libraries/Adafruit_GFX_Library}"
SHIM="$ROOT/tools/svggen/shim"
MODES=("${@:-A}") ; [ $# -eq 0 ] && MODES=(A B C)

if [ ! -f "$GFX/Adafruit_GFX.cpp" ]; then
  echo "Adafruit_GFX not found at: $GFX (set GFX=<path>)" >&2
  exit 1
fi

BUILD="$HERE/build"
CFG="$BUILD/cfg"
mkdir -p "$CFG"

# ---- BOARD_C config, with the neighbour copies (see header comment) --------
sed -e "s/#define BOARD_A [01]/#define BOARD_A 0/" \
    -e "s/#define BOARD_C [01]/#define BOARD_C 1/" \
    -e "s/#define BOARD_D [01]/#define BOARD_D 0/" \
    "$ROOT/config.h" > "$CFG/config.h"
cp "$ROOT/MyCanvas8.h" "$CFG/MyCanvas8.h"

# -O2 (the firmware's opt level) — the bench compares codec/canvas strategies,
# so both sides get the same optimizer. NO -DSVG_RENDER anywhere.
COMMON=(-std=c++17 -DARDUINO=10819 -O2 -I"$SHIM")

# Adafruit_GFX is board-agnostic: compile once, reuse for every mode.
if [ ! -f "$BUILD/gfx.o" ] || [ "$GFX/Adafruit_GFX.cpp" -nt "$BUILD/gfx.o" ]; then
  g++ "${COMMON[@]}" -I"$GFX" -c "$GFX/Adafruit_GFX.cpp" -o "$BUILD/gfx.o"
fi

BUILT=()
for M in "${MODES[@]}"; do
  case "$M" in
    A) IFLAGS=(-I"$CFG" -I"$ROOT" -I"$GFX" -I"$HERE") ;;
    B) IFLAGS=(-I"$CFG" -I"$ROOT" -I"$GFX" -I"$HERE")
       if [ ! -f "$HERE/PackRLE.h" ]; then echo "SKIP B: $HERE/PackRLE.h not written yet" >&2; continue; fi ;;
    C) # nano_shadow FIRST so its MyCanvas8.h wins over cfg's copy + the root one
       IFLAGS=(-I"$HERE/nano_shadow" -I"$CFG" -I"$ROOT" -I"$GFX" -I"$HERE")
       if [ ! -f "$HERE/PackRLE.h" ];               then echo "SKIP C: $HERE/PackRLE.h not written yet" >&2; continue; fi
       if [ ! -f "$HERE/nano_shadow/MyCanvas8.h" ]; then echo "SKIP C: $HERE/nano_shadow/MyCanvas8.h not written yet" >&2; continue; fi ;;
    *) echo "SKIP unknown mode '$M' (use A, B, C)" >&2; continue ;;
  esac
  echo "== building bench_$M ==" >&2
  if g++ "${COMMON[@]}" -DBENCH_MODE="$M" "${IFLAGS[@]}" \
         "$HERE/bench.cpp" "$BUILD/gfx.o" -o "$BUILD/bench_$M" 2> "$BUILD/bench_$M.err"; then
    rm -f "$BUILD/bench_$M.err"
    BUILT+=("$M")
  else
    echo "BUILD FAILED for mode $M — first errors:" >&2
    head -30 "$BUILD/bench_$M.err" >&2
  fi
done

# ---- run whatever built (each binary prints its markdown table) ------------
STATUS=0
for M in "${BUILT[@]}"; do
  echo
  "$BUILD/bench_$M" || { echo "RUN FAILED for mode $M" >&2; STATUS=1; }
done
[ ${#BUILT[@]} -gt 0 ] || { echo "nothing built" >&2; exit 1; }
exit $STATUS
