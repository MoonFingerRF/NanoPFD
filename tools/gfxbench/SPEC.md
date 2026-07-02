# PackGFX — 15-color packed-RLE graphics library (prototype spec)

Goal: ONE graphics library for all NanoPFD canvases and displays, built around a 4-bit
(2 px/byte) palette canvas with **15 usable colors (0x0–0xE)** and nibble **0xF as an RLE
escape code**. The library keeps lines in a run-list form while they are "clean" (span
content) and transparently falls back to flat packed nibbles when content gets scattered,
so drawing fuses most of the RLE *encode* into the draw itself, span primitives cost
O(runs), and the flat fallback is never worse than today's packed4 canvas.

This directory is a **host-only prototype + benchmark** (like `tools/svggen`): nothing here
is compiled into the firmware. The benchmark runs the REAL renderers
(`instrument_drawer.ino`) on the host against the real `MyCanvas8` and against the new
canvas, and measures draw / encode / total, plus pixel-exactness.

Repo root: `~/Documents/Claude Playground/InstrumentPanel`
(everything below is relative to it; the palette is `NUM_COLORS == 15`, `config.h:508-523`).

---

## 1. Why (measured context — do not re-litigate, these are hardware-measured)

- **BOARD_C** (2.8B, RGB ST7701S): both canvases are already 4-bit packed. Composite =
  `gComboLUT[256]`: one packed byte (2 px) → one 32-bit store of two RGB565 pixels into a
  ~600 KB PSRAM framebuffer, which the LCD_CAM peripheral hardware-DMA-scans to the panel
  continuously. PSRAM-bandwidth-bound at ~12.8 fps; the framebuffer itself cannot be
  compressed (hardware scans raw RGB565). Expect only the canvas-READ side of composite to
  improve from RLE lines. Be honest about this in results.
- **BOARD_D** (LilyGO T4-S3, RM690B0 QSPI): canvases are 8-bit today. Pipeline: draw →
  per-line RLE (`RLE332.h`, fused palette→RGB332) into fixed 455 B/line slots → decode into
  an internal bounce buffer → QSPI polling-DMA push. ~20 fps with the PFD canvas in
  internal SRAM; ~12 fps when WiFi RID forces it to PSRAM (`CombinedDisplayAmoled.ino:265`).
  PFD draw is MEMORY-bound (39 ms internal vs 59 ms PSRAM); ND draw is COMPUTE-bound
  (37 ms either RAM). Encode is ~15 ms/region after the word-at-a-time optimization.
  **This is the primary target**: 4-bit halves canvas RAM (PFD 148→74 KB, ND 135→68 KB;
  largest contiguous internal block with WiFi on ≈ 110 KB) and halves memory traffic; the
  dual-mode canvas kills the encode for clean lines.
- **BOARD_A** (dual SPI ST7789): 8-bit canvases, `writeIndexedPixels()` converts idx→RGB565
  in 1 KB chunks overlapped with the SPI DMA. SPI-wire-bound; fps will not change. The
  library must still be *correct* there (rotations 1/2 + the compass rotation matrix).
- Known cost of 4-bit (from `MyCanvas8.h` header): scattered single-pixel writes are ~2×
  slower (nibble read-modify-write). The ND map is scattered-pixel heavy. The bench MUST
  quantify this (8-bit vs 4-bit flat vs dual-mode on the real ND).

## 2. PackRLE line format (the "16th color" escape)

A line of W pixels encodes as a **nibble stream**, MSB-first within each byte (matches the
packed4 convention: even pixel index → HIGH nibble).

- Nibble `0x0`–`0xE`: **literal** — one pixel of that palette color.
- Nibble `0xF`: **escape**. The next 4 nibbles (2 bytes) are:
  `[c][n2][n1][n0]` → a **run** of `N = (n2<<8)|(n1<<4)|n0` pixels of color `c` (c ≤ 0xE).
  N is 12 bits (1..4095); max line is 640 px so no bias is needed.
  `c == 0xF` after an escape is **reserved** (future extension); the decoder must reject it.
- Encoder rule: emit a run token only when the run length ≥ **MIN_RUN = 6** (a token costs
  5 nibbles; literals cost 1/px). Shorter runs are emitted as literals.
  ⇒ encoded nibbles ≤ W always ⇒ **worst case = exactly `ceil(W/2)` bytes = flat packed4
  size, zero overhead**. Fixed per-line slot stride: `PRLE_STRIDE(W) = ((W)+1)/2`.
  (Compare `RLE332_MAX_BYTES(450) = 455`; this is 225 — comp buffers halve too.)
- A trailing odd nibble pads with 0; the decoder stops after W pixels.

### PackRLE.h API (C, header-only, no allocation; mirror RLE332.h conventions)

```c
#define PRLE_STRIDE(w)   (((w) + 1) >> 1)
// Encode one FLAT packed4 line (2 px/byte, even-x-high) -> escape stream. Returns bytes.
// MUST scan word-at-a-time: byte == (c<<4)|c is a 2-px solid; detect solid spans with
// aligned 32-bit loads vs a broadcast word (byte-step to 4-alignment first — Xtensa traps
// unaligned loads; see RLE332.h rle332_encode_indexed for the proven pattern).
size_t prle_encode_flat(const uint8_t *flat, int w, uint8_t *out);
// Encode a run-list (see §3) -> escape stream. Runs shorter than MIN_RUN emit literals.
size_t prle_encode_runs(const uint16_t *runs, int nRuns, int w, uint8_t *out);
// Decoders. Return false on malformed input (escape+0xF, overrun, N==0).
bool prle_decode_flat (const uint8_t *enc, size_t nb, int w, uint8_t *flat);          // -> packed4
bool prle_decode_lut8 (const uint8_t *enc, size_t nb, int w, uint8_t *out,            // -> 8-bit
                       const uint8_t lut[16]);                                        //   (RGB332 push)
bool prle_decode_lut32(const uint8_t *enc, size_t nb, int w, uint32_t *out,           // -> RGB565 pairs
                       const uint32_t comboLut[256]);                                 //   (BOARD_C fb)
```

`prle_decode_lut8` is the BOARD_D bounce-decode replacement (runs → `memset(lut[c])`);
`prle_decode_lut32` is the BOARD_C composite replacement (runs → 32-bit fill of
`comboLut[(c<<4)|c]`, with care at odd-x run boundaries where a byte mixes two colors).

## 3. NanoCanvas — dual-mode per-line canvas (drop-in `MyCanvas8`)

File: `tools/gfxbench/nano_shadow/MyCanvas8.h` — defines **`class MyCanvas8`** with the
same public surface as the real one (read `/MyCanvas8.h`, the `BOARD_C||BOARD_D` branch:
`packed4`, `putNib`, `drawPixel`, `fastDrawPixel`, `writePixel`, `drawFastHLine`,
`drawFastVLine`, `fillScreen`, `useBuffer`, `setRotationMatrix`/`identity`, `textScale`,
`setTextSize`, `bufBytes`), so the bench (and later the firmware) selects it purely by
include path. Subclass `GFXcanvas8` the same way. When `packed4 == false` behave exactly
like the original 8-bit canvas (delegate); dual-mode applies to `packed4 == true`.

Storage: the caller-provided buffer (`useBuffer`) is H fixed slots of `PRLE_STRIDE(W)`
bytes — **the same total size and layout as a flat packed4 canvas** (so `getBuffer()`
compatibility below works). Small side arrays (internal, ~4 B/line): per-line
`mode` (RUNS | FLAT) and `runCount`.

Per-line modes:
- **RUNS**: the slot holds a sorted run-list: `uint16_t` entries `(x_start << 4) | color`,
  ends implicit at the next entry / W. `fillScreen(c)` → every line = 1 run, O(H).
  - Span write (`drawFastHLine`, and `fillRect` via it): splice `[x0,x1)+color` into the
    run list (find span, memmove tail, insert/merge; adjacent same-color runs merge).
  - `drawPixel`/`writePixel`: a 1-px splice (runs handle scattered pixels gracefully until
    the line gets busy).
  - `drawFastVLine`: per-line 1-px splices.
  - When a splice would push `runCount` past **RUN_CAP = 48** (96 B of the ≥225 B slot):
    **explode** the line — render the run list to flat packed nibbles (build in a stack
    temp of PRLE_STRIDE(max W) bytes, memcpy into the slot), mode = FLAT. This is the
    self-tuning fallback: scattered-heavy lines (ND map, text rows) become flat and never
    pay splice costs again this frame.
- **FLAT**: the slot holds packed4 nibbles; all ops behave exactly like today's packed4
  fast paths (nibble memset spans, inline nibble writes).

Compatibility escape hatches (required — the firmware pokes raw buffers):
- `uint8_t *getBuffer()` (and any raw access): **flatten ALL lines first**, then return the
  base pointer — layout is then byte-identical to a flat packed4 canvas. Also provide
  `void flatten(int y0, int y1)` so the attitude sampler (which pokes columns via
  `getBuffer()` in `instrument_drawer.ino` — see the `#if BOARD_C` packed4 branch) can
  flatten only its rows. NOTE: after external raw writes the side-state must mark those
  lines FLAT (flatten does this; document that raw pokes require a prior flatten call).
- Frame finalize (replaces BOARD_D's `amoEncodeRegion` and any encode pass):
  `void encodeFrame(uint8_t *comp, uint16_t *lineLen, size_t stride, int y0, int y1)` —
  RUNS lines → `prle_encode_runs` (near-free); FLAT lines → `prle_encode_flat`
  (word-at-a-time). Also `bool lineIsRuns(y)` + `int lineRuns(y)` for bench stats.
- Rotation: `identity==false` (compass tick matrix) routes through the same transformed
  drawPixel logic as the original. `rotation != 0` (BOARD_A) may stay on the base-class
  fallback paths — correctness required, speed not.

## 4. Fuzz / correctness tests (`test_packrle.cpp`)

1. Codec roundtrip: random 15-color lines (mixed solid spans + noise, widths 1..640
   including odd), `prle_encode_flat` → `prle_decode_flat` == input; encoded size ≤
   `PRLE_STRIDE(w)` ALWAYS (assert, 1e5+ iterations); `prle_decode_lut8/lut32` match a
   reference per-pixel conversion; malformed streams rejected (escape+0xF, truncation).
2. Canvas equivalence: random op sequences (fillScreen / H/V lines / fillRect / drawPixel /
   text-like pixel storms / rotation-matrix pixels, random colors 0..14, random clipping —
   including out-of-bounds coords) applied identically to the REAL `MyCanvas8` (packed4)
   and to NanoCanvas; after each frame, flatten NanoCanvas and memcmp buffers — must be
   byte-identical. Then encodeFrame → decode → identical again. 1e4+ frames.
   (Compile the real MyCanvas8 with `-I tools/svggen/shim` + Adafruit_GFX, BOARD_C config,
   NO `-DSVG_RENDER` — same recipe as the bench, §5.)

## 5. Benchmark (`bench.cpp` + `build.sh`)

Compile the REAL renderers on the host exactly like `tools/svggen` does (read
`tools/svggen/build.sh` + the end of `tools/svggen/svggen.cpp` for the recipe: Arduino shim
in `tools/svggen/shim`, Adafruit_GFX from `~/Documents/Arduino/libraries/Adafruit_GFX_Library`,
`#include "instrument_drawer.ino"` after defining the globals it needs — copy svggen's
global definitions and representative `state` setup, including `generate_inc_map`) — but
**without `-DSVG_RENDER`** (we want the real pixel paths, including the packed4 attitude
poke) and under the repo's BOARD_C config (480×640 combined; closest real workload with
full packed4 support — results transfer to BOARD_D's 450×600).

Three configs, selected by include path / a `-DBENCH_MODE=`:
- **A (today's BOARD_D model)**: 8-bit `MyCanvas8` (packed4=false) draw + `RLE332.h`
  `rle332_encode_indexed` per line (identity LUT is fine).
- **B (4-bit flat)**: real `MyCanvas8` packed4=true draw + `prle_encode_flat` per line.
- **C (dual-mode)**: NanoCanvas (shadow include) draw + `encodeFrame`.

Workload: ~180 frames sweeping heading 0→358° (rotating map = worst case), pitch/roll
wobble, airspeed 60↔120 + altitude sweep (moving tapes + V-speed markers). Each frame:
draw PFD (`drawHorizonDisplay`, showCompass=false) + ND (`drawNavigationDisplay`) then the
config's encode. Measure per region: draw µs, encode µs, total; and for C: % lines still
RUNS at finalize, explode count, mean runs/line. Verify **pixel-exactness every frame**:
decode each config's encoded output to flat 4-bit and memcmp against config B's canvas
(for A, pack its 8-bit buffer to nibbles first). Any mismatch = hard fail.
Secondary (BOARD_C model): composite bench — flat-4bit `gComboLUT`-style byte loop vs
`prle_decode_lut32` from C's streams into a fake RGB565 framebuffer; report time AND
canvas-bytes-read (the honest metric; host wall-time doesn't model PSRAM contention).

Output a markdown numbers table (RESULTS.md is written by the assembly step, not by hand).

## 6. Constraints

- Do NOT modify ANY existing firmware or tool file. All new files live under
  `tools/gfxbench/` (plus `tools/gfxbench/nano_shadow/MyCanvas8.h`).
- Header-only C/C++17, no heap in PackRLE.h; NanoCanvas may allocate its side arrays.
- Keep everything Xtensa-honest: no unaligned 32-bit loads, no `__builtin` that doesn't
  exist on xtensa-esp32s3 gcc; comment device-relevant costs where host timing lies
  (PSRAM contention, cache).
- Style: match the repo (dense comments explaining WHY, section banners).
