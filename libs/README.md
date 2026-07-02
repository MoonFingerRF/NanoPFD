# libs/ — reusable libraries extracted from NanoPFD

Everything performance-critical that isn't NanoPFD-specific lives here, so every board
this project supports — and future projects — inherit the optimizations by including a
header. All are header-only and dependency-light.

## packgfx — the graphics core

| file | what it is |
|---|---|
| [`packgfx/PackRLE.h`](packgfx/PackRLE.h) | Per-line RLE codec for 15-color 4-bit content: nibbles `0x0-0xE` are literal pixels, `0xF` escapes to a `[color][12-bit run]` token. **Provable worst case = flat packed size** (fixed 225 B slots at W=450), literal blocks copy verbatim (memcpy-class), word-at-a-time run scan, decoders straight to packed4 / 8-bit-via-LUT (runs become `memset`) / RGB565 pairs. Host self-test built in (`PRLE_TEST_MAIN`); heavy fuzz in `tools/gfxbench`. |
| [`packgfx/PackCanvas.h`](packgfx/PackCanvas.h) | An Adafruit_GFX palette canvas with three per-instance formats: classic 8-bit, 4-bit packed (half the RAM — what fits the PFD in internal SRAM next to WiFi+BLE), and 4-bit **dual-mode**: lines live as run-lists until scattered pixels demote them to flat (sticky across frames), so `fillScreen` is O(H), span fills are O(runs), and `encodeFrame()` emits PackRLE streams with no pixel scan for clean lines. Plus: rotation-matrix draws (compass cards), row-major `fillRect`, `textScale`. |

Device-measured design rules baked into PackCanvas (learned the hard way, see git
history): per-pixel run splicing is 10-20x too slow on Xtensa — only line spans splice,
pixels explode the line; exploded lines start the next frame flat (sticky) or the
explode churn eats the winnings; and PackRLE.h pins `-O2` codegen because Arduino's
`-Os` won't flatten the nibble writer.

## rm690b0 — AMOLED panel driver

[`rm690b0/RM690B0.h`](rm690b0/RM690B0.h) — minimal ESP32 QSPI driver for RM690B0-class
AMOLEDs (LilyGO T4-S3 etc.): proven init sequence, RGB332 8-bpp mode, manual-CS RAM
streaming, register access. Encodes the bring-up landmines: polling transfers only
(queued QSPI DMA never completes on this panel), GPIO-matrix ~40 MHz effective clock.

## sy6970 — charger PMIC essentials

[`sy6970/SY6970.h`](sy6970/SY6970.h) — the three calls that matter on SY6970/BQ25896
boards: `disableWatchdog()` (else the panel rail resets every ~40 s), `enableBatteryADC()`,
`readVbat()`.
