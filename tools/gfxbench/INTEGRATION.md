# PackGFX firmware integration analysis (per board)

Sources: `tools/gfxbench/SPEC.md`; the 2.8B-build memory file (measured numbers below are
hardware ground truth from it); `MyCanvas8.h`; `CombinedDisplayAmoled.ino` (BOARD_D);
`CombinedDisplay.ino` (BOARD_C); `InstrumentPanel.ino` (BOARD_A); `RLE332.h`; `config.h`;
`instrument_drawer.ino`. Read-only analysis — no firmware file was modified.

**Reality check vs the SPEC's premise (important, affects the plan):** the SPEC's §1 says
BOARD_D's canvases "are 8-bit today". The repo has moved: the BOARD_D **PFD canvas is
ALREADY 4-bit flat-packed in internal SRAM** (`CombinedDisplayAmoled.ino:281-288`,
`pfd.packed4 = true`, alloc `bufBytes(..., true)` MALLOC_CAP_INTERNAL, hardware-verified
12 → 20.5 fps with WiFi+BLE RID on). The still-8-bit piece on BOARD_D is the **ND canvas**
(PSRAM, `:292`). Likewise the attitude-poke gate is **already**
`#if (BOARD_C || BOARD_D)` (`instrument_drawer.ino:635`). So the NanoCanvas adoption on D
is: (1) PFD flat-packed4 → dual-mode (kills the unpack+encode pass), (2) ND 8-bit →
4-bit dual-mode, (3) RLE332 pipeline → PackRLE (`encodeFrame` + `prle_decode_lut8`),
(4) comp-slot stride 455 → 225. Part of the fps win the SPEC projected is already banked.

Geometry used throughout (`config.h`):

| | BOARD_D (T4-S3) | BOARD_C (2.8B) | BOARD_A (dual SPI) |
|---|---|---|---|
| Panel | 450×600 QSPI RM690B0 | 480×640 RGB ST7701S | 2× 280×240 ST7789 |
| PFD canvas | 450×338 (`PFD_REGION_H`) | 480×360 | 280×240 ×2 (dbl-buf) |
| ND canvas | 450×300 (`ND_CANVAS_H`, `ND_TOP`=300) | 480×319 (`ND_TOP`=321) | 280×240 ×2 |
| PFD rows composited/encoded | 300 (`ND_TOP`) | 321 | all |

---

## 1. BOARD_D adoption plan (the primary win)

### 1.1 Exact RAM math

Canvas buffers (`MyCanvas8::bufBytes`):

| Buffer | 8-bit | 4-bit | Where today |
|---|---|---|---|
| PFD 450×338 = 152,100 px | 152,100 B (148.5 KiB) | 76,050 B (74.3 KiB) | **already 4-bit, INTERNAL** |
| ND 450×300 = 135,000 px | 135,000 B (131.8 KiB) | 67,500 B (65.9 KiB) | 8-bit, PSRAM |

Compressed-frame slots (double-buffered, PSRAM, `CombinedDisplayAmoled.ino:298-299`):

| | Per-line slot | Per frame (600 rows) | ×2 buffers |
|---|---|---|---|
| Today: `AMO_LINE_STRIDE = RLE332_MAX_BYTES(450)` | 455 B | 273,000 B | 546,000 B |
| PackRLE: `PRLE_STRIDE(450)` | 225 B | 135,000 B | 270,000 B |

→ **saves 276,000 B (269.5 KiB) of PSRAM footprint.** (Not bandwidth: only `lineLen[y]`
bytes are ever written/read per line, and the encoded frame is ~28 KB either way. The win
is allocation headroom, and the worst-case slot is now *exactly* flat-packed4 size —
zero-overhead bound, vs RLE332's +5 B/line.)

Unchanged internal buffers: `gLineLen` 2×1,200 B, `gBounce` 36×450 = 16,200 B (the push
still decodes to 8-bit RGB332 for QSPI — `prle_decode_lut8` output is byte-for-byte what
`rle332_decode` produces today).

New NanoCanvas side arrays (~4 B/line: mode + runCount): PFD 338×4 ≈ 1,352 B + ND
300×4 ≈ 1,200 B ≈ **2.5 KiB internal total** — noise.

### 1.2 THE key question: what fits internal SRAM with WiFi RID on?

Ground truth (memory file): with WiFi up, the **largest contiguous internal block ≈
110 KB**, and internal SRAM is *contiguity*-limited, not total-free-limited (a 135 KB
alloc failed with 152–179 KB total free; there is exactly ONE large region).

- **PFD at 4-bit: 74.3 KiB < 110 KB → FITS.** This is not a projection — it is the
  shipped, hardware-verified configuration (AP + BLE RID + WiFi RID all on, PFD internal,
  iram ~51 KB free, stable). The 8-bit 148.5 KiB canvas did NOT fit and spilled to PSRAM;
  that spill was the entire 20 → 12 fps WiFi-RID penalty.
- **ND at 4-bit: 65.9 KiB → does NOT fit internal.** After the PFD takes 74.3 KiB out of
  the one ~110 KB region, ~36 KB of it remains; no second ≥66 KB contiguous region exists
  (historically none ≥110 KB existed even before the PFD alloc). **And it doesn't need
  to:** the ND draw is COMPUTE-bound — measured 37 ms with the ND canvas in internal SRAM
  and 37 ms in PSRAM, identical. ND stays in PSRAM by measurement, not by compromise.

### 1.3 Projected fps (arithmetic shown)

Per-core model from the render loop (`CombinedDisplayAmoled.ino:316-371`):
`frame ≈ max(core1, core0)`, where **core1** = push previous frame + PFD draw + PFD
encode, **core0** = ND draw + ND encode. Measured components: push ≈ 14 ms (QSPI polling
floor ~13, decode fused); PFD draw 39 ms internal / 59 ms PSRAM (8-bit era; 4-bit
internal draw+encode measured 33 ms); ND draw 37 ms; encode ≈ 15 ms/region pre-word-opt,
less after.

**Model calibration** (8-bit, WiFi RID on → PFD in PSRAM):
core1 = 14 + 59 + ~8 ≈ 81 ms; core0 = 37 + ~8 ≈ 45 ms → frame ≈ 81 ms → **12.3 fps** —
matches the measured ~12. Plain flight 8-bit: core1 = 14 + 33 = 47 ms; core0 ≈ 45 ms →
**~21 fps** — matches the measured ~20.

**With dual-mode NanoCanvas (4-bit PFD internal + 4-bit ND PSRAM + PackRLE):**

- core1 = 14 (push) + PFD draw+encode 28–33 ms. Basis: 33 ms is the measured 4-bit-flat
  figure *including* the unpack-to-8-bit + RLE332 scan (`amoEncodeRegion` packed path:
  300 lines × (450 B temp write + 450 B scan) ≈ 2–3 ms) and the full encode. NanoCanvas
  deletes the unpack, makes the span-drawn tape/sky/UI lines RUNS (encode near-free), and
  the ~225 attitude rows poked raw stay FLAT with a 225 B/line word scan (~half of
  today's 450 B/line). → **core1 ≈ 42–47 ms.**
- core0 = ND draw 37 ± 3 ms (4-bit RMW on scattered map pixels vs halved fillScreen +
  encode-read traffic — BOARD_C measured this same trade as a net WIN, 45 → 38 ms, but
  the bench must quantify it for D's PSRAM canvas; that is bench config B/C's job) +
  encodeFrame 4–8 ms (FLAT lines scan 225 B not 450 B; RUNS lines ≈ free) →
  **core0 ≈ 41–48 ms.**

Frame ≈ 45–48 ms:

- **(a) WiFi RID on: ~20–22 fps** (vs 12 in the SPEC's 8-bit baseline; vs 20.5 already
  shipped with flat packed4). Placement no longer depends on the radios at all.
- **(b) Plain flight: ~20–22 fps** (vs ~20 today) — the two cases converge because the
  PFD is internal either way.

Best case if encode → ~0 on both cores: core1 = 14 + ~28 = 42 ms, core0 ≈ 39 ms →
**~23 fps hard ceiling**, agreeing with the memory file's documented 20–23 ceiling (QSPI
push is pinned to core1; ND draw is a 37 ms compute floor). **Honest summary: NanoCanvas
on BOARD_D is worth ~+1–2 fps of encode headroom, −270 KiB PSRAM, and making the
WiFi-RID fps penalty structurally impossible — the 12→20 recovery itself is already
shipped via the flat packed4 PFD.**

---

## 2. Code changes BOARD_D needs

1. **Attitude-poke gate** (`instrument_drawer.ino:635`): already
   `#if (BOARD_C || BOARD_D) && !defined(SVG_RENDER)` — **no change needed** (the task's
   premise predates commit "finding 16"). What IS needed for dual-mode: the poke writes
   raw nibbles via `getBuffer()` (`:640-654`), so it must be preceded by
   `canvas->flatten(midPointY - ymaxRange, midPointY + ymaxRange + 1)` (which also marks
   those lines FLAT so the side-state stays truthful). Without it the poke scribbles over
   run-list bytes.
2. **mapLine's inline nibble write** (`instrument_drawer.ino:912-913`): the
   `c->putNib(x0, y0, col)` fast path is gated `#if BOARD_C && !defined(SVG_RENDER)` —
   **this one must become `(BOARD_C || BOARD_D)`** when the D ND canvas goes packed4.
   Also: NanoCanvas's `putNib` must be dual-mode-aware (a 1-px splice on RUNS lines, an
   inline nibble on FLAT), NOT a raw flat poke — callers treat it as "fast drawPixel".
3. **`amoEncodeRegion` → `encodeFrame`** (`CombinedDisplayAmoled.ino:204-224`): delete
   the function (including the 450 B `line8` unpack temp). `combinedTask:358` becomes
   `gCmbPfd->encodeFrame(gComp[cur], gLineLen[cur], PRLE_STRIDE(RGB_WIDTH), 0, ND_TOP)`;
   `ndDrawTask:321` becomes `gCmbNd->encodeFrame(..., ND_TOP, ND_TOP + ND_CANVAS_H)`
   (encodeFrame writes rows y0..y1 of the frame from the canvas's own lines; the two
   cores touch disjoint row ranges of the same `gComp[cur]` and their side arrays are
   per-canvas → no new race; the existing `gDrawBuf`-before-`gNdStart` ordering stands).
4. **`amoPushCompressed` decode** (`:236`): `rle332_decode(...)` →
   `prle_decode_lut8(comp + y*225, lineLen[y], RGB_WIDTH, gBounce + j*RGB_WIDTH, lut)`.
   The lut is today's `gIdx332` — but it is declared `uint8_t gIdx332[NUM_COLORS]` = 15
   entries (`:187`) and `prle_decode_lut8` takes `lut[16]`: **resize to 16** (pad entry
   15; nibble 0xF is the escape and is rejected as a literal, but don't hand the decoder
   an out-of-bounds table). Note the palette application moves from encode-time (fused in
   `rle332_encode_indexed`) to push-time — a palette edit (`gPaletteDirty`,
   `combinedTask:347`) now recolors whole frames atomically, which is strictly better;
   keep the rebuild on core1 before the push as today.
5. **Stride** (`:55, :181, :298-299, :305, :341`): every `AMO_LINE_STRIDE` (455) use
   becomes `PRLE_STRIDE(RGB_WIDTH)` (225). Delete the `AMO_LINE_STRIDE` macro entirely so
   any stale 455-stride arithmetic fails to compile instead of overrunning 225 B slots.
6. **ND canvas goes packed4** (`:269, :292-293`): `nd.packed4 = true`; alloc
   `bufBytes(RGB_WIDTH, ND_CANVAS_H, true)` (still PSRAM). Keep an `ND_PACKED4`-style
   config flag (as BOARD_C has) so it can be A/B'd on hardware — see risk 6.
7. **Remaining 1-byte/px assumptions found by grep** (all in `CombinedDisplayAmoled.ino`):
   - `ndDrawTask:321` passes `gCmbNd->getBuffer()` with implicit `RGB_WIDTH` row stride —
     replaced by `encodeFrame` (item 3), which also avoids `getBuffer()`'s flatten-all.
   - `COMBINED_TEST_PATTERN` block (`:335-346`) encodes with `rle332_encode` into
     455-B slots — rewrite with `prle_encode_flat` on a packed test line (or drop it).
   - `gBounce` sizing (`:302`) stays `AMO_PUSH_LPC * RGB_WIDTH` — decode output is
     still 8-bit RGB332.
   - `RLE332.h` include (`:28`) can go once the test pattern is converted.

---

## 3. BOARD_C: what changes, and the honest expectation

Today (`CombinedDisplay.ino`): both canvases are already 4-bit flat packed
(`CANVAS_FORCE_4BIT`/`ND_PACKED4`, `:253-274`); composite = `compositeRegion4`
(`:309-314`), one packed byte → one `gComboLUT[256]` load → one 32-bit RGB565 store into
the ~614 KiB PSRAM framebuffer, split across cores (`compositeNdRange`, `ND_SPLIT`).

Change: the composite reads each line's PackRLE stream via `prle_decode_lut32(enc, nb,
480, fbRow32, gComboLUT)` — runs become 32-bit fills of `comboLut[(c<<4)|c]` (with the
odd-x boundary handling inside the decoder) instead of 240 byte-loads per line. That
requires the ND/PFD *draw* side to produce encoded lines (NanoCanvas + `encodeFrame`, or
decode straight from RUNS line state); critically the composite must STOP reading
`getBuffer()` raw (`compositeNdRange:326` does `getBuffer() + bufBytes(...)` offset
arithmetic) — on a dual-mode canvas `getBuffer()` flattens every line first, which would
erase the RUNS benefit each frame. `ND_SPLIT` is a line boundary, so per-line decode
splits across cores exactly as today. `combineLutRebuild()`/`gPaletteDirty` unchanged.

**Expected effect, stated against the documented PSRAM-scan-out wall:** canvas-READ
bytes drop from ~150 KiB/frame (321×240 + 319×240) to roughly the encoded size
(~20–40 KiB), but the framebuffer WRITE is fixed at 614 KiB RGB565/frame and the LCD_CAM
scans that framebuffer out of PSRAM continuously (~13 MB/s, forever) — the composite is
PSRAM-write-latency/scan-contention bound (measured: the 2-px/uint32 rewrite gained
nothing; only *parallelizing* the writes helped). The framebuffer cannot be compressed
(hardware scans raw RGB565). **So expect ≤ ~0.5–1 fps from the composite change; the
~16.0–16.4 fps ceiling stands.** The real BOARD_C value of NanoCanvas is draw-side
(RUNS `fillScreen` = O(H) instead of a 75 KiB PSRAM memset on the ND, cheap span fills)
plus having ONE library across boards; report per-frame canvas-bytes-read (the honest
metric, per SPEC §5) rather than promising fps.

---

## 4. BOARD_A: correctness requirements only — and it should STAY 8-bit

**Recommendation: BOARD_A keeps 8-bit canvases (NanoCanvas `packed4 = false` delegate
path).** Justification:

- `blitIndexed()` (`InstrumentPanel.ino:199-205`) streams the raw canvas through
  `Arduino_TFT::writeIndexedPixels(buf, color_index, n)`, which **requires a contiguous
  8-bit index buffer** (it converts idx→RGB565 in 1 KB chunks overlapped with SPI DMA).
  A 4-bit canvas would need an unpack-to-bounce step inside the blit (extra CPU + a new
  buffer) or a modified Arduino_GFX — for zero benefit, because:
- BOARD_A is **SPI-wire-bound** (measured 38 / 13.5 fps unchanged by every draw-side
  optimization; the ND wall is the 40 MHz jumpered panel). Halving canvas RAM buys
  nothing: there is no radio/SRAM squeeze on this board and the wire carries RGB565
  regardless of canvas depth.
- The 4-bit paths under rotation 1/2 would all fall to base-class fallbacks anyway.

Correctness requirements the shared library MUST satisfy on BOARD_A:

1. `packed4 == false` behaves **byte-identically** to today's 8-bit `MyCanvas8`
   (SPEC §3 "delegate"), including the rot-0 direct-write fast paths and base-path
   fallbacks for `setRotation(2)` (PFD, `PFD_CANVAS_ROTATION`) and `setRotation(1)`
   (ND, `ND_CANVAS_ROTATION`) — speed is not required, identical pixels are.
2. The **rotation-matrix compass** (`setRotationMatrix` non-identity) must route H/V
   lines through the transformed `drawPixel` (the header's own comment records that
   bypassing it dropped the rotated compass ticks).
3. `useBuffer()` with externally-owned PSRAM buffers (ND double-buffering,
   `InstrumentPanel.ino:370-375`), `textScale`/`setTextSize`, and the attitude
   raw-buffer fast path for rot 2 (`instrument_drawer.ino:603-674`, the 8-bit branch)
   must keep working untouched.
4. Verified by: the gfxbench canvas-equivalence fuzz (random rotations + matrix pixels)
   plus a compile of the BOARD_A config and one eyes-on check of both panels.

---

## 5. Migration order + risk list

Order (each step lands alone, is revertible behind a flag, and — per the project rule
that no unverifiable display change ships — ends with the hardware check named):

| # | Step | Hardware verification required |
|---|---|---|
| 0 | Host proof: `test_packrle` fuzz + bench pixel-exactness + numbers (this directory) | none (host) |
| 1 | BOARD_C: swap in NanoCanvas with all lines forced FLAT (byte-identical to today's packed4; output path untouched) | eyes-on panel + fps telemetry unchanged + soak (glitch watch) |
| 2 | BOARD_D: PackRLE pipeline swap, still FLAT-only — stride 455→225, `encodeFrame`, `prle_decode_lut8` push | eyes-on panel (pixel-identical expected), draw/nd_draw/blit telemetry, RID + AP still up, soak |
| 3 | BOARD_D: enable RUNS dual-mode — PFD first (with the pre-poke `flatten`), then ND→4-bit (putNib gate change) | eyes-on attitude horizon + map, fps + explode/`lineIsRuns` telemetry, soak |
| 4 | BOARD_C: composite via `prle_decode_lut32` (optional, behind a flag, honest ~0 expectation) | eyes-on + fps A/B + glitch soak |
| 5 | BOARD_A: adopt the shared header, `packed4=false`; STAYS 8-bit | compile all 3 boards; eyes-on both panels once |

Risks (what breaks / how it shows / mitigation):

1. **Raw pokes on RUNS lines** (attitude sampler `instrument_drawer.ino:640-654`, `putNib`
   at `:913`, any future `getBuffer()` writer). Breaks: run-list bytes get overwritten as
   if flat. Shows: garbage bands inside the attitude circle / on map rows. Mitigation:
   `flatten(y0,y1)` before every raw poke; `getBuffer()` flattens all; dual-mode `putNib`
   is a real pixel op; the bench compiles the REAL drawers so the poke pattern is in the
   equivalence fuzz; debug assert `!lineIsRuns(y)` after pokes.
2. **Palette growth past 15 colors.** Nibble 0xF is the RLE escape; a 16th palette index
   silently corrupts every stream. Shows: frame-wide garbage after an innocent palette
   commit. Mitigation: `static_assert(NUM_COLORS <= 15)` next to `PRLE` use; decoder
   rejects escape+0xF (malformed) rather than misrendering.
3. **Stride mismatch 455 vs 225.** Any stale `AMO_LINE_STRIDE` arithmetic overruns the
   halved slots. Shows: heap corruption / LoadProhibited panics or vertically shifted
   lines. Mitigation: delete the old macro (compile error on stale refs); runtime assert
   `lineLen[y] <= PRLE_STRIDE(w)` in debug; step 2 is FLAT-only so any corruption is
   attributable to the codec/stride alone.
4. **`gIdx332[15]` vs `lut[16]`.** OOB read if a malformed stream indexes 0xF before
   rejection. Shows: (at worst) one wrong-colored run. Mitigation: declare the table
   `[16]`, pad the last entry.
5. **Two-core encode into one comp buffer.** Breaks if PackRLE/NanoCanvas keeps ANY
   shared static/temp state. Shows: intermittent single-line garbage, worse under load.
   Mitigation: PackRLE is stateless header-only (SPEC constraint: no heap, no statics);
   side arrays are per-canvas and each canvas is single-core (PFD=core1, ND=core0);
   review + soak.
6. **ND 4-bit RMW slowdown on BOARD_D** (scattered map pixels = PSRAM read-modify-write).
   Breaks: `nd_draw` exceeds core1's ~47 ms → fps under 20. Shows: nd_draw telemetry.
   Mitigation: bench configs A/B/C quantify it BEFORE flashing (SPEC §1 explicitly
   requires this); ship the ND format behind a flag with the 8-bit + RLE332 path retained
   for rollback (BOARD_C's measured result — net win — suggests it will be fine, but its
   canvas is read back by the composite each frame; D's is only encode-read, a weaker
   saving, so don't assume).
7. **RUN_CAP splice churn.** Pathological scattered writes pay O(runs) memmove per pixel
   until the line explodes to FLAT. Shows: per-frame draw-time spikes → visible chop
   (unacceptable on a flight instrument, cf. the sensor-starvation lesson). Mitigation:
   bench reports %RUNS/explodes/mean-runs; tune RUN_CAP; a line never returns to RUNS
   mid-frame (explode is one-way per frame), bounding worst-case cost.
8. **BOARD_C glitch sensitivity.** Any change in per-frame PSRAM traffic timing has
   historically moved the LCD_CAM-starvation glitch threshold. Shows: sync loss /
   "repeating fragments" garbage. Mitigation: keep pclk 9 MHz; every C step gets an
   eyes-on soak; single-flag revert.
9. **BOARD_A collateral via the shared header.** Breaks: subtle divergence in the 8-bit
   delegate or rotation fallbacks. Shows: misplaced compass ticks/text on the dual build.
   Mitigation: keep the existing `#else` 8-bit branch (BOARD_A never sees the dual-mode
   class), or prove byte-identity via the rot1/2 + matrix fuzz; compile all three configs
   every step (precedent: A/C/D all compile clean on shared changes).
10. **Silent PSRAM fallback.** `heap_caps_malloc(..., MALLOC_CAP_INTERNAL)` failing falls
    back to PSRAM and quietly halves PFD fps. Shows: only in fps/draw telemetry.
    Mitigation: keep the `esp_ptr_internal()` boot log (`CombinedDisplayAmoled.ino:304-307`)
    and check it after every flash.
11. **Palette-edit timing moves to decode.** Not a regression (whole-frame-atomic
    recolor is better than today's encode-fused half-frames), but the `amoRebuildPalette`
    call must stay on core1 before the push, never concurrent with it. Shows: one
    transiently miscolored frame. Mitigation: keep today's `gPaletteDirty` ordering.

Every step that touches what the panel shows (1–5) requires eyes-on hardware
verification; host pixel-exactness bounds the *logic* risk but host timing says nothing
about PSRAM contention, LCD_CAM starvation, or cross-core races — those only show on the
device.
