# PackGFX bench results (host, SPEC §5)

Generated from `build.sh A B C` output (2026-07-02). Workload: 180 frames, heading
0→358° (rotating map = worst case), ±roll/±pitch wobble, airspeed 60↔120 kt triangle +
altitude sweep. Region sizes: BOARD_C combined 480×640 — PFD 480×360, ND 480×319.
Host: macOS g++ -O2 (the firmware's opt level). All timings ms/frame, mean over the sweep
(min/max in parentheses).

**Correctness:** all 180 frames pixel-exact in every mode (each region's stream decoded
back to flat 4-bit and memcmp'd against the canvas — hard-fail check), and the FNV-1a
flat-4-bit content hashes are identical across all three binaries
(PFD `45341f5b0655d732`, ND `5421fa29fc213257`) — modes A, B, and C render and encode the
exact same pixels. The §4 fuzz suite (`run_tests.sh`) is green: 64,512,617 checks at -O2
plus a full ASan+UBSan pass.

## Main table — draw / encode / total per frame

| config | PFD draw | PFD encode | ND draw | ND encode | frame total | fps-equiv (host) |
|---|---|---|---|---|---|---|
| **A** — 8-bit `MyCanvas8` + RLE332 (today's BOARD_D model) | 0.216 (0.179/0.426) | 0.058 (0.043/0.116) | 0.072 (0.047/1.370) | 0.096 (0.076/0.186) | **0.442** | 2262 |
| **B** — real `MyCanvas8` packed4 + `prle_encode_flat` | 0.203 (0.188/0.297) | 0.069 (0.057/0.108) | 0.070 (0.057/0.475) | 0.123 (0.106/0.207) | **0.464** | 2154 |
| **C** — NanoCanvas dual-mode + `encodeFrame` | 2.726 (2.344/6.553) | 0.075 (0.059/0.169) | 0.417 (0.349/1.720) | 0.058 (0.046/0.102) | **3.276** | 305 |

Encoded stream sizes (identical for B and C — `prle_encode_runs` and `prle_encode_flat`
are byte-identical by construction, verified per frame):

| config | PFD enc KB/frame | vs packed-flat canvas | ND enc KB/frame | vs packed-flat canvas |
|---|---|---|---|---|
| A (RLE332, 8-bit wire) | 16.2 | 9.6% of 168.8 KB (8-bit) | 21.2 | 14.2% of 149.5 KB (8-bit) |
| B / C (PackRLE) | 12.7 | 15.0% of 84.4 KB | 15.6 | 20.9% of 74.8 KB |

PackRLE streams are 22–26% smaller than RLE332's in absolute bytes (12.7 vs 16.2 KB PFD,
15.6 vs 21.2 KB ND) while the comp slot stride halves.

## Encoded line sizes vs the fixed slot stride

Bench width is 480 px, so the slots are `PRLE_STRIDE(480)` = **240 B** (vs
`RLE332_MAX_BYTES(480)` = 485 B). At BOARD_D's real 450-px width the same formulas give
the familiar **225 B vs 455 B** — the ratios below transfer directly.

| config | region | mean B/line | max B/line | max as % of slot |
|---|---|---|---|---|
| A (RLE332, 485 B slots) | PFD | 46.0 | 186 | 38.4% |
| A | ND | 68.0 | 220 | 45.4% |
| B / C (PackRLE, 240 B slots) | PFD | 36.1 | 120 | 50.0% |
| B / C | ND | 50.1 | 188 | 78.3% |

The PackRLE worst case is provably ≤ the 240 B stride (asserted on every line of every
frame, plus 120k fuzz iterations); the worst line this workload produced used 78.3% of the
slot. Comp buffers shrink 485→240 B/line (455→225 at W=450): for BOARD_D's 2×600-line comp
arrays that is 546,000 → 270,000 B of PSRAM.

## Mode C line-mode stats (at finalize; FLAT lines = RUN_CAP explodes + raw-poke flattens)

| region | RUNS lines % | mean runs per RUNS-line | FLAT lines/frame (of region H) |
|---|---|---|---|
| PFD | 0.0% | 0.0 | 360.0 / 360 |
| ND | 88.5% | 30.3 | 36.6 / 319 |

The PFD's 0% RUNS is not splice failure — it is the attitude sampler, which pokes the raw
buffer via `getBuffer()` mid-draw; by the compatibility contract that flattens **all** 360
lines every frame, so the PFD never reaches finalize with run-lists. The ND (scattered-pixel
map, the workload PackGFX was most worried about) keeps 88.5% of lines in RUNS form at
~30 runs/line, and only ~37 lines/frame (11.5%) explode/flatten — and its encode drops from
0.123 ms (B, flat scan) to 0.058 ms (C, `prle_encode_runs`), a 2.1× encode win.

## BOARD_C composite model (canvas → RGB565 framebuffer)

Identical fb output verified by memcmp every frame (flat `gComboLUT` byte-loop vs
`prle_decode_lut32` from the encoded streams).

| region | flat byte-loop ms | canvas bytes read/frame | `prle_decode_lut32` ms | bytes read/frame | read ratio |
|---|---|---|---|---|---|
| PFD | 0.018 | 86,400 | 0.049 | 12,979 | 15.0% |
| ND | 0.015 | 76,560 | 0.087 | 15,982 | 20.9% |

Host wall-time favors the dumb byte-loop by ~3–6× (it is a pure L1-resident table walk);
**canvas bytes READ is the honest device metric** — on BOARD_C the source canvas and the
framebuffer live in PSRAM that the LCD_CAM DMA is scanning continuously, so cutting the
read side to 15–21% is real relief even though the 614 KB RGB565 framebuffer *write* and
the scan-out itself (the actual ~12.8 fps wall, SPEC §1) are untouched.

## Interpretation — what these HOST numbers do and do not mean

**What holds on device:** pixel-exactness, the encoded-size numbers, the ≤-stride bound,
the line-mode statistics, and the bytes-read ratios are all *content* properties, not
timing — they transfer exactly. The encode-side conclusion also transfers in direction:
PackRLE streams are smaller than RLE332's from a canvas half the size, and mode C makes
the ND encode near-free (88.5% of lines finalize as run-lists).

**What does not:** absolute times and ratios between draw strategies. The host has GHz
cores, huge caches, and no PSRAM; SPEC §1's measured context says BOARD_D PFD draw is
MEMORY-bound (39 ms internal vs 59 ms PSRAM) and ND draw COMPUTE-bound (37 ms either way),
while the host sees none of that memory wall — so mode B's "draw ≈ mode A" here
*understates* the device win of halving canvas traffic, and the composite host times
*overstate* the byte-loop's advantage (no LCD_CAM contention on the host).

**The honest mode C finding:** on this workload dual-mode draw costs 12.6× mode B on the
PFD (2.726 vs 0.203 ms) because the attitude poke's full-canvas flatten forces every line
through splice-then-explode with zero payoff, and 6× on the ND (0.417 vs 0.070 ms) because
scattered map pixels pay per-pixel splice costs before exploding. Host splice cost will
shrink relative to draw on the S3 (device draw is memory-bound; splices touch 96 B
run-lists instead of 240 B slots), but the direction is clear: **dual-mode only pays where
lines stay clean and raw-buffer pokes are fenced with `flatten(y0,y1)`** — i.e. the ND
encode path and span-heavy content, not the PFD as currently drawn. Mode B (4-bit flat +
`prle_encode_flat`) is the safe across-the-board step: same draw cost as today at half the
RAM and 22–26% smaller streams. See INTEGRATION.md for the per-board rollout order.
