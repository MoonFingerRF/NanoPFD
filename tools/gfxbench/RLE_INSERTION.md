# RLE_INSERTION — fast single-pixel insertion into the NanoCanvas run-lists

Research + microbenchmark for SPEC.md §3: what is the fastest way for a RUNS-mode line
(sorted `uint16 (x<<4)|color` start-coded entries, fixed 225–320 B slot, RUN_CAP explode
to flat nibbles) to absorb the pixel workloads that hammer it — (a) moving-map Bresenham
diagonals, (b) text glyph clusters, (c) dotted circles, (d) span fills?

Benchmark: `rle_insert_bench.cpp` (self-contained, host-only).
Build/run: `g++ -O2 -std=c++17 -o build/rle_insert_bench rle_insert_bench.cpp && ./build/rle_insert_bench`
Cap sweep: rebuild with `-DRUN_CAP_OVERRIDE=n`.

**TL;DR: replace the per-pixel rebuild-splice with an in-place memmove insert + per-line
finger, and raise RUN_CAP from 48 to 64. That is ~1.7× faster draw than today's splice,
beats always-flat on total frame cost (0.126 vs 0.163 ms/frame host), and needs 1 byte/line
of extra state. Flat DOES win raw insertion for the map trace by 4× — runs only win the
frame because they kill the encode/finalize pass; on a target with no encode pass and no
run-aware consumer, explode-to-flat is the right answer for map-heavy lines, which is
exactly what the cap already does per-line.**

---

## 1. Research: what real rasterizers/compositors do

The consistent industry pattern: **nobody random-inserts into an RLE/span structure at
per-pixel rate.** Production code either (i) batches unsorted events per scanline and
merges once per sweep, or (ii) keeps the mutable surface flat and treats RLE purely as an
output/scanout format. The NanoCanvas dual-mode design (runs while clean, explode when
scattered) is the standard compromise between the two; the open question was only the
splice mechanics, answered by the benchmark in §2.

| Option | Used by | Insert cost | Merge/finalize cost | 32-bit MCU cache behavior |
|---|---|---|---|---|
| **Staging buffer per scanline, merge at sweep** | FreeType smooth rasterizer ("cells" in scanline buckets, sorted lazily — the bucket scheme alone was a documented 1.25× speedup), AGG scanline containers, stb_truetype v2 (per-scanline coverage accumulation, one pass at flush) | O(1) append | O(k·sort + n + k) per dirty line per frame | Best write behavior: sequential 2 B appends, no read-modify of the structure until flush; flush is one linear pass |
| **Whole-structure batch merge** | pixman / X11 regions (y-x banded rectangles; every operation is a two-pointer band merge building a NEW region in O(n+m); point-insert doesn't exist in the API) | n/a (no point ops) | O(n+m) | Sequential both sides; the lesson is "batch, never poke" |
| **Sorted span list + insertion clipping** | S-buffers (Paul Nettle's FAQ; 90s software renderers) — per-scanline sorted span lists | O(n) search + splice | none | Historically the insertion routine was the acknowledged bottleneck and complexity sink; consensus: wins for long spans / low fragmentation, loses to plain framebuffer writes when fragmented — the explode heuristic is this lesson codified |
| **Gap buffer** | Emacs & co. (text editing) | O(1) at gap, O(distance) to move gap | none | Contiguous, cache-friendly; pays off when edits are local (glyph clusters), degenerates to memmove-per-op under random access (map pixels) |
| **Finger/cursor caching on a sorted array** | classic finger-search; AGG's "current cell" is the same idea | O(d) search from last position + O(n−i) memmove | none | At n ≤ 48 uint16 (96 B = 3–6 cache lines) both search and tail memmove stay in L1/SRAM; the structure is so small that asymptotics barely matter — constants win |
| **Always-flat + RLE only at the edge** | virtually every embedded GUI / console framebuffer (RLE sprites get decoded INTO flat targets; HAM/copper tricks rely on ordered generation, not random insert) | O(1) nibble RMW | none | Cheapest possible insert; pays full-canvas clear + full-scan encode/scanout every frame regardless of content |

Sources: [FreeType ft2-raster (spans)](http://freetype.org/freetype2/docs/reference/ft2-raster.html),
[freetype2 docs/raster.txt](https://github.com/arrayfire/freetype2/blob/master/docs/raster.txt),
[stb_truetype rasterizer notes](https://nothings.org/gamedev/rasterize/),
[AGG scanline containers](https://agg.sourceforge.net/antigrain.com/doc/scanlines/scanlines.agdoc.html),
[Haiku on AGG internals](https://www.haiku-os.org/documents/dev/painter_and_how_agg_works/),
[pixman-region.c](https://cgit.freedesktop.org/pixman/tree/pixman/pixman-region.c),
[cairo regions](https://www.cairographics.org/manual/cairo-Regions.html),
[Mozilla y-x banded regions](https://bugzilla.mozilla.org/show_bug.cgi?id=845874),
[S-Buffer FAQ](https://gamedev.net/tutorials/programming/graphics/s-buffer-faq-r668/),
[gap buffers vs ropes](https://coredumped.dev/2023/08/09/text-showdown-gap-buffers-vs-ropes/).

## 2. Microbenchmark

W=640, H=600, stride 320 B, RUN_CAP=48 (default), 200 frames, fixed RNG seed. Per mixed
frame: ~6.3k map px (70 Bresenham segments, len 50–150, rotating), ~1.9k text px (10 label
rows × 12 glyphs of 5×7 @45% fill), ~435 dotted-circle px, 40 spans (6 rect groups early +
10 late over the map), 1 clear. Six strategies replay identical op traces:

- **A fw-splice** — today's NanoCanvas `splice()`: full rebuild into a stack temp per pixel (control #2)
- **B naive** — in-place sorted insert, linear search from 0, tail memmove (−2..+2 entries)
- **C finger** — B + per-line cached run index, bidirectional search from it (+1 B/line)
- **D gap buffer** — gap at last edit, O(1) edits at gap, O(distance) gap moves (+100 B/line, would fit in-slot)
- **E staging log** — O(1) append to a per-line pixel log (same uint16 format; 110 entries =
  exactly the slot bytes above the 48-entry run region → zero extra RAM on device), merged
  into runs at finalize / on span / on overflow
- **F always-flat** — direct nibble writes, i.e. today's packed4 canvas ("explode immediately", control #1)

**Correctness:** every strategy, every trace, every frame is flattened and memcmp'd against
a per-pixel reference canvas, and all six must produce identical PackRLE encoded byte
counts. All pass (6 strategies × 5 traces × 200 frames).

**Phases:** draw (clear + all ops) | finalize (E's log flush; zero for others) | encode
(PackRLE-format: RUNS lines O(runs), FLAT lines word-at-a-time scan — the downstream cost
the runs representation exists to kill; omitting it would flatter F).

### Mixed frame (8589 px + 40 spans/frame, host, min of 3 reps, RUN_CAP=48)

| strategy | draw ms/f | finalize ms/f | encode ms/f | TOTAL ms/f | ns/px-op | %RUNS lines | explodes/f |
|---|---|---|---|---|---|---|---|
| A fw-splice (today's NanoCanvas) | 0.160 | — | 0.054 | **0.214** | 18.6 | 93.1% | 41.3 |
| B naive memmove insert | 0.122 | — | 0.055 | **0.177** | 14.1 | 93.1% | 41.3 |
| C finger + memmove insert | 0.104 | — | 0.057 | **0.160** | 12.1 | 93.1% | 41.3 |
| D gap buffer @ last edit | 0.100 | — | 0.067 | **0.167** | 11.7 | 93.1% | 41.3 |
| E staging log → merge @finalize | 0.024 | 0.103 | 0.059 | **0.187** | 14.8 | 93.1% | 41.3 |
| F always-flat nibbles (today's packed4) | 0.020 | — | 0.160 | **0.181** | 2.3 | 0% | 0 |

### Per-workload insertion cost (draw+finalize, ns/pixel-op; spans = ns/span)

| strategy | (a) map | (b) text | (c) dots | (d) spans |
|---|---|---|---|---|
| A fw-splice | 14.7 | 22.6 | 13.1 | 16.3 |
| B naive | 9.5 | 17.5 | 8.1 | 16.7 |
| C finger | 8.7 | 9.8 | 7.8 | 16.6 |
| D gap buffer | 8.5 | 9.2 | 8.7 | 24.1 |
| E staging log | 12.6 | 9.2 | 8.0 | 18.2 |
| F always-flat | **2.0** | 6.1 | 11.0* | 119.8* |

\* F's dots/spans numbers are dominated by the amortized 192 KB frame clear — sparse frames
are where the runs canvas's O(H) `fillScreen` shines (and F's 119.8 ns/span is really the
clear, not the spans). Conversely F's 2.0 ns/px on the map trace is the honest raw-insert
number: **explode-to-flat wins pure insertion for trace (a) by ~4×.**

### Per-workload TOTAL ms/frame (draw + finalize + encode)

| strategy | (a) map | (b) text | (c) dots | (d) spans | mixed |
|---|---|---|---|---|---|
| A fw-splice | 0.117 | 0.060 | 0.009 | 0.002 | 0.214 |
| C finger | **0.079** | **0.035** | 0.007 | 0.002 | **0.160** |
| E staging log | 0.105 | **0.035** | 0.007 | 0.003 | 0.187 |
| F always-flat | 0.143 | 0.056 | 0.032 | 0.024 | 0.181 |

### RUN_CAP sweep (mixed TOTAL ms/f; F ≈ 0.161 in all runs = cross-run noise anchor)

| RUN_CAP | run bytes/slot | C total | D total | E total | F total | %RUNS | explodes/f | encode (C) |
|---|---|---|---|---|---|---|---|---|
| 24 | 48 B | 0.184 | 0.189 | 0.220 | 0.161 | 74.9% | 150.6 | 0.080 |
| 32 | 64 B | 0.156 | 0.159 | 0.183 | 0.161 | 87.6% | 74.5 | 0.061 |
| 48 | 96 B | 0.147 | 0.147 | 0.167 | 0.160 | 93.1% | 41.3 | 0.052 |
| **64** | **128 B** | **0.126** | **0.125** | 0.140 | 0.163 | **99.1%** | **5.7** | **0.041** |
| 96 | 192 B | 0.121 | 0.120 | 0.136 | 0.161 | 100.0% | 0.2 | 0.038 |

(Between-run noise is ±10% on this host — compare within rows/runs, not across tables to
the 3-decimal digit. The default-cap table above is a single clean run.)

## 3. Honest reading of the numbers

1. **Today's rebuild-splice (A) is the slowest runs strategy on every workload.** Rebuilding
   48×2 B into a stack temp and memcpy-ing back per pixel costs ~1.5–2.3× more than an
   in-place tail memmove. Replacing it is pure win, no design change.
2. **The finger is the single best upgrade.** Text glyphs (b) are the killer case: 22.6 →
   9.8 ns/px (2.3×), because glyph pixels land next to the previous one. It even helps the
   "random x" map trace (9.5 → 8.7), since Bresenham deposits 1–3 *adjacent* px per line.
   Cost: 1 byte/line.
3. **Gap buffer (D) ties C but doesn't earn its complexity**: +100 B/line state (or an
   in-slot layout change), a slower span path, and compaction before every encode. At n ≤ 48
   entries the gap saves too few moved bytes to beat a plain memmove.
4. **Staging log (E) has by far the cheapest draw phase (0.024 ms — 4× less than C)** but
   pays it all back at finalize (sort + merge), netting ≈ B on host. It is NOT the host
   winner. Two device-side reasons to keep it in the back pocket: the log lives in the slot
   (zero extra RAM), and it moves ~10× fewer bytes per pixel op — on Xtensa, where each
   memmove carries fixed call overhead the host hides, the balance may shift. Worth a
   device A/B only if C's on-device numbers disappoint.
5. **Explode-to-flat (F) genuinely wins raw insertion for trace (a)** — 2.0 vs 8.7 ns/px.
   Runs win the *frame* only because 93–99% RUNS lines make encode near-free (0.041–0.057
   vs 0.160 ms) and clear O(H). So: runs pay for span/text/sparse lines; map-saturated
   lines *should* explode — which the cap does per-line, automatically, after ~30 isolated
   pixels. On-device this tilts *further* toward runs: BOARD_D's real encode is ~15 ms/region
   (SPEC §1), so the encode kill is worth far more than host timing shows; on BOARD_C
   (no encode pass, composite reads the canvas) the runs benefit is only the read side —
   for map-heavy regions there, earlier explosion is the honest setting.
6. **Explodes are cheap** (render ≤320 B once, then flat fast paths). 41 explodes/frame at
   cap 48 are invisible in the draw column. The cap's real lever is %RUNS at finalize,
   i.e. encode cost.

## 4. Recommendation for NanoCanvas

1. **Replace `splice()`'s per-pixel path with the in-place insert + finger (strategy C).**
   Keep `spliceList`-style rebuild for spans (`drawFastHLine`) — spans are rare and the
   rebuild handles the general [x0,x1) case cleanly. Pixel path: bidirectional search from
   `finger[y]`, then one tail memmove of −2..+2 entries; update the finger. Side state:
   one `uint8_t` per line (fits next to `lineMode`/`runCount`).
2. **RUN_CAP = 64** (128 B of the 225–320 B slot; fits W=450 and W=640). The sweep shows
   cap 64 is the knee: −35 explodes/frame vs 48, encode −20%, total −14%, while cap 96 adds
   almost nothing and eats 192 B of a 225 B BOARD_D slot. Bounds: never below ~32 (at cap 24
   always-flat wins the whole frame); 48 remains acceptable if slot pressure appears.
3. **Explode heuristic: keep the simple count cap, per line, sticky for the frame.** The
   data does not justify anything smarter (isolated-pixel counters, per-region hints): the
   cap already routes map-saturated lines to flat after ~30 scattered px while span/text/
   sparse lines stay RUNS, and explode cost itself is negligible. One refinement worth it
   on BOARD_C only (no encode pass to kill): compile-time cap of 32–48 for map-window rows
   if profiling shows splice time mattering there.
4. **Do NOT adopt the gap buffer.** Tie performance, real complexity/RAM cost.
5. **Optional device A/B, only if C underwhelms on hardware: staging log (E) with the log
   in the slot above the run region** (110 entries at stride 320, 46 at stride 225 with
   cap 64), flushed at finalize/span/overflow. Its draw-phase is 4× cheaper than C's and it
   is the pattern FreeType/stb_truetype validate; on host its finalize merge eats the gain.
6. **Caveat:** all numbers are host (out-of-order core, big caches). Structures are 96–320 B
   and sequentially accessed, so rankings should transfer to the LX7 (in-order, 240 MHz,
   SRAM ~1 cyc / PSRAM ~40+ cyc via 32 KB cache); absolute times ×8–15. No strategy needs
   unaligned 32-bit loads. Validate the C-vs-A delta with the real §5 bench (`bench.cpp`
   config C) before locking the firmware constant.
