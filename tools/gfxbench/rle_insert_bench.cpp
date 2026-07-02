// ============================================================================
//  rle_insert_bench.cpp — microbenchmark: FAST single-pixel insertion into the
//  NanoCanvas per-line RLE run-lists (SPEC.md §3).
//
//  Self-contained, host-only, single file. Build + run:
//      g++ -O2 -std=c++17 -o build/rle_insert_bench rle_insert_bench.cpp
//      ./build/rle_insert_bench
//
//  The question: a RUNS-mode line is a sorted list of uint16 entries
//  (x_start << 4) | color, start-coded (a run ends at the next entry's x, the
//  last at W), living in a fixed PRLE_STRIDE(W)-byte slot, capped at
//  RUN_CAP = 48 entries; past the cap the line EXPLODES to flat packed 4-bit
//  nibbles (2 px/byte) and stays flat for the frame. What is the fastest way
//  to absorb the pixel-insert workloads that hammer this structure?
//
//    (a) moving-map Bresenham diagonals — 1..3 isolated px per line at pseudo-
//        random x, MANY lines touched per segment, ~4-8k px/frame
//    (b) text glyphs — clusters of 5..20 nearby px in a few adjacent lines,
//        ~2k px/frame
//    (c) dotted circles — isolated px, 8-way symmetric
//    (d) span fills — already cheap (O(runs) splice), ~40/frame
//
//  Strategies (identical final pixel content, verified against a per-pixel
//  reference canvas every frame):
//    A  fw-splice     : today's NanoCanvas splice() — full rebuild of the run
//                       list into a stack temp per pixel (control #2)
//    B  naive-memmove : in-place sorted-array insert, linear search from 0,
//                       memmove the tail by -2..+2 entries
//    C  finger        : B + per-line finger (cache last run index, search
//                       bidirectionally from it)
//    D  gap-buffer    : per-line gap buffer positioned at the last edit;
//                       O(1) edits at the gap, O(distance) gap moves
//    E  staging-log   : per-line append-only pixel log (same uint16 format),
//                       merged into the run list once at frame finalize (or
//                       when a span lands on the line / the log fills).
//                       Log capacity = the slot bytes left above the 48-entry
//                       run region: (320 - 100)/2 = 110 entries — the log can
//                       live IN the slot on device, zero extra RAM.
//    F  always-flat   : write nibbles directly (today's packed4 canvas /
//                       "explode immediately") — the control the runs design
//                       must beat, or the honest answer is "don't do runs".
//
//  All six replay the SAME pre-generated op traces (fixed RNG seed, 200
//  frames, ~7k map px + ~1.9k text px + ~200 dotted px + 40 spans per frame
//  across 600 lines of 640 px). Phases timed separately per frame:
//    draw     = clear + all px/span ops
//    finalize = staging-log flush (E) — zero for the others
//    encode   = per-line PackRLE-format encode (runs lines O(runs), flat
//               lines word-at-a-time scan) — the downstream cost the runs
//               representation exists to kill; without it F looks too good.
//
//  HOST-vs-XTENSA caveats (also printed at the end of the run): host is an
//  out-of-order desktop core with huge caches; the ESP32-S3 LX7 is in-order
//  @240 MHz, 32-bit loads only, internal SRAM ~1 cyc, PSRAM ~40+ cyc through
//  a 32 KB cache. All structures here are tiny (96..320 B/line) and access is
//  sequential, so RELATIVE rankings are expected to transfer; absolute ns are
//  roughly 8-15x larger on device. No unaligned 32-bit loads are required by
//  any strategy (uint16 entries are 2-aligned in the even-stride slot; the
//  word-scan encoder byte-steps to 4-alignment first, like RLE332.h).
// ============================================================================
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <vector>
#include <chrono>
#include <algorithm>

// ---------------------------------------------------------------------------
// Geometry / format constants (SPEC.md §2-3; W=640 is the stated line max —
// stride 320 B, the largest slot in the 225..320 B range)
// ---------------------------------------------------------------------------
static constexpr int W        = 640;               // px per line
static constexpr int H        = 600;               // lines
static constexpr int STRIDE   = (W + 1) / 2;       // PRLE_STRIDE(W) = 320 B
#ifndef RUN_CAP_OVERRIDE
#define RUN_CAP_OVERRIDE 48                        // -DRUN_CAP_OVERRIDE=n to sweep
#endif
static constexpr int RUN_CAP  = RUN_CAP_OVERRIDE;  // explode threshold (2*cap bytes)
static constexpr int GAP_PHYS = RUN_CAP + 2;       // gap-buffer physical entries
static constexpr int LOG_CAP  = (STRIDE - 2 * (RUN_CAP + 2)) / 2;  // 110 entries
static constexpr int MERGE_MAX = RUN_CAP + 2 * LOG_CAP + 8;        // flush temp
static constexpr int FRAMES   = 200;
static constexpr int MIN_RUN  = 6;                 // PackRLE token profitability

enum : uint8_t { M_RUNS = 0, M_FLAT = 1 };

// ---------------------------------------------------------------------------
// PackRLE-format encoders (lite copies of PackRLE.h — enough for honest
// downstream-cost timing; escape nibble 0xF + [c][n2][n1][n0], runs >= 6)
// ---------------------------------------------------------------------------
static inline void wn(uint8_t *out, size_t &nn, uint8_t v) {
  if (nn & 1) out[nn >> 1] |= (uint8_t)(v & 0x0F);
  else        out[nn >> 1]  = (uint8_t)(v << 4);
  ++nn;
}
static inline void wtok(uint8_t *out, size_t &nn, uint8_t c, int n) {
  wn(out, nn, 0xF); wn(out, nn, c);
  wn(out, nn, (uint8_t)((n >> 8) & 0xF));
  wn(out, nn, (uint8_t)((n >> 4) & 0xF));
  wn(out, nn, (uint8_t)(n & 0xF));
}
// Run-list encode: O(runs) — this is why RUNS lines make encodeFrame near-free.
static size_t encodeRuns(const uint16_t *e, int n, int w, uint8_t *out) {
  size_t nn = 0;
  for (int k = 0; k < n; k++) {
    int xs = e[k] >> 4; uint8_t c = (uint8_t)(e[k] & 0xF);
    int xe = (k + 1 < n) ? (e[k + 1] >> 4) : w;
    int len = xe - xs;
    if (len >= MIN_RUN) wtok(out, nn, c, len);
    else for (int t = 0; t < len; t++) wn(out, nn, c);
  }
  return (nn + 1) >> 1;
}
// Flat encode: nibble scan with byte- then word-accelerated solid skips
// (aligned 32-bit compares only — the Xtensa-safe RLE332.h pattern).
static size_t encodeFlat(const uint8_t *f, int w, uint8_t *out) {
  size_t nn = 0; int x = 0;
  auto nib = [&](int i) -> uint8_t {
    uint8_t b = f[i >> 1]; return (i & 1) ? (uint8_t)(b & 0xF) : (uint8_t)(b >> 4);
  };
  while (x < w) {
    uint8_t c = nib(x); int r = 1;
    while (x + r < w && nib(x + r) == c) {
      ++r;
      if (((x + r) & 1) == 0) {              // byte-aligned: solid-byte skips
        uint8_t dup = (uint8_t)((c << 4) | c);
        int i = (x + r) >> 1, lim = w >> 1;
        while ((i & 3) && i < lim && f[i] == dup) ++i;      // step to 4-align
        if (!(i & 3)) {
          uint32_t d4 = 0x01010101u * dup, v;
          while (i + 4 <= lim) { memcpy(&v, f + i, 4); if (v != d4) break; i += 4; }
        }
        while (i < lim && f[i] == dup) ++i;
        r = i * 2 - x;
      }
    }
    if (r >= MIN_RUN) wtok(out, nn, c, r);
    else for (int t = 0; t < r; t++) wn(out, nn, c);
    x += r;
  }
  return (nn + 1) >> 1;
}

// ---------------------------------------------------------------------------
// Generic span splice (verbatim logic from nano_shadow/MyCanvas8.h splice()):
// rebuild list e[0..n) with [x0,x1)=c into out, merging same-color edges.
// Returns the new count m (n-1 .. n+2). out needs n+2 entries of room.
// ---------------------------------------------------------------------------
static int spliceList(const uint16_t *e, int n, int x0, int x1, uint8_t c,
                      int w, uint16_t *out) {
  int m = 0, k = 0;
  while (k < n) {                            // runs ending at or before x0
    int xe = (k + 1 < n) ? (e[k + 1] >> 4) : w;
    if (xe > x0) break;
    out[m++] = e[k++];
  }
  if (k < n && (int)(e[k] >> 4) < x0) out[m++] = e[k];     // left part survives
  if (!(m > 0 && (out[m - 1] & 0xF) == c))                 // left same-color merge
    out[m++] = (uint16_t)((x0 << 4) | c);
  int j = k;                                 // run containing x1 resumes after
  while (j < n) {
    int xe = (j + 1 < n) ? (e[j + 1] >> 4) : w;
    if (xe > x1) break;
    j++;
  }
  if (j < n) {
    uint8_t rc = (uint8_t)(e[j] & 0xF);
    if (rc != c) out[m++] = (uint16_t)((x1 << 4) | rc);    // rc==c: right merge
  }
  for (int t = j + 1; t < n; t++) out[m++] = e[t];
  return m;
}

// ---------------------------------------------------------------------------
// Strategy interface. Virtual so ONE verify pass drives all of them; every
// concrete class is `final` and the timed loop is templated on the concrete
// type, so -O2 devirtualizes the hot path (checked: identical times vs plain).
// ---------------------------------------------------------------------------
struct IStrat {
  virtual const char *name() const = 0;
  virtual void   clear(uint8_t c) = 0;
  virtual void   px(int x, int y, uint8_t c) = 0;
  virtual void   span(int x0, int wl, int y, uint8_t c) = 0;
  virtual void   finalize() = 0;
  virtual size_t encodeAll(uint8_t *comp) = 0;             // returns total bytes
  virtual void   flattenLineTo(int y, uint8_t *dst) = 0;   // verification only
  virtual int    runsLines() const = 0;
  virtual long   runsTotal() const = 0;                    // sum of counts, RUNS lines
  virtual uint64_t explodes() const = 0;
  virtual void   resetCounters() = 0;
  virtual ~IStrat() {}
};

// Shared per-line storage + FLAT-mode fast paths + explode machinery.
struct LineBase : IStrat {
  std::vector<uint8_t>  buf;      // H slots of STRIDE bytes (runs or nibbles)
  std::vector<uint8_t>  mode;     // M_RUNS / M_FLAT
  std::vector<uint16_t> cnt;      // run count while M_RUNS
  uint64_t nExplodes = 0;

  LineBase() : buf((size_t)H * STRIDE), mode(H, M_FLAT), cnt(H, 0) {}

  inline uint8_t  *slot(int y)  { return buf.data() + (size_t)y * STRIDE; }
  inline uint16_t *runs(int y)  { return (uint16_t *)slot(y); }  // even stride: 2-aligned

  // --- flat packed4 paths (byte-identical to today's canvas) ---------------
  inline void flatPx(int x, int y, uint8_t c) {
    uint8_t *p = slot(y) + (x >> 1);
    if (x & 1) *p = (uint8_t)((*p & 0xF0) | c);
    else       *p = (uint8_t)((*p & 0x0F) | (c << 4));
  }
  inline void flatSpan(int x, int y, int wl, uint8_t c) {
    uint8_t *row = slot(y);
    if (x & 1) { uint8_t *p = row + (x >> 1); *p = (uint8_t)((*p & 0xF0) | c); x++; wl--; }
    int bytes = wl >> 1;
    if (bytes) { memset(row + (x >> 1), (uint8_t)((c << 4) | c), (size_t)bytes); x += bytes * 2; wl -= bytes * 2; }
    if (wl == 1) { uint8_t *p = row + (x >> 1); *p = (uint8_t)((*p & 0x0F) | (c << 4)); }
  }

  // --- runs -> flat nibbles (verbatim renderRunsTo from the NanoCanvas) ----
  void renderRunsTo(const uint16_t *e, int n, uint8_t *dst) {
    for (int k = 0; k < n; k++) {
      int x = e[k] >> 4; uint8_t c = (uint8_t)(e[k] & 0x0F);
      int xe = (k + 1 < n) ? (e[k + 1] >> 4) : W;
      int len = xe - x;
      if (len && (x & 1)) { uint8_t *p = dst + (x >> 1); *p = (uint8_t)((*p & 0xF0) | c); x++; len--; }
      if (len >= 2) { memset(dst + (x >> 1), (uint8_t)((c << 4) | c), (size_t)(len >> 1)); x += len & ~1; len &= 1; }
      if (len) dst[x >> 1] = (uint8_t)(c << 4);
    }
  }
  void explodeTo(int y, const uint16_t *e, int n) {
    uint8_t tmp[STRIDE];
    renderRunsTo(e, n, tmp);
    memcpy(slot(y), tmp, STRIDE);
    mode[y] = M_FLAT;
    nExplodes++;
  }
  // Firmware-style span splice into the slot (commit or explode).
  void spliceTemp(int y, int x0, int x1, uint8_t c) {
    uint16_t tmp[RUN_CAP + 2];
    int m = spliceList(runs(y), cnt[y], x0, x1, c, W, tmp);
    if (m > RUN_CAP) { explodeTo(y, tmp, m); return; }
    memcpy(runs(y), tmp, (size_t)m * 2);
    cnt[y] = (uint16_t)m;
  }
  void clearRuns(uint8_t c) {
    for (int y = 0; y < H; y++) { mode[y] = M_RUNS; cnt[y] = 1; runs(y)[0] = c; }
  }

  // --- IStrat common ---------------------------------------------------------
  void finalize() override {}
  size_t encodeAll(uint8_t *comp) override {
    size_t total = 0;
    for (int y = 0; y < H; y++)
      total += (mode[y] == M_RUNS) ? encodeRuns(runs(y), cnt[y], W, comp)
                                   : encodeFlat(slot(y), W, comp);
    return total;
  }
  void flattenLineTo(int y, uint8_t *dst) override {
    if (mode[y] == M_RUNS) renderRunsTo(runs(y), cnt[y], dst);
    else memcpy(dst, slot(y), STRIDE);
  }
  int  runsLines() const override { int n = 0; for (int y = 0; y < H; y++) n += (mode[y] == M_RUNS); return n; }
  long runsTotal() const override { long s = 0; for (int y = 0; y < H; y++) if (mode[y] == M_RUNS) s += cnt[y]; return s; }
  uint64_t explodes() const override { return nExplodes; }
  void resetCounters() override { nExplodes = 0; }

  // In-place sorted-array pixel insert shared by B (hint=0) and C (finger).
  // Search bidirectionally from `hint`, then memmove the tail by -2..+2
  // entries. Returns the index of the run now containing x (finger value).
  inline int insertPxInPlace(int y, int x, uint8_t c, int hint) {
    uint16_t *e = runs(y); int n = cnt[y];
    int i = hint; if (i >= n) i = n - 1;
    if ((int)(e[i] >> 4) > x) { do { --i; } while ((int)(e[i] >> 4) > x); }
    else { while (i + 1 < n && (int)(e[i + 1] >> 4) <= x) ++i; }
    uint8_t rc = (uint8_t)(e[i] & 0xF);
    if (rc == c) return i;                                  // no-op write
    int xs = e[i] >> 4;
    int xe = (i + 1 < n) ? (e[i + 1] >> 4) : W;
    bool head = (xs == x), tail = (xe == x + 1);
    if (head && tail) {                                     // run == this pixel
      uint8_t lc  = (i > 0)     ? (uint8_t)(e[i - 1] & 0xF) : 0xFF;
      uint8_t rc2 = (i + 1 < n) ? (uint8_t)(e[i + 1] & 0xF) : 0xFF;
      if (lc == c && rc2 == c) {                            // 3-way merge: -2
        memmove(e + i, e + i + 2, (size_t)(n - i - 2) * 2); cnt[y] = (uint16_t)(n - 2); return i - 1;
      }
      if (lc == c) {                                        // left absorb: -1
        memmove(e + i, e + i + 1, (size_t)(n - i - 1) * 2); cnt[y] = (uint16_t)(n - 1); return i - 1;
      }
      if (rc2 == c) {                                       // right run grows left: -1
        e[i] = (uint16_t)((x << 4) | c);
        memmove(e + i + 1, e + i + 2, (size_t)(n - i - 2) * 2); cnt[y] = (uint16_t)(n - 1); return i;
      }
      e[i] = (uint16_t)((x << 4) | c);                      // recolor in place: 0
      return i;
    }
    if (head) {                                             // first px of a longer run
      if (i > 0 && (uint8_t)(e[i - 1] & 0xF) == c) {        // left absorb: 0
        e[i] = (uint16_t)(((x + 1) << 4) | rc); return i - 1;
      }
      if (n + 1 > RUN_CAP) { spliceTemp(y, x, x + 1, c); return 0; }  // -> explode
      memmove(e + i + 1, e + i, (size_t)(n - i) * 2);       // +1
      e[i]     = (uint16_t)((x << 4) | c);
      e[i + 1] = (uint16_t)(((x + 1) << 4) | rc);
      cnt[y] = (uint16_t)(n + 1); return i;
    }
    if (tail) {                                             // last px of a longer run
      if (i + 1 < n && (uint8_t)(e[i + 1] & 0xF) == c) {    // right run grows left: 0
        e[i + 1] = (uint16_t)((x << 4) | c); return i + 1;
      }
      if (n + 1 > RUN_CAP) { spliceTemp(y, x, x + 1, c); return 0; }
      memmove(e + i + 2, e + i + 1, (size_t)(n - i - 1) * 2);  // +1
      e[i + 1] = (uint16_t)((x << 4) | c);
      cnt[y] = (uint16_t)(n + 1); return i + 1;
    }
    // middle split: +2
    if (n + 2 > RUN_CAP) { spliceTemp(y, x, x + 1, c); return 0; }
    memmove(e + i + 3, e + i + 1, (size_t)(n - i - 1) * 2);
    e[i + 1] = (uint16_t)((x << 4) | c);
    e[i + 2] = (uint16_t)(((x + 1) << 4) | rc);
    cnt[y] = (uint16_t)(n + 2); return i + 1;
  }
};

// ---------------------------------------------------------------------------
// A — today's NanoCanvas: every pixel is a full rebuild splice (control #2)
// ---------------------------------------------------------------------------
struct StratFwSplice final : LineBase {
  const char *name() const override { return "A fw-splice (today's NanoCanvas)"; }
  void clear(uint8_t c) override { clearRuns(c); }
  void px(int x, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatPx(x, y, c); return; }
    spliceTemp(y, x, x + 1, c);
  }
  void span(int x0, int wl, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatSpan(x0, y, wl, c); return; }
    spliceTemp(y, x0, x0 + wl, c);
  }
};

// ---------------------------------------------------------------------------
// B — naive in-place sorted insert: linear search from 0 + tail memmove
// ---------------------------------------------------------------------------
struct StratNaive final : LineBase {
  const char *name() const override { return "B naive memmove insert"; }
  void clear(uint8_t c) override { clearRuns(c); }
  void px(int x, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatPx(x, y, c); return; }
    insertPxInPlace(y, x, c, 0);
  }
  void span(int x0, int wl, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatSpan(x0, y, wl, c); return; }
    spliceTemp(y, x0, x0 + wl, c);
  }
};

// ---------------------------------------------------------------------------
// C — B + per-line finger (search starts at the last touched run index)
// ---------------------------------------------------------------------------
struct StratFinger final : LineBase {
  std::vector<uint8_t> finger;               // +1 B/line side state
  StratFinger() : finger(H, 0) {}
  const char *name() const override { return "C finger + memmove insert"; }
  void clear(uint8_t c) override { clearRuns(c); memset(finger.data(), 0, H); }
  void px(int x, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatPx(x, y, c); return; }
    finger[y] = (uint8_t)insertPxInPlace(y, x, c, finger[y]);
  }
  void span(int x0, int wl, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatSpan(x0, y, wl, c); return; }
    spliceTemp(y, x0, x0 + wl, c);
    finger[y] = 0;
  }
};

// ---------------------------------------------------------------------------
// D — gap buffer per line: entries in buf[0..gs) + buf[ge..GAP_PHYS), gap at
// the last edit point. Edits at the gap are O(1); moving the gap costs a
// memmove of the crossed entries. 100 B/line — would fit in the device slot.
// ---------------------------------------------------------------------------
struct StratGap final : LineBase {
  std::vector<uint16_t> g;                   // H * GAP_PHYS entries
  std::vector<uint8_t>  gs_, ge_;            // gap [gs, ge) in physical index
  StratGap() : g((size_t)H * GAP_PHYS), gs_(H, 0), ge_(H, 0) {}
  const char *name() const override { return "D gap buffer @ last edit"; }
  inline uint16_t *base(int y) { return g.data() + (size_t)y * GAP_PHYS; }

  void clear(uint8_t c) override {
    for (int y = 0; y < H; y++) {
      mode[y] = M_RUNS; cnt[y] = 1;
      base(y)[0] = c; gs_[y] = 1; ge_[y] = GAP_PHYS;
    }
  }
  void compactTo(int y, uint16_t *out) {     // logical order -> contiguous
    int gs = gs_[y], ge = ge_[y];
    memcpy(out, base(y), (size_t)gs * 2);
    memcpy(out + gs, base(y) + ge, (size_t)(GAP_PHYS - ge) * 2);
  }
  void px(int x, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatPx(x, y, c); return; }
    uint16_t *b = base(y);
    int gs = gs_[y], ge = ge_[y], n = cnt[y];
    // -- locate containing run: right side first if x starts there, else left
    if (ge < GAP_PHYS && x >= (int)(b[ge] >> 4)) {          // in right block
      int j = ge;
      while (j + 1 < GAP_PHYS && (int)(b[j + 1] >> 4) <= x) ++j;
      int cross = j + 1 - ge;                               // move gap right of run j
      memmove(b + gs, b + ge, (size_t)cross * 2);
      gs += cross; ge = j + 1;
    } else {                                                // in left block (gs >= 1 always)
      int j = gs - 1;
      while (j > 0 && (int)(b[j] >> 4) > x) --j;
      int cross = gs - (j + 1);                             // move gap left, after run j
      if (cross) { memmove(b + ge - cross, b + j + 1, (size_t)cross * 2); ge -= cross; gs = j + 1; }
    }
    // containing run now sits at b[gs-1]; right neighbour is b[ge]
    uint8_t rc = (uint8_t)(b[gs - 1] & 0xF);
    if (rc == c) { gs_[y] = (uint8_t)gs; ge_[y] = (uint8_t)ge; return; }
    int xs = b[gs - 1] >> 4;
    int xe = (ge < GAP_PHYS) ? (b[ge] >> 4) : W;
    bool head = (xs == x), tail = (xe == x + 1);
    if (head && tail) {                                     // run == pixel
      uint8_t lc  = (gs >= 2)       ? (uint8_t)(b[gs - 2] & 0xF) : 0xFF;
      uint8_t rc2 = (ge < GAP_PHYS) ? (uint8_t)(b[ge] & 0xF)     : 0xFF;
      if (lc == c && rc2 == c)      { gs -= 1; ge += 1; cnt[y] = (uint16_t)(n - 2); }
      else if (lc == c)             { gs -= 1;           cnt[y] = (uint16_t)(n - 1); }
      else if (rc2 == c)            { gs -= 1; b[ge] = (uint16_t)((x << 4) | c); cnt[y] = (uint16_t)(n - 1); }
      else b[gs - 1] = (uint16_t)((x << 4) | c);
    } else if (head) {
      if (gs >= 2 && (uint8_t)(b[gs - 2] & 0xF) == c) {     // left absorb
        b[gs - 1] = (uint16_t)(((x + 1) << 4) | rc);
      } else if (n + 1 > RUN_CAP) { explodeGap(y, x, c, gs, ge); return; }
      else { b[gs - 1] = (uint16_t)((x << 4) | c); b[gs++] = (uint16_t)(((x + 1) << 4) | rc); cnt[y] = (uint16_t)(n + 1); }
    } else if (tail) {
      if (ge < GAP_PHYS && (uint8_t)(b[ge] & 0xF) == c) {   // right run grows left
        b[ge] = (uint16_t)((x << 4) | c);
      } else if (n + 1 > RUN_CAP) { explodeGap(y, x, c, gs, ge); return; }
      else { b[gs++] = (uint16_t)((x << 4) | c); cnt[y] = (uint16_t)(n + 1); }
    } else {                                                // middle split: +2
      if (n + 2 > RUN_CAP) { explodeGap(y, x, c, gs, ge); return; }
      b[gs++] = (uint16_t)((x << 4) | c);
      b[gs++] = (uint16_t)(((x + 1) << 4) | rc);
      cnt[y] = (uint16_t)(n + 2);
    }
    gs_[y] = (uint8_t)gs; ge_[y] = (uint8_t)ge;
  }
  void explodeGap(int y, int x, uint8_t c, int gs, int ge) {
    gs_[y] = (uint8_t)gs; ge_[y] = (uint8_t)ge;
    uint16_t tmp[GAP_PHYS], tmp2[RUN_CAP + 4];
    compactTo(y, tmp);
    int m = spliceList(tmp, cnt[y], x, x + 1, c, W, tmp2);
    explodeTo(y, tmp2, m);
  }
  void span(int x0, int wl, int y, uint8_t c) override {    // rare: compact + rebuild
    if (mode[y] == M_FLAT) { flatSpan(x0, y, wl, c); return; }
    uint16_t tmp[GAP_PHYS], tmp2[RUN_CAP + 4];
    compactTo(y, tmp);
    int m = spliceList(tmp, cnt[y], x0, x0 + wl, c, W, tmp2);
    if (m > RUN_CAP) { explodeTo(y, tmp2, m); return; }
    memcpy(base(y), tmp2, (size_t)m * 2);
    gs_[y] = (uint8_t)m; ge_[y] = GAP_PHYS; cnt[y] = (uint16_t)m;
  }
  size_t encodeAll(uint8_t *comp) override {                // compact first (~96 B/line)
    size_t total = 0; uint16_t tmp[GAP_PHYS];
    for (int y = 0; y < H; y++) {
      if (mode[y] == M_RUNS) { compactTo(y, tmp); total += encodeRuns(tmp, cnt[y], W, comp); }
      else total += encodeFlat(slot(y), W, comp);
    }
    return total;
  }
  void flattenLineTo(int y, uint8_t *dst) override {
    if (mode[y] == M_RUNS) { uint16_t tmp[GAP_PHYS]; compactTo(y, tmp); renderRunsTo(tmp, cnt[y], dst); }
    else memcpy(dst, slot(y), STRIDE);
  }
};

// ---------------------------------------------------------------------------
// E — append-only staging log per line, merged at finalize. Pixel writes are
// O(1) appends in the SAME uint16 (x<<4)|c format; the merge is one sort +
// one linear pass per dirty line per frame. Spans flush the log first (draw
// order must be preserved), then take the normal splice. Log capacity 110 =
// exactly the slot bytes above the 48-entry run region — zero extra RAM on
// device.
// ---------------------------------------------------------------------------
struct StratStaging final : LineBase {
  std::vector<uint16_t> logv;                // H * LOG_CAP staged pixels
  std::vector<uint8_t>  logN;                // staged count per line
  std::vector<uint8_t>  dirtyF;              // "already on the dirty list"
  std::vector<uint16_t> dirty;               // lines to flush at finalize
  StratStaging() : logv((size_t)H * LOG_CAP), logN(H, 0), dirtyF(H, 0) { dirty.reserve(H); }
  const char *name() const override { return "E staging log -> merge @finalize"; }

  void clear(uint8_t c) override {
    clearRuns(c);
    memset(logN.data(), 0, H);
    memset(dirtyF.data(), 0, H);
    dirty.clear();
  }
  void px(int x, int y, uint8_t c) override {
    if (mode[y] == M_FLAT) { flatPx(x, y, c); return; }
    uint8_t k = logN[y];
    logv[(size_t)y * LOG_CAP + k] = (uint16_t)((x << 4) | c);
    logN[y] = (uint8_t)(k + 1);
    if (!dirtyF[y]) { dirtyF[y] = 1; dirty.push_back((uint16_t)y); }
    if (k + 1 == LOG_CAP) flush(y);          // full: merge now (rare)
  }
  void span(int x0, int wl, int y, uint8_t c) override {
    if (mode[y] == M_RUNS) {
      if (logN[y]) flush(y);                 // draw order: staged px are older
      if (mode[y] == M_RUNS) { spliceTemp(y, x0, x0 + wl, c); return; }
    }
    flatSpan(x0, y, wl, c);
  }
  void finalize() override {
    for (uint16_t y : dirty) { flush(y); dirtyF[y] = 0; }
    dirty.clear();
  }
  // Merge the staged pixels into the run list: stable insertion sort by x
  // (later writes stay later -> last-wins dedupe), then ONE linear walk over
  // base runs + staged pixels emitting the merged list with same-color fusion.
  void flush(int y) {
    int k = logN[y];
    if (!k) return;
    logN[y] = 0;
    uint16_t *L = logv.data() + (size_t)y * LOG_CAP;
    if (mode[y] == M_FLAT) {                 // exploded since staging: replay raw
      for (int t = 0; t < k; t++) flatPx(L[t] >> 4, y, (uint8_t)(L[t] & 0xF));
      return;
    }
    for (int a = 1; a < k; a++) {            // stable insertion sort by x
      uint16_t v = L[a]; int b = a;
      while (b > 0 && (L[b - 1] >> 4) > (v >> 4)) { L[b] = L[b - 1]; --b; }
      L[b] = v;
    }
    int u = 0;                               // dedupe: last write wins
    for (int a = 0; a < k; a++) {
      if (u && (L[u - 1] >> 4) == (L[a] >> 4)) L[u - 1] = L[a];
      else L[u++] = L[a];
    }
    uint16_t out[MERGE_MAX]; int m = 0, last = -1;
    auto emit = [&](int x, uint8_t cc) {
      if ((int)cc != last) { out[m++] = (uint16_t)((x << 4) | cc); last = cc; }
    };
    uint16_t *e = runs(y); int n = cnt[y], p = 0;
    for (int r = 0; r < n; r++) {
      int xs = e[r] >> 4; uint8_t rc = (uint8_t)(e[r] & 0xF);
      int xe = (r + 1 < n) ? (e[r + 1] >> 4) : W;
      int x = xs;
      while (p < u && (int)(L[p] >> 4) < xe) {
        int px_ = L[p] >> 4; uint8_t pc = (uint8_t)(L[p] & 0xF);
        if (px_ > x) emit(x, rc);
        emit(px_, pc);
        x = px_ + 1; p++;
      }
      if (x < xe) emit(x, rc);
    }
    if (m > RUN_CAP) { explodeTo(y, out, m); return; }
    memcpy(e, out, (size_t)m * 2);
    cnt[y] = (uint16_t)m;
  }
};

// ---------------------------------------------------------------------------
// F — always flat (today's packed4 canvas; "explode immediately") — control
// ---------------------------------------------------------------------------
struct StratFlat final : LineBase {
  const char *name() const override { return "F always-flat nibbles (today's packed4)"; }
  void clear(uint8_t c) override {
    memset(buf.data(), (uint8_t)((c << 4) | c), buf.size());
    // mode stays all-FLAT (set in the LineBase ctor)
  }
  void px(int x, int y, uint8_t c) override { flatPx(x, y, c); }
  void span(int x0, int wl, int y, uint8_t c) override { flatSpan(x0, y, wl, c); }
};

// ---------------------------------------------------------------------------
// Reference canvas: 1 byte/px ground truth for verification
// ---------------------------------------------------------------------------
struct RefCanvas {
  std::vector<uint8_t> px_;
  RefCanvas() : px_((size_t)W * H) {}
  void clear(uint8_t c) { memset(px_.data(), c, px_.size()); }
  void px(int x, int y, uint8_t c) { px_[(size_t)y * W + x] = c; }
  void span(int x0, int wl, int y, uint8_t c) { memset(px_.data() + (size_t)y * W + x0, c, (size_t)wl); }
  void flattenLineTo(int y, uint8_t *dst) {
    const uint8_t *r = px_.data() + (size_t)y * W;
    for (int i = 0; i < W; i += 2) dst[i >> 1] = (uint8_t)((r[i] << 4) | r[i + 1]);
  }
};

// ---------------------------------------------------------------------------
// Trace generation — fixed seed, deterministic, identical for every strategy
// ---------------------------------------------------------------------------
enum : uint8_t { K_CLEAR, K_PX, K_SPAN, K_END };
struct Op { uint8_t kind, c; uint16_t x, y, w; };
struct Trace {
  std::vector<Op> ops;
  uint64_t nPx = 0, nSpan = 0;
  int frames = 0;
  const char *label = "";
};

struct Rng {                                  // xorshift32, fixed seed
  uint32_t s;
  explicit Rng(uint32_t seed) : s(seed) {}
  uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
  int ri(int n) { return (int)(next() % (uint32_t)n); }
  float rf() { return (float)(next() & 0xFFFFFF) / (float)0x1000000; }
};

static void emitPx(Trace &t, int x, int y, uint8_t c) {
  if ((unsigned)x >= (unsigned)W || (unsigned)y >= (unsigned)H) return;
  t.ops.push_back({K_PX, c, (uint16_t)x, (uint16_t)y, 0});
  t.nPx++;
}
static void emitSpan(Trace &t, int x0, int wl, int y, uint8_t c) {
  if (y < 0 || y >= H) return;
  if (x0 < 0) { wl += x0; x0 = 0; }
  if (x0 + wl > W) wl = W - x0;
  if (wl <= 0) return;
  t.ops.push_back({K_SPAN, c, (uint16_t)x0, (uint16_t)y, (uint16_t)wl});
  t.nSpan++;
}
static void bres(Trace &t, int x0, int y0, int x1, int y1, uint8_t c) {
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  for (;;) {
    emitPx(t, x0, y0, c);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}
static void dottedCircle(Trace &t, Rng &rng) {
  int r  = 40 + rng.ri(71);
  int cx = r + rng.ri(W - 2 * r), cy = r + rng.ri(H - 2 * r);
  int x = 0, y = r, d = 1 - r, step = 0;
  while (x <= y) {
    if (step % 3 == 0) {                     // dotted: every 3rd step, 8 octants
      emitPx(t, cx + x, cy + y, 11); emitPx(t, cx - x, cy + y, 11);
      emitPx(t, cx + x, cy - y, 11); emitPx(t, cx - x, cy - y, 11);
      emitPx(t, cx + y, cy + x, 11); emitPx(t, cx - y, cy + x, 11);
      emitPx(t, cx + y, cy - x, 11); emitPx(t, cx - y, cy - x, 11);
    }
    ++step;
    if (d < 0) d += 2 * x + 3; else { d += 2 * (x - y) + 5; --y; }
    ++x;
  }
}

// Workload mix flags
enum { T_MAP = 1, T_TEXT = 2, T_DOTS = 4, T_SPANS = 8 };

static Trace genTrace(int mask, const char *label) {
  Trace t; t.label = label; t.frames = FRAMES;
  Rng rng(0xC0FFEE01u);                      // FIXED seed — same trace every build
  t.ops.reserve((size_t)FRAMES * 10000);
  for (int f = 0; f < FRAMES; f++) {
    t.ops.push_back({K_CLEAR, 1, 0, 0, 0});  // background color 1
    if (mask & T_SPANS) {                    // 6 rect-ish groups x 5 lines = 30 early
      for (int gGrp = 0; gGrp < 6; gGrp++) {
        int wl = 60 + rng.ri(241), x0 = rng.ri(W - wl), y0 = rng.ri(H - 5);
        uint8_t c = (uint8_t)(2 + rng.ri(13));
        for (int k = 0; k < 5; k++) emitSpan(t, x0, wl, y0 + k, c);
      }
    }
    if (mask & T_MAP) {                      // 70 moving-map segments, len 50..150
      for (int s = 0; s < 70; s++) {
        int cx = 40 + rng.ri(W - 80), cy = 40 + rng.ri(H - 80);
        float a = 6.2831853f * rng.rf() + (float)f * 0.01f;
        int len = 50 + rng.ri(101);
        int dx = (int)(cosf(a) * (float)len * 0.5f);
        int dy = (int)(sinf(a) * (float)len * 0.5f);
        bres(t, cx - dx, cy - dy, cx + dx, cy + dy, 3);
      }
    }
    if (mask & T_TEXT) {                     // 10 label rows x 12 glyphs of 5x7 @45%
      for (int row = 0; row < 10; row++) {
        int y0 = rng.ri(H - 8), x0 = rng.ri(W - 80);
        for (int gl = 0; gl < 12; gl++)
          for (int gy = 0; gy < 7; gy++)
            for (int gx = 0; gx < 5; gx++)
              if (rng.ri(100) < 45) emitPx(t, x0 + gl * 6 + gx, y0 + gy, 14);
      }
    }
    if (mask & T_DOTS)                       // 3 dotted circles
      for (int k = 0; k < 3; k++) dottedCircle(t, rng);
    if (mask & T_SPANS)                      // 10 late spans over the map
      for (int k = 0; k < 10; k++) {
        int wl = 40 + rng.ri(200);
        emitSpan(t, rng.ri(W - wl), wl, rng.ri(H), (uint8_t)(2 + rng.ri(13)));
      }
    t.ops.push_back({K_END, 0, 0, 0, 0});
  }
  return t;
}

// ---------------------------------------------------------------------------
// Verification: replay a trace into ALL strategies + the reference; at every
// frame end, flatten every line of every strategy and memcmp against the
// reference nibble packing. Also checks all strategies encode to the same
// total byte count (content-identical => identical maximal runs => identical
// PackRLE streams).
// ---------------------------------------------------------------------------
static bool verifyTrace(const Trace &t, std::vector<IStrat *> &strats, RefCanvas &ref) {
  static uint8_t lineS[STRIDE], lineR[STRIDE];
  static std::vector<uint8_t> comp((size_t)H * STRIDE);
  int frame = 0;
  for (size_t i = 0; i < t.ops.size(); i++) {
    const Op &o = t.ops[i];
    switch (o.kind) {
      case K_CLEAR: for (auto *s : strats) s->clear(o.c); ref.clear(o.c); break;
      case K_PX:    for (auto *s : strats) s->px(o.x, o.y, o.c); ref.px(o.x, o.y, o.c); break;
      case K_SPAN:  for (auto *s : strats) s->span(o.x, o.w, o.y, o.c); ref.span(o.x, o.w, o.y, o.c); break;
      case K_END: {
        size_t bytes0 = 0;
        for (size_t si = 0; si < strats.size(); si++) {
          strats[si]->finalize();
          size_t b = strats[si]->encodeAll(comp.data());
          if (si == 0) bytes0 = b;
          else if (b != bytes0) {
            printf("ENCODE MISMATCH frame %d: %s -> %zu B vs %zu B\n",
                   frame, strats[si]->name(), b, bytes0);
            return false;
          }
        }
        for (int y = 0; y < H; y++) {
          ref.flattenLineTo(y, lineR);
          for (auto *s : strats) {
            s->flattenLineTo(y, lineS);
            if (memcmp(lineS, lineR, STRIDE) != 0) {
              printf("PIXEL MISMATCH frame %d line %d strategy '%s'\n", frame, y, s->name());
              return false;
            }
          }
        }
        frame++;
        break;
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Timed replay — templated on the concrete strategy type (devirtualized).
// Phases per frame: draw (clear+ops) | finalize | encode.
// ---------------------------------------------------------------------------
struct Acc { int64_t drawNs = 0, finNs = 0, encNs = 0; uint64_t encBytes = 0; };

using Clock = std::chrono::steady_clock;
static inline int64_t nsSince(Clock::time_point a, Clock::time_point b) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(b - a).count();
}

template <class S>
static Acc replayTimed(S &s, const Trace &t, std::vector<uint8_t> &comp) {
  Acc a;
  auto t0 = Clock::now();
  for (size_t i = 0; i < t.ops.size(); i++) {
    const Op &o = t.ops[i];
    switch (o.kind) {
      case K_CLEAR: s.clear(o.c); break;
      case K_PX:    s.px(o.x, o.y, o.c); break;
      case K_SPAN:  s.span(o.x, o.w, o.y, o.c); break;
      case K_END: {
        auto t1 = Clock::now();
        s.finalize();
        auto t2 = Clock::now();
        a.encBytes += s.encodeAll(comp.data());
        auto t3 = Clock::now();
        a.drawNs += nsSince(t0, t1);
        a.finNs  += nsSince(t1, t2);
        a.encNs  += nsSince(t2, t3);
        t0 = Clock::now();
        break;
      }
    }
  }
  return a;
}

template <class S>
static Acc benchStrategy(S &s, const Trace &t, std::vector<uint8_t> &comp, int reps) {
  replayTimed(s, t, comp);                   // warmup (untimed rep)
  Acc best; best.drawNs = INT64_MAX; best.finNs = INT64_MAX; best.encNs = INT64_MAX;
  for (int r = 0; r < reps; r++) {           // min-of-reps per phase (noise floor)
    Acc a = replayTimed(s, t, comp);
    best.drawNs = std::min(best.drawNs, a.drawNs);
    best.finNs  = std::min(best.finNs, a.finNs);
    best.encNs  = std::min(best.encNs, a.encNs);
    best.encBytes = a.encBytes;
  }
  return best;
}

// ---------------------------------------------------------------------------
int main() {
  printf("rle_insert_bench — W=%d H=%d STRIDE=%dB RUN_CAP=%d LOG_CAP=%d frames=%d\n\n",
         W, H, STRIDE, RUN_CAP, LOG_CAP, FRAMES);

  // ---- traces ---------------------------------------------------------------
  Trace mixed = genTrace(T_MAP | T_TEXT | T_DOTS | T_SPANS, "mixed");
  Trace tMap  = genTrace(T_MAP,   "map diagonals only");
  Trace tText = genTrace(T_TEXT,  "text glyphs only");
  Trace tDots = genTrace(T_DOTS,  "dotted circles only");
  Trace tSpan = genTrace(T_SPANS, "spans only");
  printf("trace volumes per frame: mixed %.0f px + %.1f spans | map %.0f px | "
         "text %.0f px | dots %.0f px | spans %.1f\n\n",
         (double)mixed.nPx / FRAMES, (double)mixed.nSpan / FRAMES,
         (double)tMap.nPx / FRAMES, (double)tText.nPx / FRAMES,
         (double)tDots.nPx / FRAMES, (double)tSpan.nSpan / FRAMES);

  // ---- strategy instances -----------------------------------------------------
  StratFwSplice A; StratNaive B; StratFinger C; StratGap D; StratStaging E; StratFlat F;
  std::vector<IStrat *> all = {&A, &B, &C, &D, &E, &F};
  RefCanvas ref;

  // ---- verification: every strategy == reference, every frame, every trace ----
  printf("verifying pixel-exactness on all traces ... ");
  fflush(stdout);
  for (const Trace *t : {&mixed, &tMap, &tText, &tDots, &tSpan})
    if (!verifyTrace(*t, all, ref)) { printf("FAILED (%s)\n", t->label); return 1; }
  printf("OK (6 strategies x 5 traces x %d frames, flattened lines + encoded size)\n\n", FRAMES);

  // ---- mixed-frame stats (representation state at finalize; untimed pass) -----
  struct MixStat { double pctRuns, meanRuns, explodesPerFrame; };
  std::vector<MixStat> mstat(all.size());
  {
    for (auto *s : all) s->resetCounters();
    // replay mixed once more, sampling state at each frame end
    std::vector<double> pr(all.size(), 0), mr(all.size(), 0);
    int frames = 0;
    for (size_t i = 0; i < mixed.ops.size(); i++) {
      const Op &o = mixed.ops[i];
      switch (o.kind) {
        case K_CLEAR: for (auto *s : all) s->clear(o.c); break;
        case K_PX:    for (auto *s : all) s->px(o.x, o.y, o.c); break;
        case K_SPAN:  for (auto *s : all) s->span(o.x, o.w, o.y, o.c); break;
        case K_END:
          for (size_t si = 0; si < all.size(); si++) {
            all[si]->finalize();
            int rl = all[si]->runsLines();
            pr[si] += 100.0 * rl / H;
            mr[si] += rl ? (double)all[si]->runsTotal() / rl : 0.0;
          }
          frames++;
          break;
      }
    }
    for (size_t si = 0; si < all.size(); si++)
      mstat[si] = {pr[si] / frames, mr[si] / frames,
                   (double)all[si]->explodes() / frames};
  }

  // ---- timing ------------------------------------------------------------------
  std::vector<uint8_t> comp((size_t)H * STRIDE);
  const int REPS = 3;
  auto benchAll = [&](const Trace &t, Acc out[6]) {
    out[0] = benchStrategy(A, t, comp, REPS);
    out[1] = benchStrategy(B, t, comp, REPS);
    out[2] = benchStrategy(C, t, comp, REPS);
    out[3] = benchStrategy(D, t, comp, REPS);
    out[4] = benchStrategy(E, t, comp, REPS);
    out[5] = benchStrategy(F, t, comp, REPS);
  };
  Acc rMixed[6], rMap[6], rText[6], rDots[6], rSpan[6];
  benchAll(mixed, rMixed);
  benchAll(tMap, rMap);
  benchAll(tText, rText);
  benchAll(tDots, rDots);
  benchAll(tSpan, rSpan);

  // ---- report -------------------------------------------------------------------
  printf("## Mixed frame (%.0f px-ops + %.0f spans + 1 clear per frame; host, min of %d reps)\n\n",
         (double)mixed.nPx / FRAMES, (double)mixed.nSpan / FRAMES, REPS);
  printf("| strategy | draw ms/f | finalize ms/f | encode ms/f | TOTAL ms/f | ns/px-op | %%RUNS lines | runs/line | explodes/f |\n");
  printf("|---|---|---|---|---|---|---|---|---|\n");
  for (int i = 0; i < 6; i++) {
    double d = (double)rMixed[i].drawNs / FRAMES / 1e6;
    double fz = (double)rMixed[i].finNs / FRAMES / 1e6;
    double en = (double)rMixed[i].encNs / FRAMES / 1e6;
    double nsop = (double)(rMixed[i].drawNs + rMixed[i].finNs) / (double)mixed.nPx;
    printf("| %s | %.3f | %.3f | %.3f | **%.3f** | %.1f | %.1f%% | %.1f | %.1f |\n",
           all[i]->name(), d, fz, en, d + fz + en, nsop,
           mstat[i].pctRuns, mstat[i].meanRuns, mstat[i].explodesPerFrame);
  }
  printf("\n(ns/px-op = (draw+finalize) / pixel-ops; includes the frame clear and the 40 spans, "
         "which are <1%% of ops. encode bytes/frame: %.0f — identical across strategies.)\n\n",
         (double)rMixed[0].encBytes / FRAMES);

  printf("## Per-workload insertion cost (draw+finalize ns per pixel-op; spans column = ns per span)\n\n");
  printf("| strategy | (a) map ns/px | (b) text ns/px | (c) dots ns/px | (d) spans ns/span |\n");
  printf("|---|---|---|---|---|\n");
  for (int i = 0; i < 6; i++) {
    printf("| %s | %.1f | %.1f | %.1f | %.1f |\n", all[i]->name(),
           (double)(rMap[i].drawNs + rMap[i].finNs) / (double)tMap.nPx,
           (double)(rText[i].drawNs + rText[i].finNs) / (double)tText.nPx,
           (double)(rDots[i].drawNs + rDots[i].finNs) / (double)tDots.nPx,
           (double)(rSpan[i].drawNs + rSpan[i].finNs) / (double)tSpan.nSpan);
  }
  printf("\n## Per-workload TOTAL ms/frame (draw + finalize + encode)\n\n");
  printf("| strategy | (a) map | (b) text | (c) dots | (d) spans | mixed |\n");
  printf("|---|---|---|---|---|---|\n");
  for (int i = 0; i < 6; i++) {
    auto tot = [&](Acc *r) {
      return (double)(r[i].drawNs + r[i].finNs + r[i].encNs) / FRAMES / 1e6;
    };
    printf("| %s | %.3f | %.3f | %.3f | %.3f | %.3f |\n", all[i]->name(),
           tot(rMap), tot(rText), tot(rDots), tot(rSpan), tot(rMixed));
  }

  printf("\nHOST-vs-XTENSA: host is out-of-order with GB/s caches; ESP32-S3 LX7 is in-order\n"
         "@240 MHz (SRAM ~1cyc, PSRAM ~40+cyc via 32KB cache). Structures are 96-320 B/line\n"
         "and accessed sequentially, so RANKINGS should transfer; absolute ns are ~8-15x\n"
         "larger on device. No strategy needs unaligned 32-bit loads. memmove/memcpy of\n"
         "<=96 B on Xtensa has a fixed call overhead (~30-60 cyc) that the host hides —\n"
         "this UNDERSTATES the advantage of E (fewest moved bytes per px) on device.\n");
  return 0;
}
