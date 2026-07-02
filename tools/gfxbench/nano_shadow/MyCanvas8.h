// ============================================================================
//  nano_shadow/MyCanvas8.h — NanoCanvas: the dual-mode per-line canvas, presented
//  as a drop-in `class MyCanvas8` (same name + public surface as the real
//  /MyCanvas8.h BOARD_C||BOARD_D branch) so the bench — and later the firmware —
//  selects it purely by include path.
//
//  packed4 == false : behaves EXACTLY like the original 8-bit canvas (the delegate
//                     code below is copied verbatim from /MyCanvas8.h).
//  packed4 == true  : each line is independently in one of two modes:
//
//    RUNS — the line's slot holds a sorted run-list of uint16_t entries
//           (x_start << 4) | color; a run ends at the next entry's x (last ends
//           at W). fillScreen(c) = every line 1 run, O(H). Span writes SPLICE
//           into the list (find, memmove-free rebuild into a stack temp, insert
//           with same-color merge on both edges); pixels are 1-px splices. Most
//           of the RLE *encode* is therefore fused into drawing itself and
//           encodeFrame() is near-free for these lines.
//    FLAT — the slot holds plain packed4 nibbles; every op is the original
//           packed4 fast path (per-line addressing == the real canvas's global
//           addressing when W is even — all real panels: 480 / 450).
//
//    A splice that would push the run count past RUN_CAP = 48 (96 B of the
//    >= 225 B slot) EXPLODES the line: the spliced list is rendered to flat
//    nibbles (stack temp, memcpy into the slot) and the line goes FLAT. That is
//    the self-tuning fallback: scattered-heavy lines (ND map, text rows) become
//    flat once and never pay splice costs again this frame — never worse than
//    today's packed4 canvas.
//
//  Storage: the caller's useBuffer() block, H fixed slots of PRLE_STRIDE(W)
//  bytes — same total size AND layout as a flat packed4 canvas (for even W), so
//  getBuffer() compatibility holds. Side arrays (mode/runCount, ~3 B/line) are
//  heap-allocated by the canvas (allowed by spec §6; PackRLE.h itself stays
//  allocation-free).
//
//  Raw-access contract (the firmware pokes buffers — attitude sampler etc.):
//  call flatten(y0, y1) BEFORE poking rows via getBuffer(); flatten marks those
//  lines FLAT so the side-state agrees with the raw bytes. getBuffer() itself
//  flattens the WHOLE canvas first and is then byte-identical to flat packed4.
//
//  Device notes (host prototype; costs the host won't show): run entries are
//  read/written as uint16_t inside the slot — the buffer must be 2-aligned and
//  the stride even (true for W=480/450; odd-W canvases are codec-testable but
//  not layout-compatible with the real global-nibble-index canvas anyway).
// ============================================================================
#pragma once
#include "config.h"            // board palette config (same include as the real header)
#include <Adafruit_GFX.h>
#ifndef NANO_SHADOW_NO_FONTS   // test harness compiles the REAL header in the same TU;
#include <Fonts/FreeSans9pt7b.h>   // the Adafruit font headers have no include guards,
#include <Fonts/FreeMono9pt7b.h>   // so it defines this to skip the second inclusion.
#endif
#include "../PackRLE.h"

class MyCanvas8 : public GFXcanvas8 {
public:
  bool packed4 = false;        // false = 8-bit (default), true = 4-bit packed dual-mode
  static constexpr int RUN_CAP    = 48;    // explode threshold (96 B of the slot)
  static constexpr int NANO_MAX_W = 1024;  // stack render temp = PRLE_STRIDE(1024) = 512 B

  MyCanvas8(uint16_t w, uint16_t h, bool allocate_buffer = false) : GFXcanvas8(w, h, false) {
    (void)allocate_buffer;     // these canvases always use an external buffer (useBuffer)
    setRotationMatrix();
    lineStride = (uint16_t)PRLE_STRIDE(w);
    // Effective cap: never more entries than the slot itself can hold. Degenerate tiny
    // widths (slot < 1 entry) or W > NANO_MAX_W force permanent FLAT (still correct).
    effCap = (int)(lineStride / 2);
    if (effCap > RUN_CAP) effCap = RUN_CAP;
    if (w > NANO_MAX_W) effCap = 0;
    lineMode = new uint8_t[h];
    runCount = new uint16_t[h];
    memset(lineMode, M_FLAT, h);           // caller buffer contents unknown -> flat
    memset(runCount, 0, (size_t)h * sizeof(uint16_t));
  }
  ~MyCanvas8() { delete[] lineMode; delete[] runCount; }

  float rotA, rotB, offX, offY;
  bool  identity;
  void setRotationMatrix(float angle = 0, float x = 0, float y = 0) {
    rotA = cosf(angle); rotB = sinf(angle); offX = x; offY = y;
    identity = (angle == 0.0f && x == 0.0f && y == 0.0f);
  }

  // 4-bit nibble write, clipped, no rotation (same semantics as the real putNib; in
  // dual-mode it routes through the mode dispatch instead of a raw nibble RMW).
  inline void putNib(int16_t x, int16_t y, uint8_t c) {
    if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
    if (packed4) { pix4(x, y, c); return; }
    int32_t i = (int32_t)y * WIDTH + x;    // !packed4: mirror the real nibble RMW verbatim
    uint8_t *p = buffer + (i >> 1);
    if (i & 1) *p = (*p & 0xF0) | (c & 0x0F);
    else       *p = (*p & 0x0F) | ((c & 0x0F) << 4);
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) override {
    if (!identity) {                       // ND compass rotation matrix (verbatim float
      float x_ = x - offX, y_ = y - offY;  // math from the real canvas -> bit-identical)
      x = (int16_t)(rotA * x_ - rotB * y_ + offX);
      y = (int16_t)(rotA * y_ + rotB * x_ + offY);
    }
    if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
    if (packed4) pix4(x, y, (uint8_t)color);
    else buffer[(int32_t)y * WIDTH + x] = (uint8_t)color;
  }
  void fastDrawPixel(int16_t x, int16_t y, uint16_t color) {
    if (packed4) putNib(x, y, (uint8_t)color);
    else GFXcanvas8::drawPixel(x, y, color);
  }
  // Identity fast path for glyph pixels (skips virtual dispatch + rotation re-check),
  // exactly like the real canvas; falls back to drawPixel for the rotated ND.
  void writePixel(int16_t x, int16_t y, uint16_t color) override {
    if (identity) {
      if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
      if (packed4) pix4(x, y, (uint8_t)color);
      else buffer[(int32_t)y * WIDTH + x] = (uint8_t)color;
      return;
    }
    drawPixel(x, y, color);
  }

  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) override {
    if (!identity) { for (int16_t i = 0; i < w; i++) drawPixel(x + i, y, color); return; }
    if (w <= 0 || y < 0 || y >= HEIGHT) return;
    if (x < 0) { w += x; x = 0; }
    if (x + w > WIDTH) w = WIDTH - x;
    if (w <= 0) return;
    if (!packed4) { memset(buffer + (int32_t)y * WIDTH + x, (uint8_t)color, w); return; }
    uint8_t c = color & 0x0F;
    if (lineMode[y] == M_RUNS) { splice(y, x, x + w, c); return; }   // O(runs), no pixels touched
    // FLAT: the original packed4 span path (odd lead / byte memset / even tail)
    uint8_t *row = slot(y);
    if (x & 1) { uint8_t *p = row + (x >> 1); *p = (*p & 0xF0) | c; x++; w--; }
    int bytes = w >> 1;
    if (bytes) { memset(row + (x >> 1), (uint8_t)((c << 4) | c), bytes); x += bytes * 2; w -= bytes * 2; }
    if (w == 1) { uint8_t *p = row + (x >> 1); *p = (*p & 0x0F) | (c << 4); }
  }

  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) override {
    if (!identity) { for (int16_t i = 0; i < h; i++) drawPixel(x, y + i, color); return; }
    if (h <= 0 || x < 0 || x >= WIDTH) return;
    if (y < 0) { h += y; y = 0; }
    if (y + h > HEIGHT) h = HEIGHT - y;
    if (h <= 0) return;
    if (!packed4) {
      uint8_t *pp = buffer + (int32_t)y * WIDTH + x, c = (uint8_t)color;
      for (int16_t i = 0; i < h; i++) { *pp = c; pp += WIDTH; }
      return;
    }
    // Per-line 1-px splices (RUNS) / nibble RMWs (FLAT). Runs tolerate scattered
    // pixels gracefully until a line gets busy, then it explodes to FLAT once.
    uint8_t c = color & 0x0F;
    for (int16_t i = 0; i < h; i++) pix4(x, y + i, c);
  }

  void fillScreen(uint16_t color) override {
    if (!packed4) { memset(buffer, (uint8_t)color, (int32_t)WIDTH * HEIGHT); return; }
    uint8_t c = color & 0x0F;
    if (effCap < 1) {                      // degenerate width: permanent FLAT
      memset(buffer, (uint8_t)((c << 4) | c), (size_t)lineStride * (size_t)HEIGHT);
      memset(lineMode, M_FLAT, HEIGHT);
      return;
    }
    for (int y = 0; y < HEIGHT; y++) {     // O(H): 1 run per line, no pixel writes at all
      lineMode[y] = M_RUNS; runCount[y] = 1; runsOf(y)[0] = (uint16_t)c;   // x=0, color c
    }
  }

  void useBuffer(uint8_t *b) {
    buffer = b;
    if (lineMode) memset(lineMode, M_FLAT, HEIGHT);   // new raw contents -> trust as flat
  }
  uint8_t textScale = 1;
  void setTextSize(uint8_t s) { GFXcanvas8::setTextSize((uint8_t)(s * textScale)); }

  // Buffer bytes for a w*h canvas in the given format (same as the real canvas).
  static size_t bufBytes(uint16_t w, uint16_t h, bool p4) { return p4 ? (((size_t)w * h + 1) >> 1) : ((size_t)w * h); }

  // ---- compatibility escape hatches (the firmware pokes raw buffers) --------
  // Force lines [y0, y1) to FLAT (render run-lists to packed nibbles in place).
  // Call before any external raw write to those rows; afterwards the side-state
  // matches the bytes, so raw pokes are safe (that's the attitude-sampler path).
  void flatten(int y0, int y1) {
    if (!packed4) return;
    if (y0 < 0) y0 = 0;
    if (y1 > HEIGHT) y1 = HEIGHT;
    for (int y = y0; y < y1; y++)
      if (lineMode[y] == M_RUNS) explodeTo(y, runsOf(y), runCount[y]);
  }
  // Whole-canvas raw access: flatten everything first -> layout is byte-identical
  // to a flat packed4 canvas (even W). Shadows GFXcanvas8::getBuffer().
  uint8_t *getBuffer() {
    if (packed4) flatten(0, HEIGHT);
    return buffer;
  }

  // Frame finalize (replaces BOARD_D's amoEncodeRegion / any encode pass): encode
  // lines [y0, y1) into REGION-RELATIVE slots comp + (y-y0)*stride, lengths into
  // lineLen[y-y0]. RUNS lines cost O(runs); FLAT lines take the word-at-a-time
  // scan. Every length is <= PRLE_STRIDE(W) by the codec's hard bound.
  void encodeFrame(uint8_t *comp, uint16_t *lineLen, size_t stride, int y0, int y1) {
    if (!packed4) return;                  // 8-bit canvases keep their RLE332 path
    if (y0 < 0) y0 = 0;
    if (y1 > HEIGHT) y1 = HEIGHT;
    for (int y = y0; y < y1; y++) {
      uint8_t *dst = comp + (size_t)(y - y0) * stride;
      size_t len = (lineMode[y] == M_RUNS)
                     ? prle_encode_runs(runsOf(y), runCount[y], WIDTH, dst)
                     : prle_encode_flat(slot(y), WIDTH, dst);
      lineLen[y - y0] = (uint16_t)len;
    }
  }
  // Bench stats.
  bool lineIsRuns(int y) const { return packed4 && lineMode[y] == M_RUNS; }
  int  lineRuns(int y)   const { return (packed4 && lineMode[y] == M_RUNS) ? runCount[y] : 0; }

private:
  enum { M_RUNS = 0, M_FLAT = 1 };
  uint8_t  *lineMode = nullptr;            // per-line mode
  uint16_t *runCount = nullptr;            // valid while mode == M_RUNS
  uint16_t  lineStride = 0;                // PRLE_STRIDE(WIDTH), fixed slot bytes
  int       effCap = 0;                    // min(RUN_CAP, slot capacity in entries)

  inline uint8_t  *slot(int y)   { return buffer + (size_t)y * lineStride; }
  inline uint16_t *runsOf(int y) { return (uint16_t *)slot(y); }   // even stride: aligned

  // Single in-bounds packed4 pixel write, mode-dispatched.
  inline void pix4(int16_t x, int16_t y, uint8_t c) {
    if (lineMode[y] == M_FLAT) {           // original nibble RMW, per-line addressed
      uint8_t *p = slot(y) + (x >> 1);
      if (x & 1) *p = (*p & 0xF0) | (c & 0x0F);
      else       *p = (*p & 0x0F) | ((c & 0x0F) << 4);
    } else {
      splice(y, x, x + 1, (uint8_t)(c & 0x0F));
    }
  }

  // Render a run-list to flat packed nibbles (dst = lineStride bytes). Runs are
  // contiguous from x=0, so the odd-x lead RMW always reads a high nibble the
  // previous run just wrote; an even single tail stores the whole byte (pad = 0).
  void renderRunsTo(const uint16_t *e, int n, uint8_t *dst) {
    for (int k = 0; k < n; k++) {
      int x = e[k] >> 4;
      uint8_t c = (uint8_t)(e[k] & 0x0F);
      int xe = (k + 1 < n) ? (e[k + 1] >> 4) : WIDTH;
      int len = xe - x;
      if (len && (x & 1)) { uint8_t *p = dst + (x >> 1); *p = (uint8_t)((*p & 0xF0) | c); x++; len--; }
      if (len >= 2) { memset(dst + (x >> 1), (uint8_t)((c << 4) | c), (size_t)(len >> 1)); x += len & ~1; len &= 1; }
      if (len) dst[x >> 1] = (uint8_t)(c << 4);
    }
  }
  // Explode: render list e (may be the slot itself, or a splice temp) to flat and
  // switch the line to FLAT. Stack temp so rendering never reads what it writes.
  void explodeTo(int y, const uint16_t *e, int n) {
    uint8_t tmp[PRLE_STRIDE(NANO_MAX_W)];
    renderRunsTo(e, n, tmp);
    memcpy(slot(y), tmp, lineStride);
    lineMode[y] = M_FLAT;
  }

  // Splice [x0, x1) of color c into a RUNS line (0 <= x0 < x1 <= WIDTH, callers
  // clip). Rebuild into a stack temp (grows by at most +2 entries: the inserted
  // run and the resume split), merging same-color neighbours on both edges; then
  // either commit (memcpy back) or explode if the count would pass the cap.
  void splice(int y, int x0, int x1, uint8_t c) {
    uint16_t *e = runsOf(y);
    int n = runCount[y];
    uint16_t tmp[RUN_CAP + 2];
    int m = 0, k = 0;
    // 1. runs ending at or before x0 pass through untouched
    while (k < n) {
      int xe = (k + 1 < n) ? (e[k + 1] >> 4) : WIDTH;
      if (xe > x0) break;
      tmp[m++] = e[k++];
    }
    // 2. run containing x0: keep its left part if it starts before x0
    if (k < n && (e[k] >> 4) < x0) tmp[m++] = e[k];
    // 3. the new run — unless the left neighbour already has color c (merge)
    if (!(m > 0 && (tmp[m - 1] & 0x0F) == c)) tmp[m++] = (uint16_t)((x0 << 4) | c);
    // 4. resume color at x1 = color of the old run containing x1 (runs are
    //    contiguous, so the first run ending past x1 starts at or before it)
    int j = k;
    while (j < n) {
      int xe = (j + 1 < n) ? (e[j + 1] >> 4) : WIDTH;
      if (xe > x1) break;
      j++;
    }
    if (j < n) {                            // x1 < WIDTH (otherwise nothing resumes)
      uint8_t rc = (uint8_t)(e[j] & 0x0F);
      if (rc != c) tmp[m++] = (uint16_t)((x1 << 4) | rc);   // rc == c: right merge
    }
    // 5. tail: runs starting strictly after x1 (run j itself was re-anchored above;
    //    old-list adjacency guarantees no same-color neighbours appear here)
    for (int t = j + 1; t < n; t++) tmp[m++] = e[t];

    if (m > effCap) { explodeTo(y, tmp, m); return; }        // RUN_CAP explode
    memcpy(e, tmp, (size_t)m * sizeof(uint16_t));
    runCount[y] = (uint16_t)m;
  }
};
