#pragma once
#include "config.h"            // BOARD_C enables the optional 4-bit packed canvas (below)
#include <Adafruit_GFX.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Fonts/FreeMono9pt7b.h>

#if (BOARD_C || BOARD_D) && !defined(SVG_RENDER)
#include "PackRLE.h"
// ============================================================================
//  MyCanvas8 — BOARD_C / BOARD_D: a palette canvas that is EITHER 8-bit (1 px/byte)
//  or 4-bit PACKED (2 px/byte), selected per-instance by `packed4`; and, for packed
//  canvases, optionally DUAL-MODE per line (`dualMode`):
//
//    RUNS — the line's slot holds a sorted run-list of uint16_t (x_start<<4)|color
//           entries (a run ends at the next entry's x; the last ends at W).
//           fillScreen = 1 run/line, O(H) — no pixel writes at all. Span fills
//           SPLICE into the list (O(runs), same-color merge both edges); single
//           pixels are 1-px splices. Most of the PackRLE *encode* is thereby fused
//           into drawing: encodeFrame() emits RUNS lines via prle_encode_runs with
//           no pixel scan.
//    FLAT — plain packed4 nibbles; every op is the original packed4 fast path.
//           A splice that would pass RUN_CAP EXPLODES the line to FLAT (render +
//           memcpy, once) — scattered-heavy lines (moving map, text rows) demote
//           themselves and never pay splice costs again that frame, so dual-mode
//           is never worse than the flat canvas.
//
//  dualMode == false (default): every line stays FLAT forever — bit-identical
//  behavior to the original packed4 canvas (BOARD_C ships this way until its
//  composite is dual-mode-aware). Only fillScreen() consults the flag; the pixel
//  paths just see all-FLAT side-state.
//
//  RAW-ACCESS CONTRACT (attitude sampler + any composite/blit that reads bytes):
//  call flatten(y0, y1) before poking/reading rows via rawBuffer(); getBuffer()
//  flattens the whole canvas and is then byte-identical to a flat packed4 canvas.
//
//  4-bit nibble convention (WIDTH even -> rows byte-aligned): even x -> HIGH
//  nibble; a byte is (px[even]<<4)|px[odd]. The compass uses the rotation MATRIX
//  (setRotationMatrix), handled in drawPixel for all formats.
//  Fuzz coverage: tools/gfxbench/run_tests.sh (codec roundtrips + 10k-frame canvas
//  equivalence incl. splice/merge/explode paths, byte-identical vs flat).
// ============================================================================
class MyCanvas8 : public GFXcanvas8 {
public:
  bool packed4  = false;       // false = 8-bit (default), true = 4-bit packed
  bool dualMode = false;       // packed4 only: enable per-line RUNS/FLAT (see above)
  // SPLICE POLICY (device-measured; the naive splice-everything policy collapsed to
  // 9 fps): only LINE SPANS (H/V line segments) splice into RUNS lines — their lists
  // stay tiny, so a splice is a ~16-entry rebuild. SCATTERED pixels (drawPixel /
  // writePixel / putNib: text glyphs, map Bresenham) EXPLODE the line on first touch
  // and then run at full flat speed. Pure-span rows (fills, frames, blank bands) are
  // what dual-mode is for — they never see a pixel and encode for free.
  static constexpr int RUN_CAP    = 16;    // splice list cap: small = cheap rebuilds,
                                           // busy rows demote on their first pixel anyway
  static constexpr int NANO_MAX_W = 1024;  // stack render temp = PRLE_STRIDE(1024) = 512 B

  MyCanvas8(uint16_t w, uint16_t h, bool allocate_buffer = false) : GFXcanvas8(w, h, false) {
    (void)allocate_buffer;     // these canvases always use an external buffer (useBuffer)
    setRotationMatrix();
    lineStride = (uint16_t)PRLE_STRIDE(w);
    effCap = (int)(lineStride / 2);        // never more entries than the slot holds
    if (effCap > RUN_CAP) effCap = RUN_CAP;
    if (w > NANO_MAX_W) effCap = 0;        // degenerate: permanent FLAT (still correct)
    lineMode   = new uint8_t[h];
    runCount   = new uint16_t[h];
    stickyFlat = new uint8_t[h];
    memset(lineMode, M_FLAT, h);
    memset(runCount, 0, (size_t)h * sizeof(uint16_t));
    memset(stickyFlat, 0, h);
  }
  ~MyCanvas8() { delete[] lineMode; delete[] runCount; delete[] stickyFlat; }

  float rotA, rotB, offX, offY;
  bool  identity;
  void setRotationMatrix(float angle = 0, float x = 0, float y = 0) {
    rotA = cosf(angle); rotB = sinf(angle); offX = x; offY = y;
    identity = (angle == 0.0f && x == 0.0f && y == 0.0f);
  }

  // 4-bit "fast drawPixel": clipped, unrotated; mode-dispatched in dual-mode.
  inline void putNib(int16_t x, int16_t y, uint8_t c) {
    if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
    if (packed4) { pix4(x, y, c); return; }
    int32_t i = (int32_t)y * WIDTH + x;    // 8-bit instances: original nibble RMW semantics
    uint8_t *p = buffer + (i >> 1);
    if (i & 1) *p = (*p & 0xF0) | (c & 0x0F);
    else       *p = (*p & 0x0F) | ((c & 0x0F) << 4);
  }

  void drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (!identity) {                                          // ND compass rotation matrix
      float x_ = x - offX, y_ = y - offY;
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
  // Text/glyphs are drawn a pixel at a time via writePixel(). Override it so the common
  // identity case skips the virtual drawPixel() dispatch and the rotation re-check on
  // every glyph pixel. Falls back to drawPixel() for the rotated ND labels.
  void writePixel(int16_t x, int16_t y, uint16_t color) {
    if (identity) {
      if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
      if (packed4) pix4(x, y, (uint8_t)color);
      else buffer[(int32_t)y * WIDTH + x] = (uint8_t)color;
      return;
    }
    drawPixel(x, y, color);
  }

  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
    if (!identity) { for (int16_t i = 0; i < w; i++) drawPixel(x + i, y, color); return; }
    if (w <= 0 || y < 0 || y >= HEIGHT) return;
    if (x < 0) { w += x; x = 0; }
    if (x + w > WIDTH) w = WIDTH - x;
    if (w <= 0) return;
    if (!packed4) { memset(buffer + (int32_t)y * WIDTH + x, (uint8_t)color, w); return; }
    uint8_t c = color & 0x0F;
    if (lineMode[y] == M_RUNS) { splice(y, x, x + w, c); return; }   // O(runs), no pixels touched
    uint8_t *row = slot(y);                // FLAT: odd lead / byte memset / even tail
    if (x & 1) { uint8_t *p = row + (x >> 1); *p = (*p & 0xF0) | c; x++; w--; }
    int bytes = w >> 1;
    if (bytes) { memset(row + (x >> 1), (uint8_t)((c << 4) | c), bytes); x += bytes * 2; w -= bytes * 2; }
    if (w == 1) { uint8_t *p = row + (x >> 1); *p = (*p & 0x0F) | (c << 4); }
  }

  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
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
    // Per-line: a V line is a SPAN op, so RUNS lines take a 1-px splice (cheap at
    // RUN_CAP-sized lists) instead of exploding — frame verticals through blank
    // bands keep those rows in run form. FLAT lines take the strided nibble RMW.
    uint8_t c = color & 0x0F;
    for (int16_t i = 0; i < h; i++) {
      int yy = y + i;
      if (lineMode[yy] == M_RUNS) { splice(yy, x, x + 1, c); continue; }
      uint8_t *p = slot(yy) + (x >> 1);
      if (x & 1) *p = (*p & 0xF0) | c;
      else       *p = (*p & 0x0F) | (uint8_t)(c << 4);
    }
  }

  // Row-major fillRect: one drawFastHLine per row instead of Adafruit's per-COLUMN
  // VLine loop — a memset per row on FLAT lines and a single splice per row on RUNS
  // lines (Adafruit's column order would cost w separate ops per line). This is also
  // what keeps big mask rects span-shaped for dual-mode.
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (!identity) { Adafruit_GFX::fillRect(x, y, w, h, color); return; }
    for (int16_t j = 0; j < h; j++) drawFastHLine(x, y + j, w, color);
  }

  void fillScreen(uint16_t color) {
    if (!packed4) { memset(buffer, (uint8_t)color, (int32_t)WIDTH * HEIGHT); return; }
    uint8_t c = color & 0x0F;
    if (dualMode && effCap >= 1) {
      // STICKY-FLAT: a line that exploded last frame almost certainly explodes again
      // (content is stable frame-to-frame: tape/text/map rows stay busy, sky/mask rows
      // stay clean), so it starts this frame FLAT (one memset row) instead of paying a
      // runs-reset + render + 225B explode-copy every frame. Clean lines get the O(1)
      // run reset and encode for free. Sticky decays every STICKY_DECAY frames so rows
      // whose content moved away (tape numbers scrolled, map rotated) re-probe RUNS.
      uint8_t fill2 = (uint8_t)((c << 4) | c);
      if (++frameNo >= STICKY_DECAY) { frameNo = 0; memset(stickyFlat, 0, HEIGHT); }
      for (int y = 0; y < HEIGHT; y++) {
        if (stickyFlat[y]) { memset(slot(y), fill2, lineStride); lineMode[y] = M_FLAT; }
        else               { lineMode[y] = M_RUNS; runCount[y] = 1; runsOf(y)[0] = (uint16_t)c; }
      }
      return;
    }
    memset(buffer, (uint8_t)((c << 4) | c), ((int32_t)WIDTH * HEIGHT + 1) >> 1);
  }

  void useBuffer(uint8_t *b) {
    buffer = b;
    if (lineMode) memset(lineMode, M_FLAT, HEIGHT);   // raw contents unknown -> trust as flat
  }
  uint8_t textScale = 1;
  void setTextSize(uint8_t s) { GFXcanvas8::setTextSize((uint8_t)(s * textScale)); }

  // Buffer bytes for a w*h canvas in the given format.
  static size_t bufBytes(uint16_t w, uint16_t h, bool p4) { return p4 ? (((size_t)w * h + 1) >> 1) : ((size_t)w * h); }

  // ---- raw-access + finalize API (see contract above) -----------------------
  // Force lines [y0, y1) to FLAT so their slot bytes are plain packed nibbles.
  void flatten(int y0, int y1) {
    if (!packed4) return;
    if (y0 < 0) y0 = 0;
    if (y1 > HEIGHT) y1 = HEIGHT;
    for (int y = y0; y < y1; y++)
      if (lineMode[y] == M_RUNS) explodeTo(y, runsOf(y), runCount[y]);
  }
  // Raw buffer WITHOUT flattening — only for code that flatten()ed its rows first.
  uint8_t *rawBuffer() { return buffer; }
  // Whole-canvas raw access: flattens everything (byte-identical to flat packed4).
  uint8_t *getBuffer() {
    if (packed4) flatten(0, HEIGHT);
    return buffer;
  }
  // Frame finalize: encode lines [y0, y1) into REGION-RELATIVE fixed slots
  // comp + (y-y0)*stride with lengths in lineLen[y-y0]. RUNS lines cost O(runs)
  // (the draw already did the compression); FLAT lines take the word-at-a-time
  // scan. Every length <= PRLE_STRIDE(W) by the codec's proven bound.
  void encodeFrame(uint8_t *comp, uint16_t *lineLen, size_t stride, int y0, int y1) {
    if (!packed4) return;
    if (y0 < 0) y0 = 0;
    if (y1 > HEIGHT) y1 = HEIGHT;
    for (int y = y0; y < y1; y++) {
      uint8_t *dst = comp + (size_t)(y - y0) * stride;
      lineLen[y - y0] = (uint16_t)((lineMode[y] == M_RUNS)
                          ? prle_encode_runs(runsOf(y), runCount[y], WIDTH, dst)
                          : prle_encode_flat(slot(y), WIDTH, dst));
    }
  }
  bool lineIsRuns(int y) const { return packed4 && lineMode[y] == M_RUNS; }   // telemetry
  int  lineRuns(int y)   const { return (packed4 && lineMode[y] == M_RUNS) ? runCount[y] : 0; }

private:
  enum { M_RUNS = 0, M_FLAT = 1 };
  static constexpr int STICKY_DECAY = 128;  // frames between sticky-flat re-probes
  uint8_t  *lineMode   = nullptr;          // per-line mode
  uint16_t *runCount   = nullptr;          // valid while mode == M_RUNS
  uint8_t  *stickyFlat = nullptr;          // exploded last frame -> start FLAT next frame
  uint16_t  lineStride = 0;                // PRLE_STRIDE(WIDTH) — slot bytes per line
  int       effCap  = 0;                   // min(RUN_CAP, slot capacity in entries)
  int       frameNo = 0;                   // sticky decay counter (bumped in fillScreen)

  inline uint8_t  *slot(int y)   { return buffer + (size_t)y * lineStride; }
  inline uint16_t *runsOf(int y) { return (uint16_t *)slot(y); }   // even stride: 2-aligned

  // Single in-bounds packed4 pixel write. With dualMode off every line is FLAT, so
  // this is the original nibble RMW plus one predictable branch. A pixel landing on
  // a RUNS line EXPLODES it first (scattered content = flat is the right home; a
  // per-pixel splice measured 10-20x slower on device).
  inline void pix4(int16_t x, int16_t y, uint8_t c) {
    if (lineMode[y] != M_FLAT) explodeTo(y, runsOf(y), runCount[y]);
    uint8_t *p = slot(y) + (x >> 1);
    if (x & 1) *p = (*p & 0xF0) | (c & 0x0F);
    else       *p = (*p & 0x0F) | ((c & 0x0F) << 4);
  }

  // Render a run-list to flat packed nibbles (dst = lineStride bytes). Runs are
  // contiguous from x=0; an even single tail stores the whole byte (pad = 0).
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
  // Explode: render list e (the slot itself or a splice temp) to flat, go FLAT, and
  // remember the line as busy so the next fillScreen starts it flat (see sticky-flat).
  void explodeTo(int y, const uint16_t *e, int n) {
    uint8_t tmp[PRLE_STRIDE(NANO_MAX_W)];  // stack temp: rendering never reads its own writes
    renderRunsTo(e, n, tmp);
    memcpy(slot(y), tmp, lineStride);
    lineMode[y] = M_FLAT;
    stickyFlat[y] = 1;
  }

  // Splice [x0, x1) of color c into a RUNS line (callers clip). Rebuild into a stack
  // temp (grows by at most +2 entries), merging same-color neighbours on both edges;
  // commit, or explode to FLAT if the count would pass the cap.
  void splice(int y, int x0, int x1, uint8_t c) {
    uint16_t *e = runsOf(y);
    int n = runCount[y];
    uint16_t tmp[RUN_CAP + 2];
    int m = 0, k = 0;
    while (k < n) {                                        // runs ending at/before x0
      int xe = (k + 1 < n) ? (e[k + 1] >> 4) : WIDTH;
      if (xe > x0) break;
      tmp[m++] = e[k++];
    }
    if (k < n && (e[k] >> 4) < x0) tmp[m++] = e[k];        // left part of the split run
    if (!(m > 0 && (tmp[m - 1] & 0x0F) == c))              // the new run (merge left)
      tmp[m++] = (uint16_t)((x0 << 4) | c);
    int j = k;                                             // run containing x1 resumes after
    while (j < n) {
      int xe = (j + 1 < n) ? (e[j + 1] >> 4) : WIDTH;
      if (xe > x1) break;
      j++;
    }
    if (j < n) {
      uint8_t rc = (uint8_t)(e[j] & 0x0F);
      if (rc != c) tmp[m++] = (uint16_t)((x1 << 4) | rc);  // rc == c: right merge
    }
    for (int t = j + 1; t < n; t++) tmp[m++] = e[t];       // untouched tail
    if (m > effCap) { explodeTo(y, tmp, m); return; }      // RUN_CAP explode (one-way)
    memcpy(e, tmp, (size_t)m * sizeof(uint16_t));
    runCount[y] = (uint16_t)m;
  }
};

#else
// ---------------------------------------------------------------------------
//  8-bit palette canvas — BOARD_A (dual SPI) and BOARD_D (AMOLED) + the host SVG
//  generator. Unchanged from the original.
// ---------------------------------------------------------------------------
class MyCanvas8 : public GFXcanvas8 {
public:
  MyCanvas8(uint16_t w, uint16_t h, bool allocate_buffer = true) : GFXcanvas8(w, h, allocate_buffer) {
    setRotationMatrix();   // default to identity so drawPixel is a no-op transform
  }
  float rotA, rotB, offX, offY;
  bool  identity;                                                     // true when no rotation is set
  void setRotationMatrix(float angle = 0, float x = 0, float y = 0) {  //rotation angle around point
    rotA = cos(angle);
    rotB = sin(angle);
    offX = x;
    offY = y;
    identity = (angle == 0.0f && x == 0.0f && y == 0.0f);
  }
  void drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (identity) {                  // matrix identity (the common case): inline the canvas
      // rotation + a direct buffer write, avoiding the non-inlined GFXcanvas8::drawPixel call
      // on EVERY pixel. Byte-identical to the base path, now for ALL rotations (BOARD_C/D are
      // rot0; BOARD_A is rot2 PFD / rot1 ND -> the map's per-pixel draw gets this too).
      if ((uint16_t)x >= (uint16_t)_width || (uint16_t)y >= (uint16_t)_height) return;
      switch (rotation) {
        case 1: { int16_t t = x; x = WIDTH - 1 - y; y = t; } break;
        case 2: x = WIDTH - 1 - x; y = HEIGHT - 1 - y; break;
        case 3: { int16_t t = x; x = y; y = HEIGHT - 1 - t; } break;
      }
      buffer[(int32_t)y * WIDTH + x] = (uint8_t)color;
      return;
    }
    float x_ = x - offX;
    float y_ = y - offY;
    GFXcanvas8::drawPixel(rotA * x_ - rotB * y_ + offX, rotA * y_ + rotB * x_ + offY, color);
  }
  // Adafruit_GFX turns vertical/horizontal drawLine() into drawFastV/HLine,
  // which write the buffer directly and would BYPASS the rotation matrix — that
  // dropped the rotated compass tick marks. Route them through drawPixel() while
  // a rotation is active; keep the fast base path for the common (identity) case.
  // fillRect/text route through these; for the unrotated canvas write the buffer directly
  // (a clipped memset / strided store) instead of a non-inlined GFXcanvas8 call + rotation
  // switch per span. Byte-identical to the rot-0 base path. Big win for size-2 text (one
  // tiny call+switch per glyph pixel otherwise). Falls back for rot != 0 or active matrix.
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
    if (identity) {
      if (rotation == 0) {
        if (h <= 0 || x < 0 || x >= WIDTH) return;
        if (y < 0) { h += y; y = 0; }
        if (y + h > HEIGHT) h = HEIGHT - y;
        uint8_t *pp = buffer + (int32_t)y * WIDTH + x, c = (uint8_t)color;
        for (int16_t i = 0; i < h; i++) { *pp = c; pp += WIDTH; }
        return;
      }
      GFXcanvas8::drawFastVLine(x, y, h, color); return;
    }
    for (int16_t i = 0; i < h; i++) drawPixel(x, y + i, color);
  }
  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
    if (identity) {
      if (rotation == 0) {
        if (w <= 0 || y < 0 || y >= HEIGHT) return;
        if (x < 0) { w += x; x = 0; }
        if (x + w > WIDTH) w = WIDTH - x;
        if (w > 0) memset(buffer + (int32_t)y * WIDTH + x, (uint8_t)color, w);
        return;
      }
      GFXcanvas8::drawFastHLine(x, y, w, color); return;
    }
    for (int16_t i = 0; i < w; i++) drawPixel(x + i, y, color);
  }
  void fastDrawPixel(int16_t x, int16_t y, uint16_t color) {
    GFXcanvas8::drawPixel(x, y, color);
  }
  // Point the canvas at an externally-owned buffer (e.g. one placed in PSRAM
  // via heap_caps_malloc). Construct with allocate_buffer=false first; the
  // GFXcanvas8 destructor won't free a buffer it didn't allocate.
  void useBuffer(uint8_t *b) { buffer = b; }
  // Raw buffer access — same as getBuffer() here; exists so shared drawer code can
  // use one name across the flat 8-bit and dual-mode packed canvas variants.
  uint8_t *rawBuffer() { return getBuffer(); }
  // Per-canvas text magnification (1 = unchanged). The COMBINED build (larger
  // panel) sets this >1 so labels scale up with the bigger canvas. Adafruit's
  // size multiplier scales the built-in font AND custom GFX fonts alike, so this
  // one knob covers every setTextSize() the drawers issue on this canvas.
  uint8_t textScale = 1;
  void setTextSize(uint8_t s) { GFXcanvas8::setTextSize((uint8_t)(s * textScale)); }

#ifdef SVG_RENDER
  // Host SVG generator (tools/svggen) only: Adafruit_GFX's drawCircle/fillCircle/
  // drawTriangle/fillTriangle are non-virtual, so the recording canvas can't
  // intercept them as whole shapes. Re-declaring them here as virtual lets the
  // generator capture clean vector circles/polygons instead of rasterised pixels.
  // On the device build (SVG_RENDER undefined) none of this exists and the base
  // (non-virtual) GFX implementations are used exactly as before.
  virtual void drawCircle(int16_t x, int16_t y, int16_t r, uint16_t c) { Adafruit_GFX::drawCircle(x, y, r, c); }
  virtual void fillCircle(int16_t x, int16_t y, int16_t r, uint16_t c) { Adafruit_GFX::fillCircle(x, y, r, c); }
  virtual void drawTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t c) { Adafruit_GFX::drawTriangle(x0, y0, x1, y1, x2, y2, c); }
  virtual void fillTriangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1, int16_t x2, int16_t y2, uint16_t c) { Adafruit_GFX::fillTriangle(x0, y0, x1, y1, x2, y2, c); }
#endif
};
#endif  // BOARD_C dual-format vs 8-bit-only
