// ============================================================================
//  test_packrle.cpp — fuzz / correctness suite for PackRLE + NanoCanvas (SPEC §4).
//
//  1. Codec roundtrip: random 15-color lines (solids / spans / noise / mixes),
//     widths 1..640 including odd; encode_flat -> decode_flat == input; encoded
//     size <= PRLE_STRIDE(w) ALWAYS; decode_lut8/lut32 match per-pixel reference
//     conversions; encode_runs from the derived run-list is byte-identical to
//     encode_flat; malformed streams (escape+0xF, N==0, overrun, truncation) are
//     rejected by all three decoders; random-garbage decode never crashes (the
//     sanitizer build in run_tests.sh proves no OOB).
//  2. Canvas equivalence: identical random op sequences (fillScreen / H/V lines /
//     fillRect / drawLine / pixels / pixel storms / rotation-matrix batches /
//     flatten+raw-poke, random clipping incl. OOB coords) applied to the REAL
//     MyCanvas8 (packed4, compiled from /MyCanvas8.h under the repo BOARD_D
//     config — same (BOARD_C||BOARD_D) branch) and to NanoCanvas. After each
//     frame: encodeFrame -> decode == real rows, then flatten -> memcmp buffers
//     byte-identical. Plus the packed4==false delegate compared the same way.
//
//  Both canvas classes live in ONE translation unit: the real header is included
//  with `#define MyCanvas8 RealCanvas8` (token rename; every method is defined
//  in-class so no link-time symbols leak), then the shadow keeps the real name.
//  NANO_SHADOW_NO_FONTS skips the guard-less Adafruit font headers the real
//  header already pulled in.
//
//  Fixed RNG seed, no wall-clock anywhere: runs are fully reproducible.
//  Build + run: tools/gfxbench/run_tests.sh
// ============================================================================
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#include <vector>

#include "MyCanvas8.h"                 // PackCanvas (repo root via -I) — the ONE canvas
using RealCanvas8 = MyCanvas8;         // legacy test name; flat-mode instances are the
                                       // reference oracle for the dual-mode instances
#include "PackRLE.h"

// Historical 8-bit reference (the pre-unification BOARD_A canvas branch, verbatim):
// the oracle PackCanvas's packed4==false delegate must match byte-for-byte, including
// setRotation 0-3 fast paths and the rotation-matrix fallbacks.
class Ref8 : public GFXcanvas8 {
public:
  Ref8(uint16_t w, uint16_t h, bool alloc = true) : GFXcanvas8(w, h, alloc) { setRotationMatrix(); }
  float rotA, rotB, offX, offY;
  bool  identity;
  // Integer 16.16 affine, kept in LOCKSTEP with PackCanvas (updated together when
  // the rotation math changed from float-trunc to int-round in NanoGFX 1.3).
  int32_t rotAF = 65536, rotBF = 0, rotCXF = 32768, rotCYF = 32768;
  void setRotationMatrix(float angle = 0, float x = 0, float y = 0) {
    rotA = cosf(angle); rotB = sinf(angle); offX = x; offY = y;
    identity = (angle == 0.0f && x == 0.0f && y == 0.0f);
    rotAF  = (int32_t)lrintf(rotA * 65536.0f);
    rotBF  = (int32_t)lrintf(rotB * 65536.0f);
    rotCXF = (int32_t)lrintf((offX - rotA * offX + rotB * offY) * 65536.0f) + 32768;
    rotCYF = (int32_t)lrintf((offY - rotA * offY - rotB * offX) * 65536.0f) + 32768;
  }
  void drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (identity) {
      if ((uint16_t)x >= (uint16_t)_width || (uint16_t)y >= (uint16_t)_height) return;
      switch (rotation) {
        case 1: { int16_t t = x; x = WIDTH - 1 - y; y = t; } break;
        case 2: x = WIDTH - 1 - x; y = HEIGHT - 1 - y; break;
        case 3: { int16_t t = x; x = y; y = HEIGHT - 1 - t; } break;
      }
      buffer[(int32_t)y * WIDTH + x] = (uint8_t)color;
      return;
    }
    if ((uint16_t)(x + 8192) > 16383 || (uint16_t)(y + 8192) > 16383) return;
    GFXcanvas8::drawPixel((int16_t)((rotAF * x - rotBF * y + rotCXF) >> 16),
                          (int16_t)((rotAF * y + rotBF * x + rotCYF) >> 16), color);
  }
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
  void fastDrawPixel(int16_t x, int16_t y, uint16_t color) { GFXcanvas8::drawPixel(x, y, color); }
  void putNib(int16_t x, int16_t y, uint8_t c) {
    if ((uint16_t)x >= (uint16_t)WIDTH || (uint16_t)y >= (uint16_t)HEIGHT) return;
    int32_t i = (int32_t)y * WIDTH + x;
    uint8_t *pp = buffer + (i >> 1);
    if (i & 1) *pp = (*pp & 0xF0) | (c & 0x0F);
    else       *pp = (*pp & 0x0F) | ((c & 0x0F) << 4);
  }
  void useBuffer(uint8_t *b) { buffer = b; }
};

// ---- iteration counts (PRLE_QUICK = sanitizer build: same coverage, fewer iters)
#ifdef PRLE_QUICK
enum { CODEC_ITERS = 4000, TRUNC_ITERS = 300, GARBAGE_ITERS = 5000, FRAMES4 = 500, FRAMES8 = 200 };
#else
enum { CODEC_ITERS = 120000, TRUNC_ITERS = 3000, GARBAGE_ITERS = 50000, FRAMES4 = 10000, FRAMES8 = 3000 };
#endif

static int gChecks = 0;                // individual assertions that passed
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); \
  printf(__VA_ARGS__); printf("\n"); exit(1); } gChecks++; } while (0)

// ---- deterministic RNG (xorshift64, fixed seed) -----------------------------
static uint64_t gRng = 0x243F6A8885A308D3ull;
static inline uint32_t rnd() {
  gRng ^= gRng << 13; gRng ^= gRng >> 7; gRng ^= gRng << 17;
  return (uint32_t)(gRng >> 32);
}
static inline int rndi(int lo, int hi) { return lo + (int)(rnd() % (uint32_t)(hi - lo + 1)); }

// =============================================================================
//  Section 1 — codec
// =============================================================================
enum { MAXW = 640, MAXS = PRLE_STRIDE(MAXW) };

static void genLine(uint8_t *px, int w) {
  switch (rnd() & 3) {
    case 0: { uint8_t c = (uint8_t)rndi(0, 14); memset(px, c, w); break; }       // solid
    case 1: {                                                                    // spans
      int i = 0;
      while (i < w) {
        uint8_t c = (uint8_t)rndi(0, 14);
        int len = rndi(1, 96); if (i + len > w) len = w - i;
        memset(px + i, c, len); i += len;
      }
      break;
    }
    case 2: for (int i = 0; i < w; i++) px[i] = (uint8_t)rndi(0, 14); break;     // noise
    default: {                                                                   // spans+noise
      int i = 0;
      while (i < w) {
        uint8_t c = (uint8_t)rndi(0, 14);
        int len = rndi(1, 64); if (i + len > w) len = w - i;
        memset(px + i, c, len); i += len;
      }
      for (int t = 0, n = rndi(0, w / 4 + 1); t < n; t++) px[rndi(0, w - 1)] = (uint8_t)rndi(0, 14);
      break;
    }
  }
}
static void pack4(const uint8_t *px, int w, uint8_t *flat) {
  memset(flat, 0, (size_t)PRLE_STRIDE(w));               // pad nibble = 0, like the decoder
  for (int i = 0; i < w; i++) flat[i >> 1] |= (uint8_t)((i & 1) ? (px[i] & 0xF) : (px[i] << 4));
}
static int runsFromPx(const uint8_t *px, int w, uint16_t *runs) {
  int n = 0;
  for (int i = 0; i < w; i++)
    if (i == 0 || px[i] != px[i - 1]) runs[n++] = (uint16_t)((i << 4) | px[i]);
  return n;
}

static void testCodec() {
  static uint8_t px[MAXW], flat[MAXS], enc[MAXS], enc2[MAXS], dec[MAXS], out8[MAXW];
  static uint32_t out32[MAXS];
  static uint16_t runs[MAXW];
  uint8_t  lut[16];   for (int i = 0; i < 16; i++)  lut[i] = (uint8_t)rnd();
  uint32_t clut[256]; for (int i = 0; i < 256; i++) clut[i] = rnd();

  for (int it = 0; it < CODEC_ITERS; it++) {
    int w = (it < MAXW) ? it + 1 : rndi(1, MAXW);        // sweep EVERY width (incl. odd), then random
    genLine(px, w);
    pack4(px, w, flat);
    int stride = PRLE_STRIDE(w);

    size_t eb = prle_encode_flat(flat, w, enc);
    CHECK(eb <= (size_t)stride, "size bound: w=%d eb=%zu > %d", w, eb, stride);

    memset(dec, 0xAA, sizeof dec);
    CHECK(prle_decode_flat(enc, eb, w, dec), "decode_flat rejected valid stream w=%d", w);
    CHECK(memcmp(dec, flat, (size_t)stride) == 0, "roundtrip mismatch w=%d it=%d", w, it);

    memset(out8, 0x55, sizeof out8);
    CHECK(prle_decode_lut8(enc, eb, w, out8, lut), "decode_lut8 rejected valid stream w=%d", w);
    for (int i = 0; i < w; i++)
      CHECK(out8[i] == lut[px[i]], "lut8 mismatch w=%d i=%d", w, i);

    memset(out32, 0x33, sizeof out32);
    CHECK(prle_decode_lut32(enc, eb, w, out32, clut), "decode_lut32 rejected valid stream w=%d", w);
    for (int j = 0; j < stride; j++)                     // reference: comboLut[flat byte]
      CHECK(out32[j] == clut[flat[j]], "lut32 mismatch w=%d byte=%d", w, j);

    // run-list encoder must produce the byte-identical stream (same MIN_RUN rule)
    int nRuns = runsFromPx(px, w, runs);
    size_t eb2 = prle_encode_runs(runs, nRuns, w, enc2);
    CHECK(eb2 == eb && memcmp(enc, enc2, eb) == 0,
          "encode_runs != encode_flat w=%d (eb=%zu eb2=%zu)", w, eb, eb2);
  }
  printf("  codec roundtrip: %d iters (flat+runs+lut8+lut32, widths 1..%d incl odd) OK\n",
         CODEC_ITERS, MAXW);
}

static void testMalformed() {
  uint8_t d8[MAXW]; uint8_t df[MAXS]; uint32_t d32[MAXS];
  uint8_t  lut[16] = {0};
  uint32_t clut[256] = {0};
  // hand-crafted rejects (each hits all three decoders)
  struct { const uint8_t *b; size_t nb; int w; const char *why; } bad[4];
  static const uint8_t b_escF[] = {0xFF, 0x00, 0x10};    // escape then c==0xF (reserved)
  static const uint8_t b_n0[]   = {0xF2, 0x00, 0x00};    // run with N == 0
  static const uint8_t b_over[] = {0xF2, 0x00, 0xA0};    // run N=10 into w=5 (overrun)
  static const uint8_t b_tresc[] = {0x1F};               // escape at the last nibble (truncated)
  bad[0] = {b_escF, sizeof b_escF, 8, "escape+0xF"};
  bad[1] = {b_n0,   sizeof b_n0,   8, "N==0"};
  bad[2] = {b_over, sizeof b_over, 5, "overrun"};
  bad[3] = {b_tresc, sizeof b_tresc, 8, "truncated escape"};
  for (auto &t : bad) {
    CHECK(!prle_decode_flat (t.b, t.nb, t.w, df),        "decode_flat accepted %s", t.why);
    CHECK(!prle_decode_lut8 (t.b, t.nb, t.w, d8, lut),   "decode_lut8 accepted %s", t.why);
    CHECK(!prle_decode_lut32(t.b, t.nb, t.w, d32, clut), "decode_lut32 accepted %s", t.why);
  }
  // empty stream with pixels expected
  CHECK(!prle_decode_flat(b_n0, 0, 4, df), "decode_flat accepted empty stream");

  // truncation fuzz: any byte shortening of a valid stream must be rejected
  // (bytes = ceil(nibbles/2), so dropping a byte always loses a meaningful nibble)
  static uint8_t px[MAXW], flat[MAXS], enc[MAXS];
  for (int it = 0; it < TRUNC_ITERS; it++) {
    int w = rndi(1, MAXW);
    genLine(px, w); pack4(px, w, flat);
    size_t eb = prle_encode_flat(flat, w, enc);
    size_t cut = 1 + (rnd() % eb);
    CHECK(!prle_decode_flat (enc, eb - cut, w, df),        "truncation accepted (flat)");
    CHECK(!prle_decode_lut8 (enc, eb - cut, w, d8, lut),   "truncation accepted (lut8)");
    CHECK(!prle_decode_lut32(enc, eb - cut, w, d32, clut), "truncation accepted (lut32)");
  }
  // garbage fuzz: random bytes must never crash / write OOB (asan build proves it)
  uint8_t g[64];
  int accepted = 0;
  for (int it = 0; it < GARBAGE_ITERS; it++) {
    size_t nb = (size_t)rndi(0, 64);
    for (size_t i = 0; i < nb; i++) g[i] = (uint8_t)rnd();
    int w = rndi(1, MAXW);
    accepted += prle_decode_flat(g, nb, w, df);
    (void)prle_decode_lut8 (g, nb, w, d8, lut);
    (void)prle_decode_lut32(g, nb, w, d32, clut);
  }
  printf("  malformed: 4 crafted + %d truncations rejected; %d garbage decodes safe (%d parsed)\n",
         TRUNC_ITERS, GARBAGE_ITERS, accepted);
}

// =============================================================================
//  Section 2 — canvas equivalence (REAL MyCanvas8 vs NanoCanvas, identical ops)
// =============================================================================
struct Op {                              // parameters drawn ONCE, applied to both canvases
  int kind;
  int16_t x, y, w, h;
  uint16_t col;
  float ang, cx, cy;
  std::vector<int16_t> pts;              // pixel storm / rotated-batch coordinates
};
// Shared blit source + packed test bitmap for op kinds 10/11 (deterministic content:
// some rows stay in run form, some are scattered-flat, so blits read both forms).
static const int BLIT_W = 37, BLIT_H = 21;   // odd width: stresses the pad nibble
static MyCanvas8 *blitSrc() {
  static MyCanvas8 *s = nullptr;
  if (!s) {
    s = new MyCanvas8((uint16_t)BLIT_W, (uint16_t)BLIT_H, true);
    s->packed4 = true; s->dualMode = true;
    s->fillScreen(2);
    for (int y = 0; y < BLIT_H; y += 3) s->drawFastHLine(1, y, BLIT_W - 4, (uint16_t)(y % 15));
    s->fillRect(5, 4, 12, 9, 6);
    for (int t = 0; t < 60; t++) s->writePixel((int16_t)((t * 7) % BLIT_W),
                                               (int16_t)((t * 5) % BLIT_H), (uint16_t)(t % 15));
  }
  return s;
}
static const int TB_W = 21, TB_H = 9;         // odd width: stride 11 with a pad nibble
static const uint8_t *testBmp() {
  static uint8_t b[((TB_W + 1) / 2) * TB_H];
  static bool init = false;
  if (!init) {
    init = true;
    for (int y = 0; y < TB_H; y++)
      for (int x = 0; x < TB_W; x += 2) {
        uint8_t hi = (uint8_t)((x * 7 + y * 13) % 15);
        uint8_t lo = (uint8_t)(((x + 1) * 7 + y * 13) % 15);
        b[y * ((TB_W + 1) / 2) + x / 2] = (uint8_t)((hi << 4) | (x + 1 < TB_W ? lo : 0));
      }
  }
  return b;
}

static Op makeOp(int W, int H, int maxKind = 9) {
  Op o{};
  o.kind = rndi(0, maxKind);
  if (o.kind == 10) {                    // blitRect from the shared source canvas
    o.pts.push_back((int16_t)rndi(-6, BLIT_W + 4));   // sx
    o.pts.push_back((int16_t)rndi(-6, BLIT_H + 4));   // sy
    o.w = (int16_t)rndi(-4, BLIT_W + 8);
    o.h = (int16_t)rndi(-4, BLIT_H + 8);
    o.x = (int16_t)rndi(-10, W + 8);                  // dx
    o.y = (int16_t)rndi(-10, H + 8);                  // dy
    o.cx = (float)rndi(-1, 14);                       // transparent index (-1 = opaque)
    return o;
  }
  if (o.kind == 11) {                    // drawIndexedBitmap (packed 2 px/byte source)
    o.x = (int16_t)rndi(-8, W + 6);
    o.y = (int16_t)rndi(-8, H + 6);
    o.cx = (float)rndi(-1, 14);
    return o;
  }
  if (o.kind == 12) {                    // vScroll (native row records)
    o.y = (int16_t)rndi(-4, H + 4);
    o.h = (int16_t)rndi(-4, H + 8);
    o.x = (int16_t)rndi(-12, 12);                     // dy
    o.col = (uint16_t)rndi(0, 14);
    return o;
  }
  if (o.kind == 9) {                     // classic-font text (blitter-vs-stock oracle)
    o.x = (int16_t)rndi(-12, W + 6);     // includes edge-clipped glyph starts
    o.y = (int16_t)rndi(-12, H + 6);
    o.w = (int16_t)rndi(1, 2);           // text size (textScale = 1 in the tests)
    o.col = (uint16_t)rndi(0, 14);
    int n = rndi(1, 6);
    for (int t = 0; t < n; t++) o.pts.push_back((int16_t)rndi(32, 255));
    return o;
  }
  o.x = (int16_t)rndi(-40, W + 40);
  o.y = (int16_t)rndi(-40, H + 40);
  o.w = (int16_t)rndi(-5, 200);
  o.h = (int16_t)rndi(-5, 200);
  o.col = (uint16_t)rndi(0, 14);
  if (o.kind == 6) {                     // text-like pixel storm around a point
    int cx = rndi(0, W - 1), cy = rndi(0, H - 1);
    for (int t = 0; t < 80; t++) {
      o.pts.push_back((int16_t)(cx + rndi(-14, 14)));
      o.pts.push_back((int16_t)(cy + rndi(-14, 14)));
    }
  } else if (o.kind == 7) {              // rotation-matrix batch (compass ticks)
    o.ang = (float)rndi(0, 359) * 3.14159265f / 180.0f;
    o.cx = (float)rndi(0, W - 1);
    o.cy = (float)rndi(0, H - 1);
    for (int t = 0; t < 12; t++) {
      o.pts.push_back((int16_t)rndi(-20, W + 20));
      o.pts.push_back((int16_t)rndi(-20, H + 20));
    }
  }
  return o;
}
template <class C> static void applyOp(C &c, const Op &o) {
  switch (o.kind) {
    case 0: c.drawFastHLine(o.x, o.y, o.w, o.col); break;
    case 1: c.drawFastVLine(o.x, o.y, o.h, o.col); break;
    case 2: c.fillRect(o.x, o.y, o.w, o.h, o.col); break;   // base GFX -> drawFastVLine
    case 3: c.drawPixel(o.x, o.y, o.col); break;
    case 4: c.writePixel(o.x, o.y, o.col); break;
    case 5: c.fastDrawPixel(o.x, o.y, o.col); c.putNib((int16_t)(o.x + 1), o.y, (uint8_t)o.col); break;
    case 6: for (size_t i = 0; i + 1 < o.pts.size(); i += 2) c.writePixel(o.pts[i], o.pts[i + 1], o.col); break;
    case 7:                                                 // through the rotation matrix
      c.setRotationMatrix(o.ang, o.cx, o.cy);
      for (size_t i = 0; i + 1 < o.pts.size(); i += 2) c.drawPixel(o.pts[i], o.pts[i + 1], o.col);
      c.drawFastHLine(o.x, o.y, o.w, o.col);
      c.drawFastVLine(o.x, o.y, o.h, o.col);
      c.setRotationMatrix();                                // back to identity
      break;
    case 8: c.drawLine(o.x, o.y, (int16_t)(o.x + o.w), (int16_t)(o.y + o.h), o.col); break;   // base GFX -> writePixel
    case 9:                                                 // classic-font text via print()
      c.setFont();
      c.setTextSize((uint8_t)o.w);
      c.setTextColor(o.col);                                // transparent bg (fg == bg)
      c.setTextWrap(false);                                 // same placement on both paths
      c.setCursor(o.x, o.y);
      for (size_t i = 0; i < o.pts.size(); i++) c.write((uint8_t)o.pts[i]);
      break;
  }
}
// Kinds 10-12 exist only on PackCanvas (blit / indexed bitmap / vScroll) — the Ref8
// delegate oracle predates them, so they get a non-template dispatcher used by the
// packed4 pair test only.
static void applyOpNew(MyCanvas8 &c, const Op &o) {
  switch (o.kind) {
    case 10: c.blitRect(*blitSrc(), o.pts[0], o.pts[1], o.w, o.h, o.x, o.y, (int16_t)o.cx); break;
    case 11: c.drawIndexedBitmap(o.x, o.y, testBmp(), TB_W, TB_H, (int16_t)o.cx); break;
    case 12: c.vScroll(o.y, o.h, o.x, (uint8_t)o.col); break;
    default: applyOp(c, o); break;
  }
}

struct Pair4 {                            // one packed4 real/nano canvas pair
  int W, H, stride;
  RealCanvas8 *R; MyCanvas8 *N;
  uint8_t *rb, *nb;
  Pair4(int w, int h) : W(w), H(h), stride(PRLE_STRIDE(w)) {
    rb = new uint8_t[(size_t)stride * h];
    nb = new uint8_t[(size_t)stride * h];
    memset(rb, 0, (size_t)stride * h);
    memset(nb, 0, (size_t)stride * h);
    R = new RealCanvas8((uint16_t)w, (uint16_t)h, false); R->packed4 = true; R->useBuffer(rb);
    // R stays FLAT (dualMode off = the original packed4 paths) and renders text via
    // the STOCK Adafruit chain (fastText off): it is the byte-level oracle the
    // dual-mode instance N — including its dual-parity text blitter — must match.
    R->fastText = false;
    R->fastLine = false;                  // stock Bresenham chain = the drawLine oracle
    N = new MyCanvas8  ((uint16_t)w, (uint16_t)h, false); N->packed4 = true; N->useBuffer(nb);
    N->dualMode = true;
  }
};

static void testCanvasPacked4() {
  // even widths only: the real canvas indexes nibbles GLOBALLY (i = y*W+x), which
  // equals NanoCanvas's per-line-slot layout iff W is even (all real panels are).
  Pair4 *pairs[3] = { new Pair4(480, 640), new Pair4(100, 80), new Pair4(16, 12) };
  static uint8_t comp[PRLE_STRIDE(480) * 640];
  static uint16_t lineLen[640];
  static uint8_t decLine[PRLE_STRIDE(480)];
  long runsLines = 0, totLines = 0;

  for (int f = 0; f < FRAMES4; f++) {
    Pair4 &p = *pairs[rnd() % 3];
    if (rnd() % 8) {                     // most frames start from a fresh fill
      uint16_t c = (uint16_t)rndi(0, 14);
      p.R->fillScreen(c); p.N->fillScreen(c);
    }
    int nOps = rndi(0, 40);
    for (int i = 0; i < nOps; i++) {
      if (rnd() % 12 == 0) {             // flatten + raw poke (attitude-sampler contract)
        int y0 = rndi(0, p.H - 1), y1 = rndi(y0 + 1, p.H);
        p.N->flatten(y0, y1);
        p.R->flatten(y0, y1);            // the real canvas is dual-mode too: same contract
        for (int t = 0; t < 16; t++) {
          int yy = rndi(y0, y1 - 1), bb = rndi(0, p.stride - 1);
          uint8_t v = (uint8_t)((rndi(0, 14) << 4) | rndi(0, 14));   // palette nibbles only
          p.rb[(size_t)yy * p.stride + bb] = v;
          p.nb[(size_t)yy * p.stride + bb] = v;
        }
        continue;
      }
      Op o = makeOp(p.W, p.H, 12);       // incl. blit / indexed bitmap / vScroll
      applyOpNew(*p.R, o);
      applyOpNew(*p.N, o);
    }
    // getPixel oracle: FLAT read (R) vs run-walk read (N), incl. out-of-bounds
    for (int t = 0; t < 32; t++) {
      int16_t gx = (int16_t)rndi(-3, p.W + 2), gy = (int16_t)rndi(-3, p.H + 2);
      CHECK(p.R->getPixel(gx, gy) == p.N->getPixel(gx, gy),
            "getPixel mismatch f=%d at (%d,%d)", f, gx, gy);
    }
    // stats + encode BEFORE flatten (so RUNS lines exercise prle_encode_runs)
    for (int y = 0; y < p.H; y++) { runsLines += p.N->lineIsRuns(y); totLines++; }
    int y0 = 0, y1 = p.H;
    if (rnd() % 4 == 0) { y0 = rndi(0, p.H - 1); y1 = rndi(y0 + 1, p.H); }
    p.N->encodeFrame(comp, lineLen, (size_t)p.stride, y0, y1);
    p.R->getBuffer();                     // flatten the (dual-mode) reference: the raw
                                          // byte compares below need plain packed nibbles
    for (int y = y0; y < y1; y++) {
      CHECK(lineLen[y - y0] <= p.stride, "encodeFrame bound f=%d y=%d len=%d", f, y, lineLen[y - y0]);
      CHECK(prle_decode_flat(comp + (size_t)(y - y0) * p.stride, lineLen[y - y0], p.W, decLine),
            "encodeFrame stream rejected f=%d y=%d", f, y);
      CHECK(memcmp(decLine, p.rb + (size_t)y * p.stride, (size_t)p.stride) == 0,
            "encode->decode != real canvas f=%d y=%d (W=%d)", f, y, p.W);
    }
    // flatten via getBuffer() -> byte-identical to the real flat packed4 canvas
    uint8_t *nbuf = p.N->getBuffer();
    CHECK(nbuf == p.nb, "getBuffer returned wrong pointer");
    CHECK(memcmp(p.rb, p.nb, (size_t)p.stride * p.H) == 0,
          "flattened canvas != real f=%d (W=%d H=%d)", f, p.W, p.H);
  }
  printf("  canvas equivalence (packed4): %d frames on 480x640/100x80/16x12 OK "
         "(%.1f%% lines RUNS at finalize)\n", FRAMES4, 100.0 * runsLines / totLines);
}

static void testCanvas8bit() {           // packed4 == false must delegate identically
  const int W = 480, H = 640;
  static uint8_t rb[(size_t)W * H], nb[(size_t)W * H];
  memset(rb, 0, sizeof rb); memset(nb, 0, sizeof nb);
  Ref8      R(W, H, false); R.useBuffer(rb);             // the historical 8-bit branch
  MyCanvas8 N(W, H, false); N.useBuffer(nb);             // packed4 defaults to false
  for (int f = 0; f < FRAMES8; f++) {
    uint8_t rot = (uint8_t)(f & 3);                      // BOARD_A runs rot 2 (PFD) / 1 (ND)
    R.setRotation(rot); N.setRotation(rot);
    if (rnd() % 8) { uint16_t c = (uint16_t)rndi(0, 14); R.fillScreen(c); N.fillScreen(c); }
    int nOps = rndi(0, 40);
    for (int i = 0; i < nOps; i++) {
      Op o = makeOp(W, H);
      applyOp(R, o);
      applyOp(N, o);
    }
    CHECK(N.getBuffer() == nb, "8-bit getBuffer pointer");
    if (memcmp(rb, nb, sizeof rb) != 0) {
      for (size_t i = 0; i < sizeof rb; i++)
        if (rb[i] != nb[i]) {
          printf("DIFF f=%d rot=%d at byte %zu (x=%zu y=%zu): ref=%d pack=%d\n",
                 f, rot, i, i % W, i / W, rb[i], nb[i]);
          break;
        }
      CHECK(false, "8-bit delegate mismatch f=%d rot=%d", f, rot);
    }
  }
  printf("  canvas equivalence (packed4=false delegate vs the historical 8-bit branch,\n"
         "    rotations 0-3): %d frames on 480x640 OK\n", FRAMES8);
}

static void testCanvasMechanics() {      // direct spec-conformance checks (§3)
  const int W = 480, H = 32, S = PRLE_STRIDE(480);
  static uint8_t nb[S * H];
  MyCanvas8 N(W, H, false); N.packed4 = true; N.dualMode = true; N.useBuffer(nb);
  N.fillScreen(3);
  for (int y = 0; y < H; y++)
    CHECK(N.lineIsRuns(y) && N.lineRuns(y) == 1, "fillScreen -> 1 run per line (y=%d)", y);
  // adjacent same-color splices must merge, not grow the list
  N.drawFastHLine(10, 0, 20, 5);
  N.drawFastHLine(30, 0, 20, 5);
  CHECK(N.lineRuns(0) == 3, "merge splice: expected 3 runs, got %d", N.lineRuns(0));
  // alternate colors until the line explodes to FLAT at RUN_CAP
  for (int x = 0; x < 200; x += 2) N.drawPixel((int16_t)x, 1, 7);
  CHECK(!N.lineIsRuns(1), "RUN_CAP explode: line should be FLAT");
  CHECK(N.lineIsRuns(2), "explode must not leak to other lines");
  // bufBytes parity with the real canvas
  CHECK(MyCanvas8::bufBytes(480, 640, true)  == RealCanvas8::bufBytes(480, 640, true) &&
        MyCanvas8::bufBytes(480, 640, false) == RealCanvas8::bufBytes(480, 640, false),
        "bufBytes mismatch");
  // vScroll must MOVE line records: a run-form row stays run-form after scrolling
  N.fillScreen(1);
  N.drawFastHLine(0, 5, W, 9);
  N.vScroll(0, H, 3, 0);                       // down 3: row 5 content lands on row 8
  CHECK(N.lineIsRuns(8), "vScroll: run-form row must stay run-form");
  CHECK(N.getPixel(4, 8) == 9, "vScroll: content must move (got %d)", N.getPixel(4, 8));
  CHECK(N.getPixel(4, 0) == 0 && N.lineIsRuns(0), "vScroll: vacated row = fill run");
  // 8-bit blit + getPixel sanity vs a hand loop
  {
    MyCanvas8 A(24, 10), B(24, 10);
    for (int y = 0; y < 10; y++) for (int x = 0; x < 24; x++)
      A.drawPixel((int16_t)x, (int16_t)y, (uint16_t)((x + y) % 15));
    B.fillScreen(0);
    B.blitRect(A, 2, 1, 20, 8, 1, 1, /*transparent*/ 3);
    for (int y = 0; y < 8; y++) for (int x = 0; x < 20; x++) {
      uint8_t sc = A.getPixel((int16_t)(2 + x), (int16_t)(1 + y));
      uint8_t expect = (sc == 3) ? 0 : sc;
      CHECK(B.getPixel((int16_t)(1 + x), (int16_t)(1 + y)) == expect,
            "8-bit blit mismatch at (%d,%d)", x, y);
    }
  }
  // Hashed PackFlush must push the SAME row sets as the memcmp mode
  {
    const int FH = 40, FW = 64;
    const size_t SL = PRLE_STRIDE(FW) + (PRLE_STRIDE(FW) & 1);
    MyCanvas8 c(FW, FH, true); c.packed4 = true; c.dualMode = true;
    static uint8_t comp[FH * 34]; static uint16_t lens[FH]; static uint32_t hash[FH];
    static uint8_t glass[FH * 34]; static uint16_t gl1[FH];
    static uint32_t gh[FH]; static uint16_t gl2[FH];
    PackFlush fA; fA.begin(glass, gl1, FH, SL);
    PackFlush fB; fB.beginHashed(gh, gl2, FH);
    for (int f = 0; f < 60; f++) {
      c.fillScreen((uint16_t)rndi(0, 14));
      int n = rndi(0, 10);
      for (int i = 0; i < n; i++) applyOp(c, makeOp(FW, FH));
      c.encodeFrame(comp, lens, SL, 0, FH, hash);
      std::vector<int> ra, rb;
      fA.flush(comp, lens, 2, [&](int a, int b) { ra.push_back(a); ra.push_back(b); });
      fB.flushHashed(lens, hash, 2, [&](int a, int b) { rb.push_back(a); rb.push_back(b); });
      CHECK(ra == rb, "hashed flush bands != memcmp flush bands (frame %d)", f);
    }
  }
  // prle_decode_p3 must match lut8-decode + manual RGB444 wire packing
  {
    uint32_t p3[256]; uint16_t pal444[16];
    for (int i = 0; i < 16; i++) pal444[i] = (uint16_t)((i * 273) & 0x0FFF);   // arbitrary 12-bit
    for (int b = 0; b < 256; b++) {
      uint16_t a4 = pal444[b >> 4], b4 = pal444[b & 15];
      p3[b] = (uint32_t)(a4 >> 4) | ((uint32_t)(((a4 & 0xF) << 4) | (b4 >> 8)) << 8) |
              ((uint32_t)(b4 & 0xFF) << 16);
    }
    uint8_t lutId[16]; for (int i = 0; i < 16; i++) lutId[i] = (uint8_t)i;
    for (int it = 0; it < 400; it++) {
      int w = rndi(1, 96);
      uint8_t idx[96], flat[48] = {0}, enc[64], px8[96], p3out[160];
      for (int i = 0; i < w; i++) {
        idx[i] = (uint8_t)rndi(0, 14);
        flat[i >> 1] |= (uint8_t)((i & 1) ? idx[i] : (idx[i] << 4));
      }
      size_t el = prle_encode_flat(flat, w, enc);
      CHECK(prle_decode_lut8(enc, el, w, px8, lutId), "p3 ref decode failed");
      CHECK(prle_decode_p3(enc, el, w, p3out, p3), "p3 decode rejected valid stream");
      int pairs = (w + 1) / 2;
      for (int p = 0; p < pairs; p++) {
        uint8_t a = px8[p * 2], b = (p * 2 + 1 < w) ? px8[p * 2 + 1] : 0;
        uint32_t want = p3[(a << 4) | b];
        uint32_t got = (uint32_t)p3out[p * 3] | ((uint32_t)p3out[p * 3 + 1] << 8) |
                       ((uint32_t)p3out[p * 3 + 2] << 16);
        CHECK(got == want, "p3 mismatch it=%d w=%d pair=%d", it, w, p);
      }
    }
  }
  // snapshot/restore roundtrip: restore must reproduce pixels AND line metadata
  {
    const int SW = 96, SH = 24;
    MyCanvas8 c(SW, SH, true); c.packed4 = true; c.dualMode = true;
    c.fillScreen(2);
    for (int i = 0; i < 8; i++) applyOp(c, makeOp(SW, SH));
    static uint8_t before[8192], snap[8192];
    memcpy(before, c.getBuffer(), MyCanvas8::bufBytes(SW, SH, true));   // flattened reference
    c.fillScreen(2);                                                    // rebuild the same state
    srand(1);
    // (re-draw different content, snapshot, trash, restore, compare)
    for (int i = 0; i < 8; i++) applyOp(c, makeOp(SW, SH));
    CHECK(c.snapshotBytes() <= sizeof snap, "snapshot size");
    c.snapshot(snap);
    uint8_t runsBefore = 0; for (int y = 0; y < SH; y++) runsBefore += c.lineIsRuns(y);
    static uint8_t after1[8192];
    memcpy(after1, c.getBuffer(), MyCanvas8::bufBytes(SW, SH, true));   // flatten #1 (mutates!)
    c.fillScreen(7);
    for (int i = 0; i < 6; i++) applyOp(c, makeOp(SW, SH));
    c.restore(snap);
    uint8_t runsAfter = 0; for (int y = 0; y < SH; y++) runsAfter += c.lineIsRuns(y);
    CHECK(runsBefore == runsAfter, "restore: run metadata lost (%d != %d)", runsBefore, runsAfter);
    CHECK(memcmp(c.getBuffer(), after1, MyCanvas8::bufBytes(SW, SH, true)) == 0,
          "restore: pixels differ");
    (void)before;
  }
  printf("  canvas mechanics: fillScreen=1run, splice merge, RUN_CAP explode, bufBytes,\n"
         "    vScroll record-move, 8-bit blit+getPixel, hashed-flush==memcmp, p3 decode,\n"
         "    snapshot/restore OK\n");
}

int main() {
  printf("PackRLE + NanoCanvas fuzz suite (seed fixed)%s\n",
#ifdef PRLE_QUICK
         " [QUICK/sanitizer]"
#else
         ""
#endif
  );
  testCodec();
  testMalformed();
  testCanvasMechanics();
  testCanvasPacked4();
  testCanvas8bit();
  printf("ALL PASS (%d checks)\n", gChecks);
  return 0;
}
