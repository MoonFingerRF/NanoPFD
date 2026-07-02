// ============================================================================
//  verify_bench.cpp — adversarial probe for gfxbench (NOT part of the bench).
//
//  Answers, empirically, whether the bench workload really exercises the hard
//  cases (SPEC §5): per-primitive call counts per region per frame, and — the
//  key one — whether the attitude sampler's raw getBuffer() poke ACTUALLY
//  writes pixels behind the canvas API's back in this host build (i.e. the
//  `#if (BOARD_C || BOARD_D) && !defined(SVG_RENDER)` gate is live and the
//  poke loop runs).
//
//  Method: ProbeCanvas subclasses the REAL MyCanvas8 (8-bit, packed4=false —
//  same as bench mode A) and forwards every top-level virtual primitive to an
//  internal MIRROR MyCanvas8 with identical rotation state. Everything the
//  drawers do through the canvas API lands in BOTH buffers identically; only
//  raw pokes through getBuffer() (non-virtual, returns the outer buffer) land
//  in the outer buffer alone. After a frame, bytes where outer != mirror are
//  exactly the raw-poked pixels that survived later overdraw — if the poke
//  gate were dead, the diff would be 0.
//
//  A depth guard keeps nested virtual calls (e.g. MyCanvas8::drawFastHLine's
//  !identity fallback looping this->drawPixel) from double-forwarding; a
//  double-forward would be value-idempotent anyway, this just keeps counts
//  honest (counts are TOP-LEVEL primitive calls).
//
//  Build (same recipe as bench mode A; run from the repo root):
//    g++ -std=c++17 -DARDUINO=10819 -O2 -I tools/svggen/shim \
//        -I tools/gfxbench/build/cfg -I . \
//        -I ~/Documents/Arduino/libraries/Adafruit_GFX_Library -I tools/gfxbench \
//        tools/gfxbench/verify_bench.cpp tools/gfxbench/build/gfx.o -o build/verify_bench
// ============================================================================
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>

#include <Adafruit_GFX.h>
#include "config.h"
#include "State.h"
#include "MyCanvas8.h"   // the REAL canvas (cfg copy) — this probe never uses nano_shadow

// ---- globals instrument_drawer.ino links against (copied from bench.cpp) ---
uint16_t color_index[NUM_COLORS] = {
  0x0000, 0x001F, 0xF800, 0x07E0, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF,
  0x055F, 0xD421, 0xAD55, 0x4208, 0xFD20, 0x000C, 0x2104
};
int imuSource() { return 1; }
int  fplanCount() { return 0; }
void fplanGet(int, float *, float *, char *) {}
volatile int     gMapRangeM      = 20000;
volatile uint8_t gMapLod         = 6;
volatile bool    gMapFieldActive = false;
volatile float   gMapFieldLat    = 0.0f;
volatile float   gMapFieldLon    = 0.0f;
volatile float   gBaroInHg       = 29.92f;
volatile float   gVsiFs   = VSI_FULL_SCALE, gGmeterFs = GMETER_FS;
volatile uint8_t gUnitAsi = UNIT_ASI_DEF, gUnitGs = UNIT_GS_DEF, gUnitAlt = UNIT_ALT_DEF;
volatile float   gV1 = V1_DEF, gVr = VR_DEF, gVStall = VSTALL_DEF, gVCaut = VCAUT_DEF, gVMax = VMAX_DEF;

#include "instrument_drawer.ino"
#undef p
#undef min
#undef max

// ============================================================================
//  ProbeCanvas — real MyCanvas8 + mirror + top-level primitive counters
// ============================================================================
class ProbeCanvas : public MyCanvas8 {
public:
  MyCanvas8 mirror;
  uint8_t *outerBuf, *mirBuf;
  int depth = 0;
  // top-level counts: identity vs rotation-matrix pixels, glyph writePixel,
  // H/V lines, fillScreen. NOTE where things land: size-2 classic-font text
  // renders via fillRect -> drawFastVLine (nVL), custom-font glyphs via
  // writePixel (nWPix); rotation-matrix content enters through whichever
  // primitive the drawer used (nRotOps counts ALL top-level ops issued while
  // the matrix is active); mapLine's per-pixel storm is direct drawPixel
  // (nPixId — the map projection is identity, mapLine rotates coordinates
  // itself before plotting).
  uint64_t nPixId = 0, nPixRot = 0, nWPix = 0, nHL = 0, nVL = 0, nFill = 0, nRotOps = 0;

  ProbeCanvas(uint16_t w, uint16_t h)
      : MyCanvas8(w, h, false), mirror(w, h, false) {
    size_t n = (size_t)w * h;                    // 8-bit, packed4 = false
    outerBuf = new uint8_t[n]; memset(outerBuf, 0, n); useBuffer(outerBuf);
    mirBuf   = new uint8_t[n]; memset(mirBuf,   0, n); mirror.useBuffer(mirBuf);
  }
  void resetCounts() { nPixId = nPixRot = nWPix = nHL = nVL = nFill = nRotOps = 0; }
  // the drawer calls setRotationMatrix()/setTextSize() on the OUTER object only
  // (non-virtual) — copy the transform state across before every forward.
  void sync() {
    mirror.rotA = rotA; mirror.rotB = rotB; mirror.offX = offX; mirror.offY = offY;
    mirror.identity = identity; mirror.packed4 = packed4;
  }
  void drawPixel(int16_t x, int16_t y, uint16_t c) override {
    depth++;
    if (depth == 1) { (identity ? nPixId : nPixRot)++; if (!identity) nRotOps++; sync(); mirror.drawPixel(x, y, c); }
    MyCanvas8::drawPixel(x, y, c);
    depth--;
  }
  void writePixel(int16_t x, int16_t y, uint16_t c) override {
    depth++;
    if (depth == 1) { nWPix++; if (!identity) nRotOps++; sync(); mirror.writePixel(x, y, c); }
    MyCanvas8::writePixel(x, y, c);
    depth--;
  }
  void drawFastHLine(int16_t x, int16_t y, int16_t w, uint16_t c) override {
    depth++;
    if (depth == 1) { nHL++; if (!identity) nRotOps++; sync(); mirror.drawFastHLine(x, y, w, c); }
    MyCanvas8::drawFastHLine(x, y, w, c);
    depth--;
  }
  void drawFastVLine(int16_t x, int16_t y, int16_t h, uint16_t c) override {
    depth++;
    if (depth == 1) { nVL++; if (!identity) nRotOps++; sync(); mirror.drawFastVLine(x, y, h, c); }
    MyCanvas8::drawFastVLine(x, y, h, c);
    depth--;
  }
  void fillScreen(uint16_t c) override {
    depth++;
    if (depth == 1) { nFill++; sync(); mirror.fillScreen(c); }
    MyCanvas8::fillScreen(c);
    depth--;
  }
  // diff outer vs mirror: count + bounding box of raw-poked survivors
  uint64_t diff(int &x0, int &y0, int &x1, int &y1) {
    uint64_t n = 0; x0 = WIDTH; y0 = HEIGHT; x1 = -1; y1 = -1;
    for (int y = 0; y < HEIGHT; y++)
      for (int x = 0; x < WIDTH; x++)
        if (outerBuf[(size_t)y * WIDTH + x] != mirBuf[(size_t)y * WIDTH + x]) {
          n++;
          if (x < x0) x0 = x; if (x > x1) x1 = x;
          if (y < y0) y0 = y; if (y > y1) y1 = y;
        }
    return n;
  }
};

// same frame state generator as bench.cpp (verbatim)
static void frameState(state *s, int f) {
  init_state(s);
  s->IMU = s->BPS = s->ASI = s->GPS = true;
  const float TAU = 6.2831853f;
  float roll  = (15.0f * (float)M_PI / 180.0f) * sinf(TAU * f / 48.0f);
  float pitch = ( 6.0f * (float)M_PI / 180.0f) * sinf(TAU * f / 70.0f);
  s->gx = sinf(roll) * cosf(pitch);
  s->gy = -cosf(roll) * cosf(pitch);
  s->gz = sinf(pitch);
  s->g  = 1.0f + 0.25f * sinf(TAU * f / 33.0f);
  s->max_g = 1.6f;
  s->ax = 0.8f * sinf(TAU * f / 27.0f);
  s->ay = -9.8f; s->az = 0.0f;
  int   tri = f % 120;
  float asi = (tri < 60) ? (60.0f + tri) : (120.0f - (tri - 60));
  s->air_speed      = asi;
  s->alt            = 500.0f + 6.0f * f;
  s->home_alt       = 480.0f;
  s->vertical_speed = 600.0f * sinf(TAU * f / 40.0f);
  s->gps_alt        = s->alt + 2.0f;
  s->heading      = (float)((2 * f) % 360);
  s->ground_track = (float)((2 * f + 16) % 360);
  s->ground_speed = 118.0f;
  s->lat = s->last_lat = MAP_DEFAULT_LAT;  s->lon = s->last_lon = MAP_DEFAULT_LON;
  s->home_lat = MAP_DEFAULT_LAT + 0.04f;   s->home_lon = MAP_DEFAULT_LON + 0.06f;
  s->has_pos = true; s->sats = 11;
  s->rid[0] = { s->last_lat + 0.026f, s->last_lon + 0.030f, 350 };
  s->n_rid = 1; s->n_rid_seen = 1;
}

static int failures = 0;
#define CHECK(cond, ...) do { \
  if (!(cond)) { failures++; printf("FAIL: " __VA_ARGS__); printf("\n"); } \
} while (0)

int main() {
  static ProbeCanvas pfd(RGB_WIDTH, PFD_REGION_H);
  static ProbeCanvas nd (RGB_WIDTH, ND_CANVAS_H);
  static GFXcanvas8 incmap = generate_inc_map(0.6 * PFD_REGION_H, lyt::txtScale(RGB_WIDTH));

  // attitude window geometry (drawHorizonDisplay): centre, poke column range
  // ±stdW2, poke row range ±(stdW1-1)
  const int midX = RGB_WIDTH / 2;
  const int midY = PFD_REGION_H / 2 - PFD_SHIFT;
  const int W1   = (int)(0.3 * PFD_REGION_H);    // 108
  const int W2   = (int)(0.25 * PFD_REGION_H);   //  90

  printf("probe: BOARD_C=%d BOARD_D=%d COMBINED=%d  PFD %dx%d  ND %dx%d  attitude ctr (%d,%d) x±%d y±%d\n\n",
         BOARD_C, BOARD_D, COMBINED_DISPLAY, RGB_WIDTH, PFD_REGION_H, RGB_WIDTH, ND_CANVAS_H,
         midX, midY, W2, W1 - 1);

  printf("| frame | asi | hdg | region | fillScr | HLine | VLine | pix(id) | pix(rot) | writePix(glyphs) | raw-poked px | poke bbox |\n");
  printf("|---|---|---|---|---|---|---|---|---|---|---|---|\n");

  state s;
  int frames[] = { 0, 4, 23, 45, 64, 90, 119, 179 };   // asi 60..120 both slopes, headings 0..358
  uint64_t pokeMin = ~0ull, ndPixIdSum = 0, ndPixRotSum = 0, ndWpixSum = 0;
  for (int fi = 0; fi < (int)(sizeof frames / sizeof *frames); fi++) {
    int f = frames[fi];
    frameState(&s, f);

    pfd.resetCounts();
    drawHorizonDisplay(&pfd, &incmap, &s, false);
    int x0, y0, x1, y1;
    uint64_t poked = pfd.diff(x0, y0, x1, y1);
    if (poked < pokeMin) pokeMin = poked;
    printf("| %d | %.0f | %.0f | PFD | %llu | %llu | %llu | %llu | %llu | %llu | %llu | x %d..%d y %d..%d |\n",
           f, (double)s.air_speed, (double)s.heading,
           (unsigned long long)pfd.nFill, (unsigned long long)pfd.nHL, (unsigned long long)pfd.nVL,
           (unsigned long long)pfd.nPixId, (unsigned long long)pfd.nPixRot, (unsigned long long)pfd.nWPix,
           (unsigned long long)poked, x0, x1, y0, y1);
    CHECK(pfd.nFill == 1, "PFD frame %d: fillScreen count %llu != 1", f, (unsigned long long)pfd.nFill);
    CHECK(pfd.nWPix + pfd.nVL > 1000, "PFD frame %d: glyph-pixel evidence (writePix %llu + VLine %llu) too low — text not exercised?", f, (unsigned long long)pfd.nWPix, (unsigned long long)pfd.nVL);
    CHECK(poked > 10000, "PFD frame %d: only %llu raw-poked pixels — attitude getBuffer poke dead?", f, (unsigned long long)poked);
    CHECK(x0 >= midX - W2 && x1 <= midX + W2 && y0 >= midY - W1 && y1 <= midY + W1,
          "PFD frame %d: poke bbox x %d..%d y %d..%d escapes the attitude window", f, x0, x1, y0, y1);

    nd.resetCounts();
    drawNavigationDisplay(&nd, &s);
    uint64_t ndPoked = nd.diff(x0, y0, x1, y1);
    ndPixIdSum += nd.nPixId; ndPixRotSum += nd.nPixRot; ndWpixSum += nd.nWPix;
    printf("| %d | %.0f | %.0f | ND  | %llu | %llu | %llu | %llu | %llu | %llu | %llu | rotOps %llu |\n",
           f, (double)s.air_speed, (double)s.heading,
           (unsigned long long)nd.nFill, (unsigned long long)nd.nHL, (unsigned long long)nd.nVL,
           (unsigned long long)nd.nPixId, (unsigned long long)nd.nPixRot, (unsigned long long)nd.nWPix,
           (unsigned long long)ndPoked, (unsigned long long)nd.nRotOps);
    CHECK(nd.nFill == 1, "ND frame %d: fillScreen count %llu != 1", f, (unsigned long long)nd.nFill);
    CHECK(ndPoked == 0, "ND frame %d: %llu bytes differ outer vs mirror — mirror methodology broken or unexpected raw poke", f, (unsigned long long)ndPoked);
    CHECK(nd.nRotOps > 100, "ND frame %d: only %llu top-level ops under an active rotation matrix — compass not exercised?", f, (unsigned long long)nd.nRotOps);
    CHECK(nd.nPixId > 1000, "ND frame %d: only %llu direct drawPixel calls — map pixel storm not exercised?", f, (unsigned long long)nd.nPixId);
  }
  printf("\nND totals over %d probed frames: pix(id)=%llu pix(rot)=%llu glyphPix=%llu\n",
         (int)(sizeof frames / sizeof *frames),
         (unsigned long long)ndPixIdSum, (unsigned long long)ndPixRotSum, (unsigned long long)ndWpixSum);
  printf("min raw-poked pixels in a PFD frame: %llu (attitude window area ~%d px)\n",
         (unsigned long long)pokeMin, 2 * W2 * 2 * (W1 - 1));

  // V-speed marker reachability under the bench sweep (asi 60..120, pxU px/kt):
  // a marker at speed v is inside the tape window iff |v - asi| * pxU <= stdW2.
  {
    float pxU = ((float)(W2 / 5)) / 5.0f;
    printf("\nV-speed visibility over asi 60..120 (window ±%.1f kt):\n", W2 / pxU);
    struct { const char *n; float v; } m[] = {
      { "Vstall dash top", (float)VSTALL_DEF }, { "V1 bug", (float)V1_DEF },
      { "Vr bug", (float)VR_DEF }, { "Vcaut line lo", (float)VCAUT_DEF },
      { "Vmax dash", (float)VMAX_DEF } };
    for (auto &q : m) {
      float lo = q.v - W2 / pxU, hi = q.v + W2 / pxU;   // asi range where visible
      bool vis = !(hi < 60.0f || lo > 120.0f);
      printf("  %-15s v=%.0f -> visible for asi in [%.1f, %.1f] => %s\n",
             q.n, q.v, lo, hi, vis ? "EXERCISED" : "NEVER VISIBLE in sweep");
    }
  }

  printf("\n%s (%d failed checks)\n", failures ? "PROBE: ISSUES" : "PROBE: all checks passed", failures);
  return failures ? 1 : 0;
}
