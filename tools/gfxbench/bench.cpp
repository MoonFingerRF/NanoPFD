// ============================================================================
//  bench.cpp — gfxbench: run the REAL PFD/ND renderers (instrument_drawer.ino)
//  on the host and time draw / encode / composite for three canvas+codec
//  configurations (SPEC.md §5). This is the same host-compile recipe as
//  tools/svggen (Arduino shim + Adafruit_GFX + '#include "instrument_drawer.ino"')
//  but WITHOUT -DSVG_RENDER: we want the real pixel paths, including the raw
//  packed4 attitude poke, not the SVG-recording hooks.
//
//  Modes (selected with -DBENCH_MODE=A|B|C, see build.sh):
//    A — today's BOARD_D model: 8-bit MyCanvas8 draw + RLE332.h
//        rle332_encode_indexed per line (identity LUT: the fused palette is a
//        pass-through so the encode cost is measured, not the palette).
//    B — 4-bit flat: the real MyCanvas8 with packed4=true + PackRLE.h
//        prle_encode_flat per line.
//    C — dual-mode: the SAME root PackCanvas with dualMode enabled (was the
//        selected purely by include path) + encodeFrame().
//
//  Workload: 180 frames sweeping heading 0→358° (the rotating map is the ND's
//  worst case) with pitch/roll wobble and moving tapes (airspeed 60↔120 kt
//  triangle + altitude sweep + VSI wobble), V-speed markers at their power-on
//  defaults. Each frame draws the PFD (showCompass=false, combined panel) and
//  the ND, then runs the mode's per-line encode.
//
//  Correctness: EVERY frame, each region's encoded stream is decoded back to
//  flat 4-bit and memcmp'd against the canvas (mode A packs its 8-bit buffer
//  to nibbles first). Any mismatch is a hard fail (exit 1). A per-run FNV-1a
//  hash of the flat 4-bit canvases is printed so the assembly step can verify
//  A, B and C rendered PIXEL-IDENTICAL frames across separate binaries.
//
//  Secondary (BOARD_C model): composite bench — the flat-4bit gComboLUT byte
//  loop vs prle_decode_lut32 straight from the encoded streams into a fake
//  RGB565 framebuffer. Host wall-time does NOT model PSRAM contention (the
//  real BOARD_C bottleneck), so the honest metric reported alongside is
//  canvas-bytes-READ per frame.
//
//  All output is a markdown table on stdout (RESULTS.md is assembled later).
// ============================================================================

// Standard headers FIRST: the Arduino shim (pulled in by Adafruit_GFX.h)
// defines min/max/abs as macros, which poison libstdc++ headers included after.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <chrono>

#include <Adafruit_GFX.h>

#include "config.h"      // BOARD_C copy from build/cfg (via -I; see build.sh)
#include "State.h"
#include "MyCanvas8.h"   // PackCanvas for every mode (C flips .dualMode),
                         // selected purely by -I order — never by an #ifdef.
#include "RLE332.h"      // mode A's per-line encoder (repo root, unmodified)

// ---- mode selection: -DBENCH_MODE=A|B|C (a bare token, not a string) ------
#ifndef BENCH_MODE
#define BENCH_MODE A
#endif
#define BM_A 1
#define BM_B 2
#define BM_C 3
#define BM_GLUE2(x) BM_##x
#define BM_GLUE(x)  BM_GLUE2(x)
#define MODE_ID     BM_GLUE(BENCH_MODE)   // A -> BM_A -> 1, etc.
#if MODE_ID != BM_A && MODE_ID != BM_B && MODE_ID != BM_C
#error "BENCH_MODE must be A, B or C"
#endif

#if MODE_ID != BM_A
#include "PackRLE.h"     // §2 codec (written alongside this bench)
#endif

#if !COMBINED_DISPLAY || !BOARD_C
#error "gfxbench expects the BOARD_C combined config (build.sh generates it)"
#endif

// ============================================================================
//  Globals + stubs instrument_drawer.ino links against (same set svggen
//  defines — on the device they live in InstrumentPanel.ino / map_zoom.cpp /
//  IMU.ino / FlightPlan.ino, none of which are compiled here).
// ============================================================================

// Palette — must match color_index[] in InstrumentPanel.ino (RGB565 per index).
uint16_t color_index[NUM_COLORS] = {
  0x0000,  // IBLACK
  0x001F,  // IBLUE
  0xF800,  // IRED
  0x07E0,  // IGREEN
  0x07FF,  // ICYAN
  0xF81F,  // IMAGENTA
  0xFFE0,  // IYELLOW
  0xFFFF,  // IWHITE
  0x055F,  // ISKY
  0xD421,  // IGND
  0xAD55,  // IGREY
  0x4208,  // IDGREY
  0xFD20,  // IORANGE
  0x000C,  // IDBLUE
  0x2104   // IMROAD
};

int imuSource() { return 1; }   // stub (IMU.ino owns the real one): 1 = BNO08x

// Flight-plan accessors live in FlightPlan.ino (not compiled here): no route,
// so drawFlightPlan early-returns — same as svggen's non-demo build.
int  fplanCount() { return 0; }
void fplanGet(int, float *, float *, char *) {}

// Runtime-zoom + altimeter + instrument-tunable globals (map_zoom.cpp /
// InstrumentPanel.ino own them on the device). Pinned to the BOOT defaults:
// zoom ladder index 7 = {20 km, LOD 6} (map_zoom.cpp LEVELS), power-on units
// and V-speed markers — so the workload is the out-of-box panel.
volatile int     gMapRangeM      = 20000;    // boot zoom (MAP_ZOOM_DEFAULT_IDX 7)
volatile uint8_t gMapLod         = 6;        // full-detail dataset at that range
volatile bool    gMapFieldActive = false;
volatile float   gMapFieldLat    = 0.0f;
volatile float   gMapFieldLon    = 0.0f;
volatile float   gBaroInHg       = 29.92f;
volatile float   gVsiFs   = VSI_FULL_SCALE, gGmeterFs = GMETER_FS;
volatile uint8_t gUnitAsi = UNIT_ASI_DEF, gUnitGs = UNIT_GS_DEF, gUnitAlt = UNIT_ALT_DEF;
volatile float   gV1 = V1_DEF, gVr = VR_DEF, gVStall = VSTALL_DEF, gVCaut = VCAUT_DEF, gVMax = VMAX_DEF;

// The REAL renderers. No SVG_RENDER -> the svg hooks inside are all #ifdef'd
// out and the raw-buffer attitude poke (packed4 nibble path included) is live.
#include "instrument_drawer.ino"
#undef p     // the drawer's '#define p 3.1415926' must not leak into our code below
#undef min   // Arduino shim's min()/max() macros would break the code below
#undef max

// ============================================================================
//  Helpers
// ============================================================================
static inline double now_us() {
  using namespace std::chrono;
  return duration<double, std::micro>(steady_clock::now().time_since_epoch()).count();
}

// FNV-1a 64 over a byte range (cross-binary pixel-exactness fingerprint).
static inline uint64_t fnv1a(const uint8_t *pB, size_t n, uint64_t h) {
  for (size_t i = 0; i < n; i++) { h ^= pB[i]; h *= 1099511628211ull; }
  return h;
}

// Pack an 8-bit index row to 4-bit nibbles (even x = HIGH nibble — the packed4
// convention). Used by mode A to compare/hash in the common flat-4bit space.
static inline void pack8to4(const uint8_t *src, int w, uint8_t *dst) {
  for (int x = 0; x + 1 < w; x += 2) dst[x >> 1] = (uint8_t)((src[x] << 4) | (src[x + 1] & 0x0F));
  if (w & 1) dst[w >> 1] = (uint8_t)(src[w - 1] << 4);
}

// 4-bit byte -> two RGB565 pixels in one uint32 (CombinedDisplay.ino's
// gComboLUT: HIGH nibble = even x = low 16 bits of the little-endian pair).
static uint32_t gComboLUT[256];
static void comboLutBuild() {
  for (int b = 0; b < 256; b++)
    gComboLUT[b] = (uint32_t)color_index[(b >> 4) & 0x0F] | ((uint32_t)color_index[b & 0x0F] << 16);
}

// The flat-4bit composite reference: one packed byte -> one 32-bit store
// (CombinedDisplay.ino compositeRegion4). Reads nbytes canvas bytes.
static inline void compositeFlat4(uint32_t *fb32, const uint8_t *packed, int nbytes) {
  for (int b = 0; b < nbytes; b++) fb32[b] = gComboLUT[packed[b]];
}

// ============================================================================
//  Workload — a representative in-flight sweep (SPEC §5): heading 0→358°
//  rotates the whole map (worst case), pitch/roll wobble exercises the
//  attitude sampler + pitch ladder, airspeed/altitude sweeps move the tapes
//  past the V-speed markers, VSI/g wobble animate the side bars.
// ============================================================================
static const int FRAMES = 180;

static void frameState(state *s, int f) {
  init_state(s);
  s->IMU = s->BPS = s->ASI = s->GPS = true;

  const float TAU = 6.2831853f;
  float roll  = (15.0f * (float)M_PI / 180.0f) * sinf(TAU * f / 48.0f);   // ±15° roll wobble
  float pitch = ( 6.0f * (float)M_PI / 180.0f) * sinf(TAU * f / 70.0f);   // ±6° pitch wobble
  s->gx = sinf(roll) * cosf(pitch);          // gravity ("down") in the display frame
  s->gy = -cosf(roll) * cosf(pitch);
  s->gz = sinf(pitch);
  s->g  = 1.0f + 0.25f * sinf(TAU * f / 33.0f);
  s->max_g = 1.6f;
  s->ax = 0.8f * sinf(TAU * f / 27.0f);      // slip ball swings
  s->ay = -9.8f; s->az = 0.0f;

  // Tapes: 60↔120 kt triangle (sweeps through Vstall/V1/Vr/Vcaut/Vmax bands),
  // climbing altitude, VSI wobble.
  int   tri = f % 120;                        // 0..119
  float asi = (tri < 60) ? (60.0f + tri) : (120.0f - (tri - 60));
  s->air_speed      = asi;
  s->alt            = 500.0f + 6.0f * f;      // 500 → 1574 ft (digits + tape roll)
  s->home_alt       = 480.0f;
  s->vertical_speed = 600.0f * sinf(TAU * f / 40.0f);   // ft/min
  s->gps_alt        = s->alt + 2.0f;

  // Heading sweep = full map rotation over the run (2°/frame).
  s->heading      = (float)((2 * f) % 360);
  s->ground_track = (float)((2 * f + 16) % 360);   // visible crab
  s->ground_speed = 118.0f;

  // Map centre + home + one Remote ID target (same spots svggen uses).
  s->lat = s->last_lat = MAP_DEFAULT_LAT;  s->lon = s->last_lon = MAP_DEFAULT_LON;
  s->home_lat = MAP_DEFAULT_LAT + 0.04f;   s->home_lon = MAP_DEFAULT_LON + 0.06f;
  s->has_pos = true; s->sats = 11;
  s->rid[0] = { s->last_lat + 0.026f, s->last_lon + 0.030f, 350 };
  s->n_rid = 1; s->n_rid_seen = 1;
}

// ============================================================================
//  Per-region accounting
// ============================================================================
struct Acc {
  const char *name;
  int w, h;
  double drawSum = 0, drawMin = 1e30, drawMax = 0;
  double encSum  = 0, encMin  = 1e30, encMax  = 0;
  uint64_t encBytes = 0;                 // encoded stream bytes, all frames
  uint16_t lineMax  = 0;                 // largest single encoded line seen
  uint64_t hash = 1469598103934665603ull; // FNV-1a over flat-4bit pixels, all frames
  // mode C line-mode stats
  uint64_t runsLines = 0, flatLines = 0, runsRunSum = 0;
  // composite bench (modes B/C)
  double cFlatSum = 0, cRleSum = 0;
  uint64_t cFlatBytes = 0, cRleBytes = 0;
  void draw(double us) { drawSum += us; if (us < drawMin) drawMin = us; if (us > drawMax) drawMax = us; }
  void enc (double us) { encSum  += us; if (us < encMin)  encMin  = us; if (us > encMax)  encMax  = us; }
};

static void fail(const char *region, int frame, int y, const char *what) {
  fprintf(stderr, "PIXEL MISMATCH: %s frame %d line %d (%s)\n", region, frame, y, what);
  exit(1);
}

// ============================================================================
//  main
// ============================================================================
int main() {
#if MODE_ID == BM_A
  const bool P4 = false;                       // today's BOARD_D model: 8-bit
  const char *modeName = "A — 8-bit draw + RLE332 rle332_encode_indexed (today's BOARD_D model)";
#elif MODE_ID == BM_B
  const bool P4 = true;                        // real packed4 + flat PackRLE
  const char *modeName = "B — 4-bit packed draw (real MyCanvas8) + prle_encode_flat";
#else
  const bool P4 = true;                        // dual-mode NanoCanvas
  const char *modeName = "C — dual-mode PackCanvas + encodeFrame";
#endif

  const int W = RGB_WIDTH;
  const int STRW = (W + 1) >> 1;               // flat packed4 bytes per line

  // ---- canvases, configured exactly like CombinedDisplay.ino does ---------
  // (buffers are external via useBuffer(); packed4 mirrors CANVAS_FORCE_4BIT=1
  // + ND_PACKED4=1 for modes B/C; textScale is set BY THE DRAWERS from the
  // canvas width — lyt::txtScale — so nothing to mirror here.)
  static MyCanvas8 pfd(RGB_WIDTH, PFD_REGION_H, false);
  static MyCanvas8 nd (RGB_WIDTH, ND_CANVAS_H,  false);
  pfd.packed4 = P4;
  nd.packed4  = P4;
#if MODE_ID == BM_C
  pfd.dualMode = true;                         // mode C = the library's dual-mode paths
  nd.dualMode  = true;
#endif
  size_t pfdSz = MyCanvas8::bufBytes(RGB_WIDTH, PFD_REGION_H, P4);
  size_t ndSz  = MyCanvas8::bufBytes(RGB_WIDTH, ND_CANVAS_H,  P4);
  uint8_t *pfdBuf = new uint8_t[pfdSz];        // new[] is >= 16-byte aligned on macOS;
  uint8_t *ndBuf  = new uint8_t[ndSz];         // the word-at-a-time encoders need 4.
  memset(pfdBuf, 0, pfdSz); memset(ndBuf, 0, ndSz);   // deterministic undrawn bytes
  pfd.useBuffer(pfdBuf);
  nd.useBuffer(ndBuf);

  // Pitch-ladder texture, once at startup — same call as the firmware.
  static GFXcanvas8 incmap = generate_inc_map(0.6 * PFD_REGION_H, lyt::txtScale(RGB_WIDTH));

  // ---- per-line compressed-stream slots (fixed stride, like the device) ---
#if MODE_ID == BM_A
  const size_t STRIDE = (size_t)RLE332_MAX_BYTES(RGB_WIDTH);
#else
  const size_t STRIDE = (size_t)PRLE_STRIDE(RGB_WIDTH);
#endif
  const int MAXH = (PFD_REGION_H > ND_CANVAS_H) ? PFD_REGION_H : ND_CANVAS_H;
  uint8_t  *comp    = new uint8_t[STRIDE * MAXH];
  uint16_t *lineLen = new uint16_t[MAXH];

  // scratch: one decoded line (8-bit for A, packed4 for B/C) + A's packed row
  uint8_t *decLine  = new uint8_t[W];
  uint8_t *packRow  = new uint8_t[STRW];

#if MODE_ID == BM_A
  static uint8_t identLUT[256];                // identity palette: measure the
  for (int i = 0; i < 256; i++) identLUT[i] = (uint8_t)i;   // encode, not the LUT
#else
  comboLutBuild();
  // fake RGB565 framebuffers for the composite bench (2 px per uint32 slot)
  uint32_t *fbRef = new uint32_t[(size_t)(W >> 1) * MAXH];
  uint32_t *fbRle = new uint32_t[(size_t)(W >> 1) * MAXH];
#endif

  Acc accP{"PFD", W, PFD_REGION_H};
  Acc accN{"ND",  W, ND_CANVAS_H};

  state s;

  for (int f = 0; f < FRAMES; f++) {
    frameState(&s, f);

    // ------------------------------ draw ---------------------------------
    double t0 = now_us();
    drawHorizonDisplay(&pfd, &incmap, &s, /*showCompass*/ false);
    double t1 = now_us();
    drawNavigationDisplay(&nd, &s);
    double t2 = now_us();
    accP.draw(t1 - t0);
    accN.draw(t2 - t1);

    // --------------------- encode + verify, per region -------------------
    struct { MyCanvas8 *cv; Acc *acc; } regions[2] = { { &pfd, &accP }, { &nd, &accN } };
    for (auto &R : regions) {
      MyCanvas8 *cv = R.cv; Acc *acc = R.acc; const int H = acc->h;
      uint64_t frameEnc = 0;

#if MODE_ID == BM_A
      uint8_t *buf = cv->getBuffer();
      double e0 = now_us();
      for (int y = 0; y < H; y++)
        lineLen[y] = (uint16_t)rle332_encode_indexed(buf + (size_t)y * W, W,
                                                     comp + (size_t)y * STRIDE, identLUT);
      double e1 = now_us();
      acc->enc(e1 - e0);
      // verify: decode -> 8-bit row == canvas row; hash the packed-4bit row
      // (indices are 0..14 so the pack is lossless -> comparable to B/C).
      for (int y = 0; y < H; y++) {
        frameEnc += lineLen[y];
        if (lineLen[y] > acc->lineMax) acc->lineMax = lineLen[y];
        rle332_decode(comp + (size_t)y * STRIDE, lineLen[y], decLine, W);
        if (memcmp(decLine, buf + (size_t)y * W, W) != 0) fail(acc->name, f, y, "rle332 roundtrip");
        pack8to4(buf + (size_t)y * W, W, packRow);
        acc->hash = fnv1a(packRow, STRW, acc->hash);
      }

#elif MODE_ID == BM_B
      uint8_t *buf = cv->getBuffer();
      double e0 = now_us();
      for (int y = 0; y < H; y++)
        lineLen[y] = (uint16_t)prle_encode_flat(buf + (size_t)y * STRW, W,
                                                comp + (size_t)y * STRIDE);
      double e1 = now_us();
      acc->enc(e1 - e0);
      for (int y = 0; y < H; y++) {
        frameEnc += lineLen[y];
        if (lineLen[y] > acc->lineMax) acc->lineMax = lineLen[y];
        if (lineLen[y] > STRIDE) fail(acc->name, f, y, "prle worst-case bound");
        if (!prle_decode_flat(comp + (size_t)y * STRIDE, lineLen[y], W, decLine))
          fail(acc->name, f, y, "prle_decode_flat rejected");
        if (memcmp(decLine, buf + (size_t)y * STRW, STRW) != 0) fail(acc->name, f, y, "prle roundtrip");
        acc->hash = fnv1a(buf + (size_t)y * STRW, STRW, acc->hash);
      }

#else  // BM_C
      // line-mode stats BEFORE encode/flatten disturb them. NOTE: the PFD's
      // attitude sampler pokes the raw buffer via getBuffer() mid-draw, which
      // (by contract) flattens ALL its lines — so expect PFD RUNS% ≈ 0 and the
      // dual-mode win to show on the ND. flatLines counts explodes + flattens.
      for (int y = 0; y < H; y++) {
        if (cv->lineIsRuns(y)) { acc->runsLines++; acc->runsRunSum += (uint64_t)cv->lineRuns(y); }
        else                     acc->flatLines++;
      }
      double e0 = now_us();
      cv->encodeFrame(comp, lineLen, STRIDE, 0, H);     // y1 exclusive
      double e1 = now_us();
      acc->enc(e1 - e0);
      uint8_t *flat = cv->getBuffer();                  // flattens -> flat packed4 truth
      for (int y = 0; y < H; y++) {
        frameEnc += lineLen[y];
        if (lineLen[y] > acc->lineMax) acc->lineMax = lineLen[y];
        if (lineLen[y] > STRIDE) fail(acc->name, f, y, "prle worst-case bound");
        if (!prle_decode_flat(comp + (size_t)y * STRIDE, lineLen[y], W, decLine))
          fail(acc->name, f, y, "prle_decode_flat rejected");
        if (memcmp(decLine, flat + (size_t)y * STRW, STRW) != 0) fail(acc->name, f, y, "encodeFrame roundtrip");
        acc->hash = fnv1a(flat + (size_t)y * STRW, STRW, acc->hash);
      }
#endif
      acc->encBytes += frameEnc;

#if MODE_ID != BM_A
      // ---- secondary: BOARD_C composite model (canvas -> RGB565 fb) -------
      // Honest metric = canvas bytes READ (host time can't model PSRAM
      // contention; on the device the LCD_CAM DMA is eating the same bus).
      {
        uint8_t *flat = cv->getBuffer();                // already flat (B) / flattened above (C)
        double c0 = now_us();
        compositeFlat4(fbRef, flat, H * STRW);
        double c1 = now_us();
        for (int y = 0; y < H; y++)
          if (!prle_decode_lut32(comp + (size_t)y * STRIDE, lineLen[y], W,
                                 fbRle + (size_t)y * (W >> 1), gComboLUT))
            fail(acc->name, f, y, "prle_decode_lut32 rejected");
        double c2 = now_us();
        acc->cFlatSum += c1 - c0; acc->cFlatBytes += (uint64_t)H * STRW;
        acc->cRleSum  += c2 - c1; acc->cRleBytes  += frameEnc;
        if (memcmp(fbRef, fbRle, (size_t)H * STRW * sizeof(uint32_t)) != 0)
          fail(acc->name, f, -1, "composite fb mismatch (byte-loop vs prle_decode_lut32)");
      }
#endif
    }
  }

  // ============================== report ==================================
  const double NF = (double)FRAMES;
  printf("## gfxbench — mode %s\n\n", modeName);
  printf("BOARD_C combined %dx%d, PFD %dx%d, ND %dx%d, %d frames, host g++ -O2 "
         "(host timings are RELATIVE — no PSRAM/cache model)\n\n",
         RGB_WIDTH, RGB_HEIGHT, W, PFD_REGION_H, W, ND_CANVAS_H, FRAMES);

  printf("| region | draw ms (min/max) | encode ms (min/max) | total ms | enc KB/frame | canvas KB | ratio | flat-4bit hash |\n");
  printf("|---|---|---|---|---|---|---|---|\n");
  double frameTotal = 0;
  for (Acc *a : { &accP, &accN }) {
    size_t rawB = MyCanvas8::bufBytes(a->w, a->h, true);   // flat packed4 = the common baseline
#if MODE_ID == BM_A
    size_t wireB = (size_t)a->w * a->h;                    // A's wire format is 8-bit RGB332
#else
    size_t wireB = rawB;
#endif
    double encKB = a->encBytes / NF / 1024.0;
    frameTotal += (a->drawSum + a->encSum) / NF;
    printf("| %s %dx%d | %.3f (%.3f/%.3f) | %.3f (%.3f/%.3f) | %.3f | %.1f | %.1f | %.1f%% | %016llx |\n",
           a->name, a->w, a->h,
           a->drawSum / NF / 1000.0, a->drawMin / 1000.0, a->drawMax / 1000.0,
           a->encSum  / NF / 1000.0, a->encMin  / 1000.0, a->encMax  / 1000.0,
           (a->drawSum + a->encSum) / NF / 1000.0,
           encKB, wireB / 1024.0, 100.0 * (a->encBytes / NF) / wireB,
           (unsigned long long)a->hash);
  }
  printf("| frame |  |  | %.3f |  |  |  | fps-equiv %.1f |\n\n", frameTotal / 1000.0, 1e6 / (frameTotal * 1000.0) * 1000.0);

  // Per-line encoded sizes vs the fixed slot stride (device comp-buffer sizing:
  // RLE332_MAX_BYTES(W) for A, PRLE_STRIDE(W) for B/C — at BOARD_D's W=450
  // those are the familiar 455 B vs 225 B slots).
  printf("### encoded line sizes (fixed comp slot stride = %zu B)\n\n", STRIDE);
  printf("| region | mean B/line | max B/line | stride use (max) |\n");
  printf("|---|---|---|---|\n");
  for (Acc *a : { &accP, &accN })
    printf("| %s | %.1f | %u | %.1f%% |\n", a->name,
           a->encBytes / NF / a->h, (unsigned)a->lineMax,
           100.0 * a->lineMax / (double)STRIDE);
  printf("\n");

#if MODE_ID == BM_C
  printf("### mode C line-mode stats (at finalize; flat lines = explodes + raw-poke flattens)\n\n");
  printf("| region | RUNS lines %% | mean runs/RUNS-line | FLAT lines/frame |\n");
  printf("|---|---|---|---|\n");
  for (Acc *a : { &accP, &accN }) {
    uint64_t tot = a->runsLines + a->flatLines;
    printf("| %s | %.1f%% | %.1f | %.1f |\n", a->name,
           tot ? 100.0 * a->runsLines / tot : 0.0,
           a->runsLines ? (double)a->runsRunSum / a->runsLines : 0.0,
           a->flatLines / NF);
  }
  printf("\n");
#endif

#if MODE_ID != BM_A
  printf("### BOARD_C composite model (canvas -> RGB565 framebuffer; honest metric = canvas bytes READ)\n\n");
  printf("| region | flat byte-loop ms | bytes read/frame | prle_decode_lut32 ms | bytes read/frame | read ratio |\n");
  printf("|---|---|---|---|---|---|\n");
  for (Acc *a : { &accP, &accN })
    printf("| %s | %.3f | %.0f | %.3f | %.0f | %.1f%% |\n", a->name,
           a->cFlatSum / NF / 1000.0, a->cFlatBytes / NF,
           a->cRleSum  / NF / 1000.0, a->cRleBytes  / NF,
           100.0 * a->cRleBytes / (double)a->cFlatBytes);
  printf("\n");
#endif

  printf("pixel-exactness: OK — every frame's stream decoded back to flat 4-bit and matched the canvas.\n");
  printf("cross-config check: compare the flat-4bit hashes above across modes A/B/C — they must be identical.\n");
  return 0;
}
