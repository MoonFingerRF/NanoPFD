// ============================================================================
//  PipeBench.ino — run the BOARD_A / BOARD_C display pipelines ON THE LILYGO
//  (BOARD_D hardware) for real fps numbers without those panels connected.
//
//  Why this is representative:
//   - BOARD_A: an SPI master's wire time is identical with nothing listening,
//     so the ST7789 flush (dirty bands, split-polling, 80/40 MHz) runs at its
//     true cost against PHANTOM pins. Pins are chosen to touch NOTHING the
//     T4-S3 uses: PFD on 1/2/3/21 (free header pins), ND on 39/40/41/42 (JTAG
//     pins, unused). BOARD_D owns 0, 6, 7, 9-16, 19/20 (USB), 44 — all avoided.
//   - BOARD_C: its "panel push" is a decode into a PSRAM framebuffer; the bench
//     allocates a real 480x640 RGB565 buffer and decodes into it. CAVEAT: the
//     real 2.8B's LCD_CAM continuously scans that buffer, stealing PSRAM
//     bandwidth the bench doesn't reproduce — real-board numbers will be
//     somewhat lower, especially for draw-heavy frames.
//  Sensors, radios, AP, and the web portal all run normally (real BOARD_D
//  pins), so the numbers include the same radio/sensor contention the real
//  boards see. The AMOLED pipeline is NOT started in bench mode (clean cores);
//  the panel stays dark until normal firmware is reflashed.
//
//  Select in config.h: PIPE_BENCH 0=off, 1=BOARD_A pipeline, 2=BOARD_C pipeline.
// ============================================================================
#include "config.h"
#if BOARD_D && (PIPE_BENCH || BENCH_MOTION)
#include "State.h"

// ---------------------------------------------------------------------------
//  BENCH_MOTION: overwrite the shared state with a continuously-flying
//  trajectory AFTER the real sensors were read (their I2C/UART traffic and
//  radio contention stay), so every frame differs — the ND never skips, the
//  dirty-row flushes carry real in-flight loads, and fps numbers are the
//  honest "everything moving" case on ANY board's pipeline:
//    25 deg rolling + 8 deg pitching, 9 deg/s turn (3x standard rate),
//    120 kt ground speed integrated across the chart (real map translation,
//    LOD/medroads churn), breathing altitude/VSI/airspeed/g, moving slip
//    ball, and two orbiting Remote ID targets.
// ---------------------------------------------------------------------------
void benchMotion(state *s) {
  const float D2R = 0.0174533f;
  float t = millis() * 1e-3f;
  static float lat = MAP_DEFAULT_LAT, lon = MAP_DEFAULT_LON;
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  float dt = lastMs ? (now - lastMs) * 1e-3f : 0.0f;
  lastMs = now;

  float roll  = 25.0f * sinf(t * 0.9f);
  float pitch =  8.0f * sinf(t * 0.55f);
  float cr = cosf(roll * D2R), sr = sinf(roll * D2R);
  float cp = cosf(pitch * D2R), sp = sinf(pitch * D2R);
  s->gx = sr * cp; s->gy = -cr * cp; s->gz = sp;     // down vector: bank/pitch as above
  s->heading = fmodf(t * 9.0f, 360.0f);
  s->IMU = true;
  s->g = 1.0f + 0.25f * sinf(t * 1.3f);
  if (s->g > s->max_g) s->max_g = s->g;
  s->ax = 2.0f * sinf(t * 0.7f); s->ay = 9.8f; s->az = 0;     // slip-ball wobble

  s->alt = 3500.0f + 400.0f * sinf(t * 0.10f);
  s->vertical_speed = 400.0f * 0.10f * cosf(t * 0.10f) * 60.0f;
  s->air_speed    = 115.0f + 15.0f * sinf(t * 0.20f);
  s->ground_speed = 120.0f + 10.0f * sinf(t * 0.15f);
  s->ground_track = fmodf(s->heading + 8.0f, 360.0f);
  s->BPS = s->ASI = true;

  float v = s->ground_speed * 0.51444f;              // kt -> m/s, integrate along track
  lat += v * cosf(s->ground_track * D2R) * dt / 111320.0f;
  lon += v * sinf(s->ground_track * D2R) * dt / (111320.0f * cosf(lat * D2R));
  s->lat = s->last_lat = lat; s->lon = s->last_lon = lon;
  s->gps_alt = s->alt; s->GPS = true; s->has_pos = true; s->sats = 14;
  s->home_lat = MAP_DEFAULT_LAT; s->home_lon = MAP_DEFAULT_LON;

  s->n_rid = 2; s->n_rid_seen = 2;                   // two orbiting drones
  for (int i = 0; i < 2; i++) {
    float a = t * (0.25f + 0.12f * i) + i * 2.7f;
    s->rid[i].lat = lat + 0.012f * cosf(a);
    s->rid[i].lon = lon + 0.015f * sinf(a);
    s->rid[i].alt_ft = 250 + 90 * i;
  }
}
#endif // BOARD_D && (PIPE_BENCH || BENCH_MOTION)

#if BOARD_D && PIPE_BENCH

#include <Wire.h>
#include "MyCanvas8.h"
#include "State.h"
#include "layout.h"
#include <NanoGFX.h>
#include <ST7789.h>

extern uint16_t color_index[];
extern HWCDC USBSerial;
extern float gPfdFps, gNdFps;
extern volatile unsigned long gPfdDrawUs, gPfdBlitUs, gNdDrawUs, gNdBlitUs;
void getState(state *out);
GFXcanvas8 generate_inc_map(int d, int sc);

// Wire-order RGB565 pair LUT (SPI panels) + native pair LUT (RGB framebuffer).
static uint32_t gBenchPairWire[256], gBenchPairNat[256];
static void benchRebuildPalettes() {
  uint16_t sw[16], nat[16];
  for (int i = 0; i < 16; i++) {
    uint16_t c = (i < NUM_COLORS) ? color_index[i] : 0;
    nat[i] = c;
    sw[i] = (uint16_t)((c >> 8) | (c << 8));
  }
  for (int b = 0; b < 256; b++) {
    gBenchPairWire[b] = (uint32_t)sw[b >> 4]  | ((uint32_t)sw[b & 15]  << 16);
    gBenchPairNat[b]  = (uint32_t)nat[b >> 4] | ((uint32_t)nat[b & 15] << 16);
  }
}

#if PIPE_BENCH == 1
// ===========================================================================
//  BOARD_A pipeline: two ST7789s (280x240 PFD @80 MHz, 240x280 ND @40 MHz),
//  each = packed dual canvas -> encode -> PackFlush -> split-polling SPI push.
//  Mirrors InstrumentPanel.ino's pfdTask/ndTask verbatim.
// ===========================================================================
#define BA_PFD_W 280
#define BA_PFD_H 240
#define BA_ND_W  240
#define BA_ND_H  280
#define BA_LPC   12

static ST7789 gBenchPfdTft, gBenchNdTft;
static volatile int gBenchPfdRows = 0, gBenchNdRows = 0;   // rows pushed (prof)

static uint32_t gBenchP3[256];                       // ND RGB444 wire LUT (mirrors BOARD_A)
static void benchBuildP3() {
  uint16_t p444[16];
  for (int i = 0; i < 16; i++) {
    uint16_t c = (i < NUM_COLORS) ? color_index[i] : 0;
    p444[i] = (uint16_t)((((c >> 12) & 0xF) << 8) | (((c >> 7) & 0xF) << 4) | ((c >> 1) & 0xF));
  }
  for (int b = 0; b < 256; b++) {
    uint16_t a4 = p444[b >> 4], b4 = p444[b & 0x0F];
    gBenchP3[b] = (uint32_t)(a4 >> 4) | ((uint32_t)(((a4 & 0xF) << 4) | (b4 >> 8)) << 8) |
                  ((uint32_t)(b4 & 0xFF) << 16);
  }
}
static void benchPushBand(ST7789 &tft, const uint8_t *comp, const uint16_t *lens,
                          size_t slot, int W, uint8_t *bounce, int y0, int y1, bool rgb444) {
  const size_t rowB = rgb444 ? (size_t)(W / 2) * 3 : (size_t)W * 2;
  const size_t halfB = (size_t)BA_LPC * rowB + 4;
  tft.setAddrWindow(0, (uint16_t)y0, (uint16_t)(W - 1), (uint16_t)y1);
  tft.ramBegin();
  bool inflight = false; int bb = 0;
  for (int yb = y0; yb <= y1; yb += BA_LPC) {
    int n = y1 + 1 - yb; if (n > BA_LPC) n = BA_LPC;
    uint8_t *dst = bounce + (size_t)bb * halfB;
    for (int j = 0; j < n; j++) {
      const uint8_t *ln = comp + (size_t)(yb + j) * slot;
      if (rgb444) prle_decode_p3(ln, lens[yb + j], W, dst + (size_t)j * rowB, gBenchP3);
      else prle_decode_lut32(ln, lens[yb + j], W, (uint32_t *)(dst + (size_t)j * rowB), gBenchPairWire);
    }
    if (inflight) tft.ramWriteEnd();
    tft.ramWriteStart(dst, (uint32_t)n * rowB);
    inflight = true; bb ^= 1;
  }
  if (inflight) tft.ramWriteEnd();
  tft.ramEnd();
}

static void benchPfdTask(void *) {
  state snap; init_state(&snap);
  static MyCanvas8 cv(BA_PFD_W, BA_PFD_H, false);
  cv.packed4 = true; cv.dualMode = true;
  cv.useBuffer((uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(BA_PFD_W, BA_PFD_H, true),
                                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
  const size_t SLOT = cv.lineSlotBytes();
  // Pitch-ladder texture -> PSRAM ON THE BENCH ONLY (the LilyGO's radios need the
  // internal headroom; the real BOARD_A keeps it internal). Slightly slower
  // attitude sampling here than the real board would see.
  heap_caps_malloc_extmem_enable(8 * 1024);
  static GFXcanvas8 inc = generate_inc_map(0.6 * BA_PFD_H, lyt::txtScale(BA_PFD_W));
  heap_caps_malloc_extmem_enable(256 * 1024);
  // comp lives in PSRAM ON THE BENCH ONLY: the LilyGO's radios need ~71 KB of
  // internal SRAM that the real BOARD_A doesn't have committed elsewhere. Costs
  // the bench ~1 ms/frame of encode/flush traffic vs the real board (noted in
  // the results) — the real BOARD_A keeps comp internal.
  uint8_t  *comp = (uint8_t *)heap_caps_malloc((size_t)BA_PFD_H * SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint16_t *lens = (uint16_t *)heap_caps_malloc(BA_PFD_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  uint32_t *hsh  = (uint32_t *)heap_caps_malloc(BA_PFD_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
  uint8_t  *bnc  = (uint8_t *)heap_caps_malloc((size_t)2 * (BA_LPC * BA_PFD_W * 2 + 4), MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  static PackFlush fl;
  fl.beginHashed((uint32_t *)heap_caps_malloc(BA_PFD_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL),
                 (uint16_t *)heap_caps_malloc(BA_PFD_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL), BA_PFD_H);
  // PHANTOM pins (free on the T4-S3): DC=1 CS=2 SCK=3 MOSI=21; 80 MHz like BOARD_A's PFD.
  gBenchPfdTft.begin(SPI2_HOST, ST7789::Pins{ 1, 2, 3, 21, -1, -1 }, 80000000,
                     (uint32_t)BA_LPC * BA_PFD_W * 2 * 16 + 8);
  gBenchPfdTft.setRotation(3, 20, 0);
  unsigned long prev = millis();
  for (;;) {
    getState(&snap);
    unsigned long t0 = micros();
    drawHorizonDisplay(&cv, &inc, &snap, true);
    cv.encodeFrame(comp, lens, SLOT, 0, BA_PFD_H, hsh);
    gPfdDrawUs = micros() - t0;
    gBenchPfdRows += fl.flushHashed(lens, hsh, 8, [&](int y0, int y1) {
      benchPushBand(gBenchPfdTft, comp, lens, SLOT, BA_PFD_W, bnc, y0, y1, false);
    });
    gPfdBlitUs = micros() - t0 - gPfdDrawUs;
    unsigned long now = millis(), dt = now - prev; prev = now;
    if (dt > 0) gPfdFps = 0.9f * gPfdFps + 0.1f * (1000.0f / dt);
    vTaskDelay(1);
  }
}

static void benchNdTask(void *) {
  state snap; init_state(&snap);
  static MyCanvas8 cv(BA_ND_W, BA_ND_H, false);
  cv.packed4 = true; cv.dualMode = true;
  cv.useBuffer((uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(BA_ND_W, BA_ND_H, true),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  const size_t SLOT = cv.lineSlotBytes();
  uint8_t  *comp = (uint8_t *)heap_caps_malloc((size_t)BA_ND_H * SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint16_t *lens = (uint16_t *)heap_caps_malloc(BA_ND_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  uint32_t *hsh  = (uint32_t *)heap_caps_malloc(BA_ND_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
  uint8_t  *bnc  = (uint8_t *)heap_caps_malloc((size_t)2 * (BA_LPC * (BA_ND_W / 2) * 3 + 4), MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  static PackFlush fl;
  fl.beginHashed((uint32_t *)heap_caps_malloc(BA_ND_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL),
                 (uint16_t *)heap_caps_malloc(BA_ND_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL), BA_ND_H);
  benchBuildP3();
  // PHANTOM pins (JTAG, unused): DC=39 CS=40 SCK=41 MOSI=42; 40 MHz + RGB444 like BOARD_A's ND.
  gBenchNdTft.begin(SPI3_HOST, ST7789::Pins{ 39, 40, 41, 42, -1, -1 }, 40000000,
                    (uint32_t)BA_LPC * BA_ND_W * 2 * 16 + 8, true, 0x53);
  gBenchNdTft.setRotation(2, 0, 20);
  unsigned long prev = millis();
  for (;;) {
    getState(&snap);
    if (!ndFrameChanged(&snap)) { vTaskDelay(2); continue; }
    unsigned long t0 = micros();
    drawNavigationDisplay(&cv, &snap);
    cv.encodeFrame(comp, lens, SLOT, 0, BA_ND_H, hsh);
    gNdDrawUs = micros() - t0;
    unsigned long t1 = micros();
    gBenchNdRows += fl.flushHashed(lens, hsh, 8, [&](int y0, int y1) {
      benchPushBand(gBenchNdTft, comp, lens, SLOT, BA_ND_W, bnc, y0, y1, true);
    });
    gNdBlitUs = micros() - t1;
    unsigned long now = millis(), dt = now - prev; prev = now;
    if (dt > 0) gNdFps = 0.9f * gNdFps + 0.1f * (1000.0f / dt);
    vTaskDelay(1);
  }
}
#endif // PIPE_BENCH == 1

#if PIPE_BENCH == 2
// ===========================================================================
//  BOARD_C pipeline: 480x640 combined panel, decode dirty rows into a PSRAM
//  RGB565 framebuffer (the LCD_CAM scan contention is NOT reproduced — real
//  numbers will be somewhat lower). Geometry mirrors the BOARD_C config.
// ===========================================================================
#define BC_W      480
#define BC_H      640
#define BC_PFD_H  360
#define BC_OVL    39                      // ND_OVERLAP = 23 + PFD_SHIFT(16)
#define BC_ND_TOP (BC_PFD_H - BC_OVL)     // 321
#define BC_ND_H   (BC_H - BC_ND_TOP)      // 319
static const size_t BC_SLOT = PRLE_STRIDE(BC_W) + (PRLE_STRIDE(BC_W) & 1);

static SemaphoreHandle_t gBcFresh = nullptr;
static MyCanvas8 *gBcNdCv = nullptr;
static uint8_t   *gBcStage[2];  static uint16_t *gBcStageLen[2]; static uint32_t *gBcStageHash[2];
static volatile int gBcStageIdx = 0;
static volatile int gBcRows = 0;
static state gBcNdSnap;

static void benchCNdTask(void *) {
  init_state(&gBcNdSnap);
  int sb = 0;
  for (;;) {
    getState(&gBcNdSnap);
    if (!ndFrameChanged(&gBcNdSnap)) { vTaskDelay(2); continue; }
    unsigned long t0 = micros();
    drawNavigationDisplay(gBcNdCv, &gBcNdSnap);
    unsigned long t1 = micros();
    gBcNdCv->encodeFrame(gBcStage[sb], gBcStageLen[sb], BC_SLOT, 0, BC_ND_H, gBcStageHash[sb]);
    gNdDrawUs = micros() - t0; gNdBlitUs = t1 - t0;
    gBcStageIdx = sb;
    xSemaphoreGive(gBcFresh);
    static unsigned long lastNd = 0; unsigned long nn = millis();
    if (lastNd && nn > lastNd) gNdFps = 0.9f * gNdFps + 0.1f * (1000.0f / (nn - lastNd));
    lastNd = nn;
    sb ^= 1;
  }
}

static void benchCTask(void *) {
  state snap; init_state(&snap);
  static MyCanvas8 pfd(BC_W, BC_PFD_H, false), nd(BC_W, BC_ND_H, false);
  pfd.packed4 = pfd.dualMode = true;
  nd.packed4  = nd.dualMode  = true;
  uint8_t *pb = (uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(BC_W, BC_PFD_H, true),
                                            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!pb) pb = (uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(BC_W, BC_PFD_H, true),
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  USBSerial.printf("[BENCH C] PFD canvas %s\n", esp_ptr_internal(pb) ? "INTERNAL" : "PSRAM");
  pfd.useBuffer(pb);
  nd.useBuffer((uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(BC_W, BC_ND_H, true),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  gBcNdCv = &nd;
  heap_caps_malloc_extmem_enable(100 * 1024);
  static GFXcanvas8 inc = generate_inc_map(0.6 * BC_PFD_H, lyt::txtScale(BC_W));
  heap_caps_malloc_extmem_enable(256 * 1024);
  uint16_t *fb   = (uint16_t *)heap_caps_malloc((size_t)BC_W * BC_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint8_t  *comp = (uint8_t *)heap_caps_malloc((size_t)BC_H * BC_SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  uint16_t *lens = (uint16_t *)heap_caps_malloc(BC_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  uint32_t *hsh  = (uint32_t *)heap_caps_malloc(BC_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
  memset(lens, 0, BC_H * sizeof(uint16_t));
  memset(hsh, 0, BC_H * sizeof(uint32_t));
  static PackFlush fl;
  fl.beginHashed((uint32_t *)heap_caps_malloc(BC_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL),
                 (uint16_t *)heap_caps_malloc(BC_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL), BC_H);
  gBcFresh = xSemaphoreCreateBinary();
  for (int b = 0; b < 2; b++) {
    gBcStage[b]    = (uint8_t *)heap_caps_malloc((size_t)BC_ND_H * BC_SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    gBcStageLen[b] = (uint16_t *)heap_caps_malloc(BC_ND_H * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
    gBcStageHash[b] = (uint32_t *)heap_caps_malloc(BC_ND_H * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
  }
  xTaskCreatePinnedToCore(benchCNdTask, "bcNd", STACK_ND, NULL, PRIO_ND, NULL, CORE_SENSORS);
  unsigned long prev = millis();
  for (;;) {
    getState(&snap);
    unsigned long t0 = micros();
    drawHorizonDisplay(&pfd, &inc, &snap, false);
    pfd.encodeFrame(comp, lens, BC_SLOT, 0, BC_ND_TOP, hsh);
    unsigned long tPfd = micros();
    if (xSemaphoreTake(gBcFresh, 0) == pdTRUE) {
      int si = gBcStageIdx;
      uint8_t *dst = comp + (size_t)BC_ND_TOP * BC_SLOT;
      for (int y = 0; y < BC_ND_H; y++)
        memcpy(dst + (size_t)y * BC_SLOT, gBcStage[si] + (size_t)y * BC_SLOT, gBcStageLen[si][y]);
      memcpy(lens + BC_ND_TOP, gBcStageLen[si], BC_ND_H * sizeof(uint16_t));
      memcpy(hsh + BC_ND_TOP, gBcStageHash[si], BC_ND_H * sizeof(uint32_t));
    }
    gBcRows += fl.flushHashed(lens, hsh, 0, [&](int y0, int y1) {
      for (int y = y0; y <= y1; y++)
        prle_decode_lut32(comp + (size_t)y * BC_SLOT, lens[y], BC_W,
                          (uint32_t *)(fb + (size_t)y * BC_W), gBenchPairNat);
    });
    gPfdBlitUs = micros() - tPfd;
    gPfdDrawUs = tPfd - t0;
    unsigned long now = millis(), dt = now - prev; prev = now;
    if (dt > 0) gPfdFps = 0.9f * gPfdFps + 0.1f * (1000.0f / dt);
    vTaskDelay(1);
  }
}
#endif // PIPE_BENCH == 2

// ~1/s bench stats on top of the standard telemetry line.
static void benchStatTask(void *) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(2000));
#if PIPE_BENCH == 1
    static int pp = 0, pn = 0;
    USBSerial.printf("[BENCH A] pushed rows/2s: pfd=%d nd=%d\n", gBenchPfdRows - pp, gBenchNdRows - pn);
    pp = gBenchPfdRows; pn = gBenchNdRows;
#else
    static int pc = 0;
    USBSerial.printf("[BENCH C] composited rows/2s: %d\n", gBcRows - pc);
    pc = gBcRows;
#endif
  }
}

void pipeBenchInit() {
  benchRebuildPalettes();
#if PIPE_BENCH == 1
  USBSerial.println("[BENCH] BOARD_A pipeline on LilyGO (phantom ST7789s: 1/2/3/21 + 39/40/41/42)");
  xTaskCreatePinnedToCore(benchPfdTask, "bPfd", STACK_PFD, NULL, PRIO_PFD, NULL, CORE_PFD);
  xTaskCreatePinnedToCore(benchNdTask,  "bNd",  STACK_ND,  NULL, PRIO_ND,  NULL, CORE_SENSORS);
#else
  USBSerial.println("[BENCH] BOARD_C pipeline on LilyGO (PSRAM framebuffer, no LCD_CAM scan)");
  xTaskCreatePinnedToCore(benchCTask, "bCmb", STACK_PFD, NULL, PRIO_PFD, NULL, CORE_PFD);
#endif
  xTaskCreatePinnedToCore(benchStatTask, "bStat", 3072, NULL, 1, NULL, CORE_SENSORS);
}

#endif // BOARD_D && PIPE_BENCH
