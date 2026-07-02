// ============================================================================
//  CombinedDisplayAmoled.ino — BOARD_D (LilyGO T4-S3, 2.41" RM690B0 AMOLED)
//
//  Single 450x600 (portrait) AMOLED over QSPI. COMBINED layout (PFD top, ND below)
//  reusing drawHorizonDisplay/drawNavigationDisplay + the color_index palette.
//  Panel + PMIC specifics live in libs/rm690b0 + libs/sy6970; the frame pipeline
//  (dual-mode PackCanvas draw -> PackRLE per-line streams -> decode+QSPI push)
//  lives here.
//
//  PERF / OVERLAP: the push is a POLLING transfer (queued QSPI DMA is broken on
//  this panel — see RM690B0.h), overlapped via the SECOND CORE: core 1 pushes the
//  PREVIOUS (complete, double-buffered) frame while core 0 draws this frame's ND;
//  the ND pass is skipped entirely on frames where its inputs are unchanged
//  (ndFrameKey below).
// ============================================================================
#include "config.h"
#if BOARD_D

#include <Wire.h>
#include "Arduino_GFX_Library.h"
#include "MyCanvas8.h"
#include "State.h"
#include "layout.h"
#include "map_zoom.h"
#include "libs/packgfx/PackRLE.h"
#include "libs/rm690b0/RM690B0.h"
#include "libs/sy6970/SY6970.h"
#define PACKRLE_MICROBENCH 0            // 1 = print head-to-head codec timings at boot
#if PACKRLE_MICROBENCH
#include "tools/gfxbench/RLE332.h"  // microbench comparison only
#endif

extern uint16_t color_index[];
extern HWCDC USBSerial;
extern float gPfdFps;
extern volatile unsigned long gPfdDrawUs;
extern volatile unsigned long gPfdBlitUs;   // reused for the push time (telemetry "blit=")
extern volatile unsigned long gNdDrawUs;    // ND-side draw+encode time (telemetry "nd_draw=")
extern volatile unsigned long gNdBlitUs;    // reused: ND draw-ONLY time (telemetry "nd_blit=")
void getState(state *out);
GFXcanvas8 generate_inc_map(int d, int sc);

// ---- panel + PMIC (libs/rm690b0, libs/sy6970) -------------------------------
#define AMO_QSPI_HZ   80000000               // request 80; GPIO matrix caps effective ~40 MHz (clean)
#define AMO_SEND_BUF 16384                   // pixels per QSPI chunk
// Fixed per-line compressed slot. PackRLE's provable worst case is exactly flat-packed4
// size — PRLE_STRIDE(450) = 225 B. The palette is applied at PUSH time (decode), so
// streams hold raw 4-bit palette indices and a palette edit recolors whole frames
// atomically.
#define AMO_SLOT         PRLE_STRIDE(RGB_WIDTH)
#define AMO_PUSH_LPC     36                            // lines/push chunk (36*450=16200 <= AMO_SEND_BUF)

static RM690B0 gAmo;
static SY6970  gPmic(Wire);                  // on the shared sensor/touch I2C bus (6/7)
// T4-S3 wiring: D0=14 D1=10 D2=16 D3=12 SCK=15 CS=11 RST=13 PMIC-EN=9; portrait
// MADCTL 0x00 with a 16-px column offset (vendor rotation 1).
static const RM690B0::Pins AMO_PINS = { 14, 10, 16, 12, 15, 11, 13, 9 };

// The sensor task reads battery voltage through this (see updateBatteryPMIC): the
// PMIC shares the sensor I2C bus, so all PMIC traffic stays on that task.
float sy6970ReadVbat() { return gPmic.readVbat(); }

// ---- combined render state -------------------------------------------------
static MyCanvas8  *gCmbPfd    = nullptr;   // RGB_WIDTH x PFD_REGION_H (top)
static MyCanvas8  *gCmbNd     = nullptr;   // RGB_WIDTH x ND_CANVAS_H  (bottom, overlaps up)
static GFXcanvas8 *gCmbIncMap = nullptr;   // pitch-ladder texture
// Double-buffered per-line PackRLE frame (PSRAM): line y occupies gComp[b] + y*AMO_SLOT,
// holding gLineLen[b][y] encoded bytes of raw palette indices. gBounce is the internal-SRAM
// decode target for the push (indices -> RGB332 via gIdx332 during decode).
static uint8_t    *gComp[2]   = {nullptr, nullptr};
static uint16_t   *gLineLen[2] = {nullptr, nullptr};
static uint8_t    *gBounce     = nullptr;            // AMO_PUSH_LPC lines, internal SRAM
static volatile int gDrawBuf  = 0;                   // buffer the cores draw into this frame
// Palette index -> nearest RGB332, sized 16: nibble 0xF is PackRLE's escape and can never
// decode as a literal, but the decoder takes a full lut[16] — pad the last entry.
// gPair332 is the 256-entry literal pair table for prle_decode_lut8p (2 px per lookup).
static_assert(NUM_COLORS <= 15, "PackRLE reserves nibble 0xF as the RLE escape");
static uint8_t     gIdx332[16];
static uint16_t    gPair332[256];

// (Re)build the index->RGB332 lookup from the live RGB565 palette. Called once at init
// and again whenever the config portal edits color_index[] (gPaletteDirty), on the render
// core so the encode never sees a half-updated table.
void amoRebuildPalette() {
  for (int i = 0; i < NUM_COLORS; i++) {
    uint16_t c = color_index[i];
    uint8_t R3 = (c >> 13) & 0x07, G3 = (c >> 8) & 0x07, B2 = (c >> 3) & 0x03;
    gIdx332[i] = (R3 << 5) | (G3 << 2) | B2;
  }
  for (int i = NUM_COLORS; i < 16; i++) gIdx332[i] = 0;   // incl. the 0xF escape slot
  for (int b = 0; b < 256; b++)                            // literal pair table (2 px/lookup)
    gPair332[b] = (uint16_t)(gIdx332[b >> 4] | (gIdx332[b & 0x0F] << 8));
}

// Frame encode now lives in the canvas itself (MyCanvas8::encodeFrame): lines still in
// run-list form emit via prle_encode_runs with no pixel scan at all — the draw already
// did the compression — and exploded/flattened lines take the word-at-a-time flat scan.
// Streams hold raw palette indices; the RGB332 palette is applied by the push's decode.

// Decode the RLE frame chunk-by-chunk into the internal bounce buffer and quad-DMA each chunk.
// The DMA reads internal SRAM (not PSRAM); only the small compressed data is read from PSRAM,
// so the push no longer fights the concurrent ND draw for PSRAM bandwidth.
static unsigned long gPushDecUs = 0;                   // PROF: decode share of the push
static void amoPushCompressed(const uint8_t *comp, const uint16_t *lineLen) {
  bool first = true;
  unsigned long decUs = 0, t;
  gAmo.ramBegin();
  for (int y0 = 0; y0 < RGB_HEIGHT; y0 += AMO_PUSH_LPC) {
    int lines = RGB_HEIGHT - y0; if (lines > AMO_PUSH_LPC) lines = AMO_PUSH_LPC;
    t = micros();
    for (int j = 0; j < lines; j++) {
      int y = y0 + j;
      // Decode indices -> RGB332 (runs = one memset each; literals batched 2 px/lookup
      // through gPair332). A malformed line (can't happen from our encoders; defensive)
      // blanks rather than pushing garbage.
      if (!prle_decode_lut8p(comp + (size_t)y * AMO_SLOT, lineLen[y],
                             RGB_WIDTH, gBounce + (size_t)j * RGB_WIDTH, gIdx332, gPair332))
        memset(gBounce + (size_t)j * RGB_WIDTH, 0, RGB_WIDTH);
    }
    decUs += micros() - t;
    gAmo.ramWrite(gBounce, (uint32_t)lines * RGB_WIDTH, first);   // 1 byte/px RGB332
    first = false;
  }
  gAmo.ramEnd();
  gPushDecUs = decUs;
}

#if PACKRLE_MICROBENCH
// Head-to-head on-device codec timings over realistic line styles, PSRAM source like
// the real ND canvas. TEMPORARY: deleted once the pipeline choice is settled.
static void packrleMicrobench() {
  const int W = RGB_WIDTH, REPS = 2000;
  uint8_t *i8   = (uint8_t *)heap_caps_malloc(W, MALLOC_CAP_SPIRAM);       // 8-bit line (PSRAM, like ND)
  uint8_t *pk   = (uint8_t *)heap_caps_malloc(W / 2, MALLOC_CAP_SPIRAM);   // packed line
  uint8_t *comp = (uint8_t *)heap_caps_malloc(512, MALLOC_CAP_SPIRAM);     // slot (PSRAM, like gComp)
  uint8_t *out  = (uint8_t *)heap_caps_malloc(W, MALLOC_CAP_INTERNAL);     // bounce (internal)
  if (!i8 || !pk || !comp || !out) { USBSerial.println("ubench: alloc fail"); return; }
  const char *names[4] = { "empty", "rose40", "dotted", "noise" };
  for (int s = 0; s < 4; s++) {
    for (int i = 0; i < W; i++) {
      uint8_t c = 0;
      if (s == 1)      c = (uint8_t)(((i * 40) / W) % 2 ? IGREY : IBLACK);   // ~40 runs
      else if (s == 2) c = (uint8_t)((i >> 1) & 1 ? IYELLOW : IBLACK);        // 2-px dots (worst-ish)
      else if (s == 3) c = (uint8_t)((i * 2654435761u >> 13) % 15);           // noise
      i8[i] = c;
      if (i & 1) pk[i >> 1] |= c; else pk[i >> 1] = (uint8_t)(c << 4);
    }
    unsigned long t, e332, e8, eflat, d332, dp;
    size_t l332, lp8;
    t = micros(); for (int r = 0; r < REPS; r++) l332 = rle332_encode_indexed(i8, W, comp, gIdx332);
    e332 = micros() - t;
    t = micros(); for (int r = 0; r < REPS; r++) lp8 = prle_encode_idx8(i8, W, comp);
    e8 = micros() - t;
    t = micros(); for (int r = 0; r < REPS; r++) lp8 = prle_encode_flat(pk, W, comp);
    eflat = micros() - t;
    l332 = rle332_encode_indexed(i8, W, comp, gIdx332);
    t = micros(); for (int r = 0; r < REPS; r++) rle332_decode(comp, l332, out, W);
    d332 = micros() - t;
    lp8 = prle_encode_idx8(i8, W, comp);
    t = micros(); for (int r = 0; r < REPS; r++) prle_decode_lut8p(comp, lp8, W, out, gIdx332, gPair332);
    dp = micros() - t;
    USBSerial.printf("ubench %-6s: enc332=%luns enc8=%luns encFlat=%luns | dec332=%luns decP=%luns | b332=%u bP=%u\n",
                     names[s], e332 * 1000 / REPS, e8 * 1000 / REPS, eflat * 1000 / REPS,
                     d332 * 1000 / REPS, dp * 1000 / REPS, (unsigned)l332, (unsigned)lp8);
  }
  heap_caps_free(i8); heap_caps_free(pk); heap_caps_free(comp); heap_caps_free(out);
}
#endif

void combinedDisplayInit() {
  delay(1500);
  bool ok = gAmo.begin(SPI3_HOST, AMO_PINS, AMO_QSPI_HZ, (AMO_SEND_BUF * 16) + 8,
                       /*madctl*/ 0x00, /*offX*/ 16, /*offY*/ 0, (uint8_t)AMOLED_BRIGHTNESS);
  USBSerial.printf("AMOLED(T4-S3): RM690B0 QSPI init -> %s, %dx%d portrait RGB332, CPU %d MHz\n",
                   ok ? "OK" : "FAILED", RGB_WIDTH, RGB_HEIGHT, getCpuFrequencyMhz());
  if (!gPmic.disableWatchdog())              // else the panel rail resets every ~40 s
    USBSerial.println("AMOLED: SY6970 not found @0x6A");
  gPmic.enableBatteryADC();                  // PMIC battery-voltage ADC (read in sensorTask)

  amoRebuildPalette();                       // index -> RGB332 (top 3R,3G,2B of the RGB565 palette)

  heap_caps_malloc_extmem_enable(100 * 1024);
  static GFXcanvas8 incmap = generate_inc_map(0.6 * PFD_REGION_H, lyt::txtScale(RGB_WIDTH));
  heap_caps_malloc_extmem_enable(256 * 1024);
  gCmbIncMap = &incmap;

  static MyCanvas8 pfd(RGB_WIDTH, PFD_REGION_H, false);
  static MyCanvas8 nd(RGB_WIDTH, ND_CANVAS_H, false);
  // PFD canvas: 4-bit packed dual-mode in INTERNAL SRAM. Packing halves it (~74 KB) so
  // it fits fast internal RAM even with the WiFi AP + both Remote ID receivers running —
  // the PFD draw is MEMORY-bound (measured 39 ms internal vs 59 ms PSRAM), so this
  // placement is worth ~half the frame. Dual-mode keeps the tape/sky rows in run form
  // (near-free encode); the attitude band is flattened by the sampler each frame.
  pfd.packed4 = true;
  pfd.dualMode = true;
  size_t pfdBytes = MyCanvas8::bufBytes(RGB_WIDTH, PFD_REGION_H, /*p4=*/true);
  uint8_t *pfdBuf = (uint8_t *)heap_caps_malloc(pfdBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!pfdBuf) pfdBuf = (uint8_t *)heap_caps_malloc(pfdBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  pfd.useBuffer(pfdBuf);
  // ND canvas -> 4-bit PACKED dual-mode in PSRAM: fillScreen is O(H) run resets (was a
  // 5.8 ms 135 KB memset at 8-bit), simple rows encode from their run-lists with no
  // pixel scan, scattered map rows self-demote to flat once per frame (RUN_CAP), and
  // mapLine takes the inline putNib path instead of the virtual drawPixel.
  nd.packed4 = true;
  nd.dualMode = true;
  nd.useBuffer((uint8_t *)heap_caps_malloc(MyCanvas8::bufBytes(RGB_WIDTH, ND_CANVAS_H, true),
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  gCmbPfd = &pfd;
  gCmbNd  = &nd;
  // Per-line PackRLE frame buffers (PSRAM; 225 B/line slots — half the old RLE332 455) +
  // line-length tables (internal) + the internal-SRAM bounce buffer the push decodes into.
  gComp[0] = (uint8_t *)heap_caps_malloc((size_t)RGB_HEIGHT * AMO_SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  gComp[1] = (uint8_t *)heap_caps_malloc((size_t)RGB_HEIGHT * AMO_SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  gLineLen[0] = (uint16_t *)heap_caps_malloc(RGB_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  gLineLen[1] = (uint16_t *)heap_caps_malloc(RGB_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  gBounce  = (uint8_t *)heap_caps_malloc((size_t)AMO_PUSH_LPC * RGB_WIDTH, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  gAmo.setAddrWindow(0, 0, RGB_WIDTH - 1, RGB_HEIGHT - 1);   // window is constant -> set ONCE
#if PACKRLE_MICROBENCH
  packrleMicrobench();
#endif
  USBSerial.printf("AMOLED: combined %dx%d RGB332+PackRLE (slot=%d), PFD=4bit/%s, iram free=%u\n",
                   RGB_WIDTH, RGB_HEIGHT, (int)AMO_SLOT,
                   esp_ptr_internal(pfdBuf) ? "SRAM" : "PSRAM",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

// Each core encodes its own region (cores are balanced; scheduling rebalances don't
// help). core1 draws+encodes PFD and pushes the previous frame; core0 draws+encodes ND.
static SemaphoreHandle_t gNdStart = nullptr;
static SemaphoreHandle_t gNdDone  = nullptr;
static state gCmbSnap;

// ---- ND change detection -----------------------------------------------------
// The ND redraws only when an input that changes its PIXELS changes. Heading is
// quantized to 0.25 deg — sub-pixel at the ~240 px compass rim — and positions to
// ~0.3 m (sub-pixel at the deepest zoom), so a quiescent bench/cruise frame hashes
// identically and the whole core-0 draw+encode is skipped (the previous encoded rows
// are reused; the palette is applied at push decode, so palette edits never need a
// redraw). Any real motion changes the key and the ND renders exactly as before.
uint32_t fplanRev();
float readBatteryVoltage();
static inline void ndkey__mix(uint32_t &h, uint32_t v) { h ^= v; h *= 16777619u; }
static uint32_t ndFrameKey(const state *s) {
  uint32_t h = 2166136261u;
  ndkey__mix(h, (uint32_t)lrintf(s->heading * 4.0f));
  ndkey__mix(h, (uint32_t)lrintf(s->last_lat * 4e5f));
  ndkey__mix(h, (uint32_t)lrintf(s->last_lon * 4e5f));
  ndkey__mix(h, (uint32_t)((s->GPS ? 1 : 0) | (s->has_pos ? 2 : 0) | (s->IMU ? 4 : 0)));
  ndkey__mix(h, (uint32_t)s->sats);
  ndkey__mix(h, (uint32_t)lrintf(s->ground_track * 4.0f));
  ndkey__mix(h, (uint32_t)lrintf(s->ground_speed * 4.0f));
  ndkey__mix(h, (uint32_t)lrintf(s->home_lat * 4e5f));
  ndkey__mix(h, (uint32_t)lrintf(s->home_lon * 4e5f));
  ndkey__mix(h, (uint32_t)s->n_rid);
  ndkey__mix(h, (uint32_t)s->n_rid_seen);
  for (int i = 0; i < s->n_rid && i < RID_MAX; i++) {
    ndkey__mix(h, (uint32_t)lrintf(s->rid[i].lat * 4e5f));
    ndkey__mix(h, (uint32_t)lrintf(s->rid[i].lon * 4e5f));
    ndkey__mix(h, (uint32_t)s->rid[i].alt_ft);
  }
  ndkey__mix(h, (uint32_t)gMapRangeM);
  ndkey__mix(h, (uint32_t)gMapLod);
  if (gMapFieldActive) {
    ndkey__mix(h, (uint32_t)lrintf(gMapFieldLat * 4e5f) ^ 0x9e3779b9u);
    ndkey__mix(h, (uint32_t)lrintf(gMapFieldLon * 4e5f));
  }
  ndkey__mix(h, fplanRev());
  // Key EXACTLY what the corner renders, at its own resolution: the "%.2fV" text (red
  // below 3.1 V). SoC buckets were coarser than the text and left it stale during skips.
  ndkey__mix(h, (uint32_t)lrintf(readBatteryVoltage() * 100.0f));
  return h;
}

void ndDrawTask(void *params) {
  for (;;) {
    xSemaphoreTake(gNdStart, portMAX_DELAY);
    unsigned long t0 = micros();
    drawNavigationDisplay(gCmbNd, &gCmbSnap);
    unsigned long t1 = micros();
    gCmbNd->encodeFrame(gComp[gDrawBuf] + (size_t)ND_TOP * AMO_SLOT,
                        gLineLen[gDrawBuf] + ND_TOP, AMO_SLOT, 0, ND_CANVAS_H);
    gNdDrawUs = micros() - t0;
    gNdBlitUs = t1 - t0;                // telemetry "nd_blit=": ND draw-ONLY (encode = nd_draw - nd_blit)
    xSemaphoreGive(gNdDone);
  }
}

void combinedTask(void *params) {
  init_state(&gCmbSnap);
  gNdStart = xSemaphoreCreateBinary();
  gNdDone  = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(ndDrawTask, "ndDraw", STACK_ND, NULL, PRIO_ND, NULL, CORE_SENSORS);
  int  cur = 0; bool pending = false;
  unsigned long prevTime = millis();
  for (;;) {
#if COMBINED_TEST_PATTERN
    static uint8_t tmp[RGB_WIDTH / 2];                      // packed 2 px/byte
    for (int y = 0; y < RGB_HEIGHT; y++) {
      uint8_t c = y < RGB_HEIGHT / 4 ? IRED : y < RGB_HEIGHT / 2 ? IGREEN   // palette INDICES —
                : y < 3 * RGB_HEIGHT / 4 ? IBLUE : IWHITE;                  // colored at push decode
      memset(tmp, (uint8_t)((c << 4) | c), sizeof tmp);
      gLineLen[0][y] = (uint16_t)prle_encode_flat(tmp, RGB_WIDTH, gComp[0] + (size_t)y * AMO_SLOT);
    }
    amoPushCompressed(gComp[0], gLineLen[0]);
    vTaskDelay(200);
    continue;
#endif
    if (gPaletteDirty) { amoRebuildPalette(); gPaletteDirty = false; }   // config portal edited the palette
    getState(&gCmbSnap);
    gCmbSnap.heading = lrintf(gCmbSnap.heading * 4.0f) * 0.25f;   // match ndFrameKey's quantum
    unsigned long t0 = micros();

    // Skip the whole core-0 ND pass when its inputs hash unchanged (see ndFrameKey).
    static uint32_t lastNdKey = 0;
    static bool     firstFrame = true;
    static uint8_t  ndStale[2] = { 1, 1 };   // buffer's ND rows older than the newest ND?
    static int      ndSkips = 0;
    uint32_t ndKey = ndFrameKey(&gCmbSnap);
    bool ndRedraw = firstFrame || (ndKey != lastNdKey);
    firstFrame = false;
    lastNdKey = ndKey;

    gDrawBuf = cur;
    if (ndRedraw) xSemaphoreGive(gNdStart);   // core 0: draw + encode ND of `cur` (in parallel)
    else ndSkips++;

    if (pending) amoPushCompressed(gComp[1 - cur], gLineLen[1 - cur]);   // push prev (overlaps ND draw)
    unsigned long tPush = micros();

    drawHorizonDisplay(gCmbPfd, gCmbIncMap, &gCmbSnap, /*showCompass*/ false);
    gCmbPfd->encodeFrame(gComp[cur], gLineLen[cur], AMO_SLOT, 0, ND_TOP);
    unsigned long tDraw = micros();

    if (ndRedraw) {
      xSemaphoreTake(gNdDone, portMAX_DELAY);
      ndStale[1 - cur] = 1;                  // the other buffer's ND rows are now old
      ndStale[cur]     = 0;
    } else if (ndStale[cur]) {
      // Reuse: copy the newest encoded ND rows into this buffer once; after that,
      // back-to-back skips cost nothing at all (both buffers already match).
      const uint8_t *src = gComp[1 - cur] + (size_t)ND_TOP * AMO_SLOT;
      uint8_t       *dst = gComp[cur]     + (size_t)ND_TOP * AMO_SLOT;
      for (int y = 0; y < ND_CANVAS_H; y++)
        memcpy(dst + (size_t)y * AMO_SLOT, src + (size_t)y * AMO_SLOT, gLineLen[1 - cur][ND_TOP + y]);
      memcpy(gLineLen[cur] + ND_TOP, gLineLen[1 - cur] + ND_TOP, ND_CANVAS_H * sizeof(uint16_t));
      ndStale[cur] = 0;
    }
    pending = true;
    cur = 1 - cur;

    gPfdDrawUs = tDraw - tPush;         // PFD draw + encode (core 1)
    gPfdBlitUs = tPush - t0;            // push of the previous frame
    static int profN = 0;               // PROF: push split + PFD phase split, ~1/s
    if ((++profN & 15) == 0) {
      extern volatile unsigned long gProfPfd[8];
      extern volatile unsigned long gProfNd[6];
      unsigned long sum = 0; for (int i = 0; i < 7; i++) sum += gProfPfd[i];
      USBSerial.printf("prof: push=%lu dec=%lu ndskip=%d/16 | pfd tc=%lu tapes=%lu att=%lu post=%lu enc=%lu | nd fill=%lu chart=%lu rose=%lu hdg+rings=%lu ovl=%lu corner=%lu enc=%lu\n",
                       gPfdBlitUs, gPushDecUs, ndSkips,
                       gProfPfd[0], gProfPfd[1] + gProfPfd[2] + gProfPfd[3] + gProfPfd[4],
                       gProfPfd[5], gProfPfd[6], gPfdDrawUs - sum,
                       gProfNd[0], gProfNd[1], gProfNd[2], gProfNd[3], gProfNd[4], gProfNd[5],
                       gNdDrawUs - gNdBlitUs);
      ndSkips = 0;
    }
    unsigned long now = millis(), dt = now - prevTime; prevTime = now;
    if (dt > 0) gPfdFps = 0.9f * gPfdFps + 0.1f * (1000.0f / dt);
    vTaskDelay(1);
  }
}

#endif // BOARD_D
