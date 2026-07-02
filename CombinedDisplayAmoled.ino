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

extern uint16_t color_index[];
extern HWCDC USBSerial;
extern float gPfdFps;
extern float gNdFps;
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
static uint8_t    *gBounce     = nullptr;            // 2x AMO_PUSH_LPC lines, internal (ping-pong)
static volatile int gDrawBuf  = 0;                   // buffer the cores draw into this frame
// Palette index -> nearest RGB332, sized 16: nibble 0xF is PackRLE's escape and can never
// decode as a literal, but the decoder takes a full lut[16] — pad the last entry.
// gPair332 is the 256-entry literal pair table for prle_decode_lut8p (2 px per lookup).
static_assert(NUM_COLORS <= 15, "PackRLE reserves nibble 0xF as the RLE escape");
static uint8_t     gIdx332[16];
static uint16_t    gPair332[256];
// DIRTY-BAND state: the encoded bytes of what the GLASS currently shows (the AMOLED's
// GRAM persists, so unchanged rows never need re-sending). Owned exclusively by the
// push (core 1); invalidated at boot and on palette rebuild (the palette is applied
// at decode, so identical encoded bytes then decode to different glass pixels).
static uint8_t    *gGlass      = nullptr;            // RGB_HEIGHT x AMO_SLOT (PSRAM)
static uint16_t   *gGlassLen   = nullptr;
static bool        gGlassValid = false;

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
  gGlassValid = false;            // palette applies at decode: same encoded bytes now
}                                 // mean different glass pixels -> next push goes full

// Frame encode now lives in the canvas itself (MyCanvas8::encodeFrame): lines still in
// run-list form emit via prle_encode_runs with no pixel scan at all — the draw already
// did the compression — and exploded/flattened lines take the word-at-a-time flat scan.
// Streams hold raw palette indices; the RGB332 palette is applied by the push's decode.

// Decode the RLE frame chunk-by-chunk into the internal bounce buffers and quad-DMA each
// chunk. The DMA reads internal SRAM (not PSRAM); only the small compressed data is read
// from PSRAM, so the push no longer fights the concurrent ND draw for PSRAM bandwidth.
//
// PIPELINED via split polling (ramWriteStart/ramWriteEnd): chunk n's transfer runs on
// the SPI DMA while this core decodes chunk n+1 into the OTHER bounce buffer, so the
// push costs ~max(decode, wire) instead of decode + wire. The queued/ISR async path
// stays off — it deadlocks on this panel (see libs/rm690b0) — this is the same polling
// driver, just with CPU work moved inside each transfer's flight time.
static unsigned long gPushDecUs = 0;                   // PROF: decode share of the push
static int           gPushLines = 0;                   // PROF: lines actually pushed

// Push rows [y0, y1] of the encoded frame: set the window, then the pipelined
// decode+wire loop (chunk n's QSPI DMA runs while this core decodes chunk n+1 into
// the other bounce half — split polling; the queued/ISR async path deadlocks on
// this panel, see libs/rm690b0).
static void amoPushBand(const uint8_t *comp, const uint16_t *lineLen, int y0, int y1) {
  gAmo.setAddrWindow(0, (uint16_t)y0, RGB_WIDTH - 1, (uint16_t)y1);
  gAmo.ramBegin();
  bool inflight = false;
  int  bb = 0;                                         // bounce half being FILLED
  for (int yb = y0; yb <= y1; yb += AMO_PUSH_LPC) {
    int lines = y1 + 1 - yb; if (lines > AMO_PUSH_LPC) lines = AMO_PUSH_LPC;
    uint8_t *dst = gBounce + (size_t)bb * AMO_PUSH_LPC * RGB_WIDTH;
    unsigned long t = micros();
    for (int j = 0; j < lines; j++) {
      int y = yb + j;
      // Decode indices -> RGB332 (runs = one memset each; literals batched 2 px/lookup
      // through gPair332). A malformed line (can't happen from our encoders; defensive)
      // blanks rather than pushing garbage.
      if (!prle_decode_lut8p(comp + (size_t)y * AMO_SLOT, lineLen[y],
                             RGB_WIDTH, dst + (size_t)j * RGB_WIDTH, gIdx332, gPair332))
        memset(dst + (size_t)j * RGB_WIDTH, 0, RGB_WIDTH);
    }
    gPushDecUs += micros() - t;
    if (inflight) gAmo.ramWriteEnd();                  // prev chunk finished under our decode
    gAmo.ramWriteStart(dst, (uint32_t)lines * RGB_WIDTH, yb == y0);   // 1 byte/px RGB332
    inflight = true;
    bb ^= 1;
  }
  if (inflight) gAmo.ramWriteEnd();
  gAmo.ramEnd();
  gPushLines += y1 + 1 - y0;
}

// Push one frame, skipping rows whose ENCODED bytes match what's already on the glass.
// Dirty rows are coalesced into bands (small clean gaps are absorbed rather than paying
// a window-switch per fragment). Falls back to a full-frame push when the glass state
// is unknown (boot) or wholesale recolored (palette edit).
static void amoPushCompressed(const uint8_t *comp, const uint16_t *lineLen) {
  gPushDecUs = 0; gPushLines = 0;
  if (!gGlassValid) {
    amoPushBand(comp, lineLen, 0, RGB_HEIGHT - 1);
    if (gGlass && gGlassLen) {
      memcpy(gGlass, comp, (size_t)RGB_HEIGHT * AMO_SLOT);
      memcpy(gGlassLen, lineLen, RGB_HEIGHT * sizeof(uint16_t));
      gGlassValid = true;
    }
    return;
  }
  const int GAP = 8;                 // clean rows absorbed into a band (~180 us of wire)
  int bandStart = -1, lastDirty = -1;
  for (int y = 0; y < RGB_HEIGHT; y++) {
    const uint8_t *ln = comp + (size_t)y * AMO_SLOT;
    bool dirty = lineLen[y] != gGlassLen[y] ||
                 memcmp(ln, gGlass + (size_t)y * AMO_SLOT, lineLen[y]) != 0;
    if (dirty) {
      memcpy(gGlass + (size_t)y * AMO_SLOT, ln, lineLen[y]);
      gGlassLen[y] = lineLen[y];
      if (bandStart < 0) bandStart = y;
      lastDirty = y;
    } else if (bandStart >= 0 && y - lastDirty > GAP) {
      amoPushBand(comp, lineLen, bandStart, lastDirty);
      bandStart = -1;
    }
  }
  if (bandStart >= 0) amoPushBand(comp, lineLen, bandStart, lastDirty);
}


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
  // TWO bounce buffers (ping-pong): the push decodes chunk n+1 into one while the
  // QSPI DMA shifts chunk n out of the other (split polling — see amoPushBand).
  gBounce  = (uint8_t *)heap_caps_malloc((size_t)2 * AMO_PUSH_LPC * RGB_WIDTH,
                                         MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  // On-glass encoded copy for the dirty-band push (each band sets its own window).
  gGlass    = (uint8_t *)heap_caps_malloc((size_t)RGB_HEIGHT * AMO_SLOT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  gGlassLen = (uint16_t *)heap_caps_malloc(RGB_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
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

// ND change detection is shared render-loop logic: ndFrameKey() lives in
// instrument_drawer.ino so every combined board skips identical frames identically.

// The ND encode is SPLIT across the cores: core 0 (this task) encodes the bottom
// half right after drawing while core 1 — which otherwise idles waiting on gNdDone
// during heavy map frames — encodes the top half after it finishes the PFD. The two
// halves write disjoint gComp rows and the canvas is read-only during encode.
static SemaphoreHandle_t gNdDrawn = nullptr;   // ND draw finished -> core1 may encode its half
#define ND_ENC_SPLIT (ND_CANVAS_H / 2)

void ndDrawTask(void *params) {
  for (;;) {
    xSemaphoreTake(gNdStart, portMAX_DELAY);
    unsigned long t0 = micros();
    drawNavigationDisplay(gCmbNd, &gCmbSnap);
    unsigned long t1 = micros();
    xSemaphoreGive(gNdDrawn);           // release core1 to encode the TOP half
    gCmbNd->encodeFrame(gComp[gDrawBuf] + (size_t)(ND_TOP + ND_ENC_SPLIT) * AMO_SLOT,
                        gLineLen[gDrawBuf] + ND_TOP + ND_ENC_SPLIT, AMO_SLOT,
                        ND_ENC_SPLIT, ND_CANVAS_H);
    gNdDrawUs = micros() - t0;
    gNdBlitUs = t1 - t0;                // telemetry "nd_blit=": ND draw-ONLY (encode = nd_draw - nd_blit)
    xSemaphoreGive(gNdDone);
  }
}

void combinedTask(void *params) {
  init_state(&gCmbSnap);
  gNdStart = xSemaphoreCreateBinary();
  gNdDone  = xSemaphoreCreateBinary();
  gNdDrawn = xSemaphoreCreateBinary();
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
    getState(&gCmbSnap);                                                 // (palette applies at push decode
    unsigned long t0 = micros();                                         //  here — no redraw needed)

    // Skip the whole core-0 ND pass when its inputs hash unchanged (ndFrameChanged
    // also quantizes the snapshot heading so drawn == keyed).
    static uint8_t  ndStale[2] = { 1, 1 };   // buffer's ND rows older than the newest ND?
    static int      ndSkips = 0;
    bool ndRedraw = ndFrameChanged(&gCmbSnap);
    if (ndRedraw) {                          // nd_fps telemetry = ND REDRAW rate (skips lower it)
      static unsigned long lastNd = 0; unsigned long nn = millis();
      if (lastNd && nn > lastNd) gNdFps = 0.9f * gNdFps + 0.1f * (1000.0f / (nn - lastNd));
      lastNd = nn;
    }

    gDrawBuf = cur;
    if (ndRedraw) xSemaphoreGive(gNdStart);   // core 0: draw + encode ND of `cur` (in parallel)
    else ndSkips++;

    if (pending) amoPushCompressed(gComp[1 - cur], gLineLen[1 - cur]);   // push prev (overlaps ND draw)
    unsigned long tPush = micros();

    drawHorizonDisplay(gCmbPfd, gCmbIncMap, &gCmbSnap, /*showCompass*/ false);
    gCmbPfd->encodeFrame(gComp[cur], gLineLen[cur], AMO_SLOT, 0, ND_TOP);
    unsigned long tDraw = micros();

    if (ndRedraw) {
      xSemaphoreTake(gNdDrawn, portMAX_DELAY);   // ND drawn: encode its TOP half here
      gCmbNd->encodeFrame(gComp[cur] + (size_t)ND_TOP * AMO_SLOT,
                          gLineLen[cur] + ND_TOP, AMO_SLOT, 0, ND_ENC_SPLIT);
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
      extern volatile unsigned long gProfChart[6];
      unsigned long sum = 0; for (int i = 0; i < 7; i++) sum += gProfPfd[i];
      USBSerial.printf("prof: push=%lu dec=%lu ln=%d/%d ndskip=%d/16 | pfd tc=%lu tapes=%lu att=%lu post=%lu enc=%lu | nd fill=%lu chart=%lu rose=%lu hdg+rings=%lu ovl=%lu corner=%lu enc=%lu | ch fill=%lu poly=%lu med=%lu seg=%lu ring=%lu\n",
                       gPfdBlitUs, gPushDecUs, gPushLines, RGB_HEIGHT, ndSkips,
                       gProfPfd[0], gProfPfd[1] + gProfPfd[2] + gProfPfd[3] + gProfPfd[4],
                       gProfPfd[5], gProfPfd[6], gPfdDrawUs - sum,
                       gProfNd[0], gProfNd[1], gProfNd[2], gProfNd[3], gProfNd[4], gProfNd[5],
                       gNdDrawUs - gNdBlitUs,
                       gProfChart[0], gProfChart[1], gProfChart[2], gProfChart[3], gProfChart[4]);
      ndSkips = 0;
    }
    unsigned long now = millis(), dt = now - prevTime; prevTime = now;
    if (dt > 0) gPfdFps = 0.9f * gPfdFps + 0.1f * (1000.0f / dt);
    vTaskDelay(1);
  }
}

#endif // BOARD_D
