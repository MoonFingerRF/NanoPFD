// ============================================================================
//  CombinedDisplayAmoled.ino — BOARD_D (LilyGO T4-S3, 2.41" RM690B0 AMOLED)
//
//  Single 450x600 (portrait) AMOLED over QSPI. COMBINED layout (PFD top, ND below)
//  reusing drawHorizonDisplay/drawNavigationDisplay + the color_index palette.
//
//  SELF-CONTAINED RM690B0 QSPI driver (no LilyGo/SensorLib/XPowersLib). Working
//  settings: PORTRAIT MADCTL 0x00 + 16px col offset; RGB332 8bpp (0x3A=0x02);
//  PMIC-EN(GPIO9) high + SY6970 watchdog off; 80 MHz request (~40 MHz effective).
//
//  PERF / OVERLAP: true async (queued) QSPI DMA does NOT work on this panel —
//  sustained queued transfers never signal completion (post_cb never fires;
//  get_trans_result deadlocks when queued-ahead). So the push stays a reliable
//  POLLING transfer, and the overlap is done with the SECOND CORE instead: core 1
//  finishes the PFD early, then pushes the PREVIOUS (complete, double-buffered)
//  frame WHILE core 0 is still drawing this frame's ND. The 13 ms push hides under
//  the longer ND draw -> ~20 fps, fully reliable. (RGB332 already took ~12 -> 16.)
// ============================================================================
#include "config.h"
#if BOARD_D

#include <Wire.h>
#include "driver/spi_master.h"
#include "Arduino_GFX_Library.h"
#include "MyCanvas8.h"
#include "State.h"
#include "layout.h"
#include "PackRLE.h"
#define PACKRLE_MICROBENCH 0            // 1 = print head-to-head codec timings at boot
#if PACKRLE_MICROBENCH
#include "RLE332.h"                     // microbench comparison only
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

// ---- self-contained RM690B0 QSPI driver ------------------------------------
#define AMO_SPI_HOST  SPI3_HOST
#define AMO_QSPI_HZ   80000000               // request 80; GPIO matrix caps effective ~40 MHz (clean)
#define AMO_D0  14
#define AMO_D1  10
#define AMO_D2  16
#define AMO_D3  12
#define AMO_SCK 15
#define AMO_CS  11
#define AMO_RST 13
#define AMO_PMIC_EN 9
#define AMO_SEND_BUF 16384                   // pixels per QSPI chunk
#define AMO_MADCTL  (0x00)                   // portrait (vendor rotation 1)
#define AMO_OFF_X   16
#define AMO_OFF_Y   0
// Fixed per-line compressed slot. PackRLE's provable worst case is exactly flat-packed4
// size — PRLE_STRIDE(450) = 225 B vs the old RLE332_MAX_BYTES(450) = 455 B, halving the
// comp buffers. The palette is applied at PUSH time (prle_decode_lut8), so streams hold
// raw 4-bit palette indices and a palette edit recolors whole frames atomically.
#define AMO_SLOT         PRLE_STRIDE(RGB_WIDTH)
#define AMO_PUSH_LPC     36                            // lines/push chunk (36*450=16200 <= AMO_SEND_BUF)

static spi_device_handle_t gAmoSpi = nullptr;
static inline void amoCS(bool low) { digitalWrite(AMO_CS, low ? LOW : HIGH); }

static void amoWrite(uint8_t reg, const uint8_t *params, uint32_t len) {
  spi_transaction_t t; memset(&t, 0, sizeof(t));
  t.flags = SPI_TRANS_MULTILINE_CMD | SPI_TRANS_MULTILINE_ADDR;
  t.cmd  = 0x02;
  t.addr = (uint32_t)reg << 8;
  if (len) { t.tx_buffer = params; t.length = 8 * len; }
  amoCS(true); spi_device_polling_transmit(gAmoSpi, &t); amoCS(false);
}

static void amoSetAddr(uint16_t xs, uint16_t ys, uint16_t xe, uint16_t ye) {
  xs += AMO_OFF_X; xe += AMO_OFF_X; ys += AMO_OFF_Y; ye += AMO_OFF_Y;
  uint8_t c[4] = { (uint8_t)(xs >> 8), (uint8_t)xs, (uint8_t)(xe >> 8), (uint8_t)xe };
  uint8_t r[4] = { (uint8_t)(ys >> 8), (uint8_t)ys, (uint8_t)(ye >> 8), (uint8_t)ye };
  amoWrite(0x2A, c, 4);          // CASET
  amoWrite(0x2B, r, 4);          // RASET
  amoWrite(0x2C, NULL, 0);       // RAMWR
}

// Polling quad-write of the RGB332 frame (1 byte/pixel) in SEND_BUF-pixel chunks.
static void amoPush(const uint8_t *data, uint32_t len) {
  const uint8_t *p = data; bool first = true;
  amoCS(true);
  while (len) {
    uint32_t chunk = len > AMO_SEND_BUF ? AMO_SEND_BUF : len;
    spi_transaction_ext_t t; memset(&t, 0, sizeof(t));
    if (first) {
      t.base.flags = SPI_TRANS_MODE_QIO;
      t.base.cmd = 0x32; t.base.addr = 0x002C00; first = false;
    } else {
      t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD |
                     SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
      t.command_bits = 0; t.address_bits = 0; t.dummy_bits = 0;
    }
    t.base.tx_buffer = p; t.base.length = chunk * 8;   // 8 bits/pixel (RGB332)
    spi_device_polling_transmit(gAmoSpi, (spi_transaction_t *)&t);
    len -= chunk; p += chunk;
  }
  amoCS(false);
}

static bool amoBegin() {
  pinMode(AMO_CS, OUTPUT);      digitalWrite(AMO_CS, HIGH);
  pinMode(AMO_PMIC_EN, OUTPUT); digitalWrite(AMO_PMIC_EN, HIGH);   // enable the panel power rail
  pinMode(AMO_RST, OUTPUT);
  digitalWrite(AMO_RST, HIGH);  delay(20);
  digitalWrite(AMO_RST, LOW);   delay(20);
  digitalWrite(AMO_RST, HIGH);  delay(120);

  spi_bus_config_t bus; memset(&bus, 0, sizeof(bus));
  bus.data0_io_num = AMO_D0; bus.data1_io_num = AMO_D1;
  bus.data2_io_num = AMO_D2; bus.data3_io_num = AMO_D3;
  bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
  bus.sclk_io_num = AMO_SCK;
  bus.max_transfer_sz = (AMO_SEND_BUF * 16) + 8;
  bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS;
  if (spi_bus_initialize(AMO_SPI_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

  spi_device_interface_config_t dev; memset(&dev, 0, sizeof(dev));
  dev.command_bits = 8; dev.address_bits = 24; dev.mode = 0;
  dev.clock_speed_hz = AMO_QSPI_HZ; dev.spics_io_num = -1;
  dev.flags = SPI_DEVICE_HALFDUPLEX; dev.queue_size = 1;
  if (spi_bus_add_device(AMO_SPI_HOST, &dev, &gAmoSpi) != ESP_OK) return false;

  static const struct { uint8_t reg, param, len; } seq[] = {
    {0xFE,0x20,0x01},{0x26,0x0A,0x01},{0x24,0x80,0x01},{0x5A,0x51,0x01},{0x5B,0x2E,0x01},
    {0xFE,0x00,0x01},{0x3A,0x02,0x01},{0xC2,0x00,0x21},{0x35,0x00,0x01},{0x51,0x00,0x01},  // 3A=0x02: RGB332
    {0x11,0x00,0x80},{0x29,0x00,0x20},{0x51,0xFF,0x01},
  };
  for (uint32_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
    amoWrite(seq[i].reg, &seq[i].param, seq[i].len & 0x1F);
    if (seq[i].len & 0x80) delay(120);
    if (seq[i].len & 0x20) delay(10);
  }
  uint8_t madctl = AMO_MADCTL;          amoWrite(0x36, &madctl, 1);
  uint8_t br = (uint8_t)AMOLED_BRIGHTNESS; amoWrite(0x51, &br, 1);
  return true;
}

static void sy6970DisableWatchdog() {   // @0x6A on the onboard 6/7 I2C; disable the ~40s watchdog
  const uint8_t ADDR = 0x6A, REG07 = 0x07;
  Wire.beginTransmission(ADDR); Wire.write(REG07);
  if (Wire.endTransmission(false) != 0) { USBSerial.println("AMOLED: SY6970 not found @0x6A"); return; }
  if (Wire.requestFrom(ADDR, (uint8_t)1) != 1) return;
  uint8_t v = Wire.read() & 0xCF;
  Wire.beginTransmission(ADDR); Wire.write(REG07); Wire.write(v); Wire.endTransmission();
  USBSerial.printf("AMOLED: SY6970 watchdog disabled (REG07=0x%02X)\n", v);
}

// Turn on the SY6970's battery-voltage ADC: continuous ~1 Hz conversions (REG02
// CONV_RATE) so REG0E stays fresh, and drop SYS_MIN to 3.0 V (REG03) so the reading
// stays valid down into the low-battery zone on battery-only power. Pair with
// sy6970ReadVbat(). The T4-S3 has no battery divider pin — VBAT is PMIC-only.
static void sy6970EnableBatteryADC() {
  const uint8_t ADDR = 0x6A;
  Wire.beginTransmission(ADDR); Wire.write(0x03);          // REG03: SYS_MIN bits[3:1] -> 3.0 V
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(ADDR, (uint8_t)1) == 1) {
    uint8_t v = Wire.read() & ~0x0E;
    Wire.beginTransmission(ADDR); Wire.write(0x03); Wire.write(v); Wire.endTransmission();
  }
  Wire.beginTransmission(ADDR); Wire.write(0x02);          // REG02: CONV_RATE bit6 -> continuous ADC
  if (Wire.endTransmission(false) == 0 && Wire.requestFrom(ADDR, (uint8_t)1) == 1) {
    uint8_t v = Wire.read() | 0x40;
    Wire.beginTransmission(ADDR); Wire.write(0x02); Wire.write(v); Wire.endTransmission();
  }
}

// Read the SY6970 battery-voltage ADC (REG0E): VBAT = 2.304 V + 20 mV * N. Returns
// 0 if the PMIC doesn't answer. Shares the sensor I2C bus -> call from the sensor task.
float sy6970ReadVbat() {
  const uint8_t ADDR = 0x6A;
  Wire.beginTransmission(ADDR); Wire.write(0x0E);
  if (Wire.endTransmission(false) != 0)         return 0.0f;
  if (Wire.requestFrom(ADDR, (uint8_t)1) != 1)  return 0.0f;
  return 2.304f + 0.020f * (Wire.read() & 0x7F);
}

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
static unsigned long gPushDecUs = 0, gPushXfrUs = 0;   // PROF: decode vs QSPI split
static void amoPushCompressed(const uint8_t *comp, const uint16_t *lineLen) {
  bool first = true;
  unsigned long decUs = 0, t;
  amoCS(true);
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
    spi_transaction_ext_t tr; memset(&tr, 0, sizeof(tr));
    if (first) {
      tr.base.flags = SPI_TRANS_MODE_QIO; tr.base.cmd = 0x32; tr.base.addr = 0x002C00; first = false;
    } else {
      tr.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD |
                      SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
      tr.command_bits = 0; tr.address_bits = 0; tr.dummy_bits = 0;
    }
    tr.base.tx_buffer = gBounce; tr.base.length = (uint32_t)lines * RGB_WIDTH * 8;   // 8 bits/px
    spi_device_polling_transmit(gAmoSpi, (spi_transaction_t *)&tr);
  }
  amoCS(false);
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
  bool ok = amoBegin();
  USBSerial.printf("AMOLED(T4-S3): RM690B0 QSPI init -> %s, %dx%d portrait RGB332, CPU %d MHz\n",
                   ok ? "OK" : "FAILED", RGB_WIDTH, RGB_HEIGHT, getCpuFrequencyMhz());
  sy6970DisableWatchdog();
  sy6970EnableBatteryADC();                  // turn on the PMIC battery-voltage ADC (read in sensorTask)

  amoRebuildPalette();                       // index -> RGB332 (top 3R,3G,2B of the RGB565 palette)

  heap_caps_malloc_extmem_enable(100 * 1024);
  static GFXcanvas8 incmap = generate_inc_map(0.6 * PFD_REGION_H, lyt::txtScale(RGB_WIDTH));
  heap_caps_malloc_extmem_enable(256 * 1024);
  gCmbIncMap = &incmap;

  static MyCanvas8 pfd(RGB_WIDTH, PFD_REGION_H, false);
  static MyCanvas8 nd(RGB_WIDTH, ND_CANVAS_H, false);
  // The PFD draw is MEMORY-bound (measured: 35ms internal vs 67ms PSRAM), so it gets
  // the fast internal SRAM. The ND draw is COMPUTE-bound (~same speed either way) -> PSRAM.
  // PFD canvas -> internal SRAM: the PFD draw is MEMORY-bound (measured 39ms internal vs 59ms
  // PSRAM) so the fast RAM matters. ND canvas -> PSRAM: the ND draw is COMPUTE-bound (measured
  // 37ms IDENTICAL in internal vs PSRAM — it's map math/Bresenham, not pixel writes), so SRAM
  // would give it no speedup, and only one large contiguous internal block exists anyway.
  // PFD canvas -> 4-bit PACKED in INTERNAL SRAM. Packing halves it (~74 KB), so it fits fast
  // internal SRAM even with the WiFi AP + both Remote ID receivers running (the 8-bit 148 KB
  // version did NOT, and spilled to PSRAM -> PFD draw 39->59 ms + PSRAM contention). The
  // attitude sampler + all the draw primitives have a packed4 path. Falls back to PSRAM only if
  // the (now small) internal alloc somehow fails.
  pfd.packed4 = true;
  pfd.dualMode = true;                     // tape/sky rows stay run-form -> near-free encode
  size_t pfdBytes = MyCanvas8::bufBytes(RGB_WIDTH, PFD_REGION_H, /*p4=*/true);
  // ALWAYS internal SRAM. 4-bit packing halves the PFD to ~74 KB, so it now coexists with the
  // always-on WiFi (~44 KB) + BLE (~68 KB) — the old 8-bit 148 KB canvas could NOT, which is why
  // it used to spill to PSRAM (and cost ~half the fps). PSRAM only as a safety fallback.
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
  amoSetAddr(0, 0, RGB_WIDTH - 1, RGB_HEIGHT - 1);   // address window is constant -> set ONCE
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
float batteryPercentage();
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
  ndkey__mix(h, (uint32_t)lrintf(batteryPercentage() * 20.0f));   // 5% corner-bar buckets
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
