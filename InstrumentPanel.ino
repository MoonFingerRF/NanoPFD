// ============================================================================
//  InstrumentPanel — a DIY glass-cockpit EFIS for ESP32-S3
//
//  Top-level sketch: wires up the hardware, builds the display(s), and starts
//  the FreeRTOS tasks. The actual rendering lives in instrument_drawer.ino and
//  the sensor drivers in IMU.ino / ASI.ino / GPS.ino.
//
//  Task layout (see config.h to tune cores/priorities):
//    sensorTask  core 0           - polls all I2C sensors into gLocal
//    pfdTask     core 1, high pri  - renders the Primary Flight Display
//    ndTask      core 0, low pri   - renders the Navigation Display (optional)
//    loop()      core 1, low pri   - soft power button + debug telemetry
//
//  Cross-task data flows through the mutex-guarded global `State`.
// ============================================================================

#include <SPI.h>
#include <Wire.h>

#include <Arduino.h>
#include "HWCDC.h"
#include "esp_task_wdt.h"
#include <Preferences.h>   // NVS storage for the altimeter setting (recalled after power-off)
#include "Arduino_GFX_Library.h"

#include "config.h"      // pins, screen sizes, tunables, color indices
#include "State.h"       // shared flight-state struct + init/copy helpers
#include "RemoteID.h"    // FAA Remote ID (OpenDroneID) BLE + WiFi traffic receiver
#include "map_zoom.h"    // runtime touch-zoom range/tier + field-mode state
#include "Touch.h"       // GT911/CST226 tap reader that drives the zoom
#include "MyCanvas8.h"   // MyCanvas8 = PackCanvas (NanoGFX library), all boards
#include <ST7789.h>      // NanoGFX SPI panel driver (BOARD_A panels + PipeBench);
                         // included unconditionally so Arduino's auto-generated
                         // prototypes (emitted before later .ino includes) see the type
#include "layout.h"      // resolution-independent layout math (txtScale, etc.)
#include "chart_data.h"  // ND moving-map data + MapProj (types needed before auto-prototypes)

HWCDC USBSerial;


// RGB565 values for the 8-bit indexed canvas palette (indices defined in config.h)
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
  0x4208,  // IDGREY (dark grey for roads)
  0xFD20,  // IORANGE (Remote ID traffic)
  0x000C,  // IDBLUE (dark blue water: (0,0,98) on RGB565, -> RGB332 0x01 on the LilyGO)
  0x2104   // IMROAD (dim dark grey for medium roads — darker than IDGREY interstates)
};

// Local altimeter setting (inHg, the "Kollsman" value). The IO0 button adjusts it
// (see loop()); the altitude calc (ASI.ino) uses gBaroInHg * 33.8639 -> hPa. Persisted
// to NVS (debounced) so it survives power-off.
volatile float gBaroInHg = 29.92f;
Preferences    baroPrefs;

// Compass north offset (deg) added to both IMUs' heading, and a flag that tells the
// AMOLED to rebuild its RGB332 palette LUT — both set live from the config portal.
volatile float gHeadingOffset = HEADING_OFFSET_DEF;
volatile bool  gPaletteDirty   = false;

// Runtime-tunable instrument params (config portal). Default from the config.h #defines.
volatile float gAlphaAtt = ALPHA_ATTITUDE, gAlphaG = ALPHA_GFORCE, gAlphaAlt = ALPHA_ALT,
               gAlphaVs  = ALPHA_VSPEED,   gAlphaAsi = ALPHA_ASPEED;
volatile float gVsiFs = VSI_FULL_SCALE, gGmeterFs = GMETER_FS;
volatile uint8_t gUnitAsi = UNIT_ASI_DEF, gUnitGs = UNIT_GS_DEF, gUnitAlt = UNIT_ALT_DEF;
volatile float gV1 = V1_DEF, gVr = VR_DEF, gVStall = VSTALL_DEF, gVCaut = VCAUT_DEF, gVMax = VMAX_DEF;
volatile bool gMiniMap = false;
volatile uint8_t gCrossStyle = CROSS_STYLE_DEF;   // attitude aircraft-reference symbol style
// IMU mounting trim (deg) + one-shot level-capture flag (set from the portal).
volatile float gPitchTrim = 0, gRollTrim = 0;
volatile bool  gLevelCapture = false;
volatile bool  gPendingReboot = false;   // "Exit to flight mode" web button -> reboot from loop()

// Shrink the Arduino loopTask stack from the 8192 default — loop() only polls the BOOT
// button + telemetry (measured peak ~2.4KB incl. setup's BLE init). Frees ~3.5KB internal
// SRAM for the AP + BLE + WiFi RID coexistence. Must be at global scope.
SET_LOOP_TASK_STACK_SIZE(4608);

// Heading from a fused (mag-referenced) quaternion — as the azimuth of the aircraft
// NOSE axis projected onto the world horizontal plane, NOT the quaternion's Euler yaw.
// Euler yaw flips by 180 whenever the sensor pitches through vertical, and a ROLL does
// exactly that when the nose lies along the sensor's Y axis (the default mounting):
// rolling wings-over at constant heading spun the compass 180. The projection is
// continuous through full rolls about the nose, and is EXACTLY Euler yaw whenever the
// sensor is level — so existing heading-offset calibrations are unaffected. The nose
// axis follows the same mounting knob the attitude uses (gOriSwap: Y default, X when
// swapped). Near nose-vertical the azimuth is genuinely undefined (every heading is
// "up"): hold the caller's previous value instead of emitting atan2 noise.
// Returns degrees (Euler-yaw-compatible); callers apply their sensor's SIGN + offset.
float headingFromQuat(float q0, float q1, float q2, float q3, float prevDeg) {
  float fx, fy;                                  // world-horizontal nose components
  if (gOriSwap) {                                // nose = sensor X (1st column of R)
    fx = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    fy = 2.0f * (q1 * q2 + q0 * q3);
  } else {                                       // nose = sensor Y (2nd column of R)
    // NOTE the argument roles: for a pure yaw psi this must return psi (matching the
    // old Euler-yaw formula, so ICM_HEADING_SIGN keeps its meaning). These two were
    // SWAPPED originally — atan2 returned 90-psi, so the heading MOVED THE WRONG WAY
    // (the constant hid inside gHeadingOffset; eyes-on caught the direction).
    fx =  q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3;
    fy = -2.0f * (q1 * q2 - q0 * q3);
  }
  if (fx * fx + fy * fy < 1e-4f) return prevDeg; // nose ~vertical: hold heading
  return atan2f(fy, fx) * 180.0f / (float)M_PI;
}

// Pure mounting-trim rotation (no capture): roll in the ux-uz plane, then pitch in the
// uy-uz plane. Shared by the attitude paths (via mountTrim) and the raw-accel slip-ball
// paths, so the ball and the horizon always live in the same trimmed frame.
void mountTrimRotate(float &ux, float &uy, float &uz) {
  if (gRollTrim == 0.0f && gPitchTrim == 0.0f) return;            // fast path: no trim
  float fr = gRollTrim * (float)M_PI / 180.0f, fp = gPitchTrim * (float)M_PI / 180.0f;
  float cr = cosf(fr), sr = sinf(fr);
  float nx = ux * cr - uz * sr, nz = ux * sr + uz * cr;          // cancel roll  (ux-uz plane)
  ux = nx; uz = nz;
  float cp = cosf(fp), sp = sinf(fp);
  float ny = uy * cp - uz * sp, nz2 = uy * sp + uz * cp;         // cancel pitch (uy-uz plane)
  uy = ny; uz = nz2;
}

// Apply the IMU mounting trim to the sensor up-vector (ux,uy,uz; uz ~ +1 when level),
// and, on a 'set level' request, capture the current tilt into the trims. Called from
// the IMU drivers' FUSED attitude paths (gravity/quaternion) before the orientation
// flips — never from the raw-accel handlers, which would capture a single noisy sample.
void mountTrim(float &ux, float &uy, float &uz) {
  if (gLevelCapture) {
    gLevelCapture = false;
    gRollTrim  = atan2f(ux, uz) * 180.0f / (float)M_PI;
    // Pitch is captured against the POST-roll-stage vertical sqrt(ux^2+uz^2): the apply
    // path rotates roll first (which maps uz -> that magnitude), so capturing against
    // the raw uz left a residual pitch error at combined roll+pitch mount tilts
    // (e.g. 35/35 deg mount -> ~5 deg of phantom pitch on a level airframe).
    gPitchTrim = atan2f(uy, sqrtf(ux * ux + uz * uz)) * 180.0f / (float)M_PI;
    Preferences p; p.begin("cfg", false);
    p.putFloat("ptrim", gPitchTrim); p.putFloat("rtrim", gRollTrim); p.end();
  }
  mountTrimRotate(ux, uy, uz);
}

// ----------------------------------------------------------------------------
//  Shared state + locking
// ----------------------------------------------------------------------------
state State;        // the single shared snapshot (guarded by bigLock)
state gLocal;       // the sensor task's private working copy

SemaphoreHandle_t bigLock = NULL;

void bigLock_lock()   { xSemaphoreTake(bigLock, portMAX_DELAY); }
void bigLock_unlock() { xSemaphoreGive(bigLock); }

void getState(state *out) {       // display tasks: read a consistent snapshot
  bigLock_lock();
  copy_state(out, &State);
  bigLock_unlock();
}

void setState(state *s) {         // sensor task: publish the latest readings
  bigLock_lock();
  copy_state(&State, s);
  bigLock_unlock();
}

// Frame-rate estimates (single writer each, read for telemetry — races benign)
float gPfdFps = 0;
float gNdFps  = 0;
volatile uint32_t gSensCount = 0;   // sensorTask loop count (-> sensor publish rate in telemetry)
volatile uint32_t gImuCount  = 0;   // fresh IMU attitude samples reaching the state (imu= in telemetry):
                                    // must stay comfortably above the display fps or frames repeat data
// Diagnostic timing (microseconds) for the PFD render vs blit
volatile unsigned long gPfdDrawUs = 0;
volatile unsigned long gPfdBlitUs = 0;
volatile unsigned long gNdDrawUs  = 0;
volatile unsigned long gNdBlitUs  = 0;

// ----------------------------------------------------------------------------
//  Dual-display pipeline (BOARD_A) — the NanoGFX architecture, per panel:
//
//    packed dual-mode canvas (rot 0)  ->  encodeFrame (RLE fused into drawing)
//      ->  PackFlush (send ONLY the rows that changed)
//        ->  split-polling SPI push (decode chunk n+1 while chunk n is on the wire)
//
//  Each ST7789 keeps its GRAM, so quiescent rows never touch the wire at all —
//  the ND already skips unchanged frames entirely, and the PFD now pays only for
//  the rows the horizon/tapes actually moved. The panels absorb the mounting via
//  MADCTL (canvas rot 0 by packed contract): the PFD's old canvas-rot2 + tft-rot1
//  image == canvas-rot0 + tft-rot3; the ND was already converted (tft rot 2).
//  Each panel owns its own SPI host, so the two flushes run fully in parallel.
// ----------------------------------------------------------------------------
#if !COMBINED_DISPLAY
static ST7789 gPfdTft;                       // SPI2_HOST (LCD_* pins)
#if ENABLE_NAV_DISPLAY && ND_HAS_PANEL
static ST7789 gNdTft;                        // SPI3_HOST (LCD2_* pins)
#endif

// Palette index -> two wire-order RGB565 pixels per packed byte (see
// prle_decode_lut32): word = swap16(pal[hi]) | swap16(pal[lo]) << 16, so the
// decoded stream is byte-ready for the panel. Rebuilt on portal palette edits.
static uint32_t gPair565[256];   // PFD: RGB565 wire pairs
static uint32_t gP3Nd[256];      // ND: RGB444 wire triplets (COLMOD 0x53 — 25% less
                                 // wire on the 40 MHz panel; 4 bits/channel is
                                 // lossless for a 15-color palette)
static void tftRebuildPalette() {
  uint16_t sw[16], p444[16];
  for (int i = 0; i < 16; i++) {
    uint16_t c = (i < NUM_COLORS) ? color_index[i] : 0;    // incl. the 0xF escape slot
    sw[i] = (uint16_t)((c >> 8) | (c << 8));               // wire order (big-endian)
    p444[i] = (uint16_t)((((c >> 12) & 0xF) << 8) |        // RGB565 -> R4G4B4
                         (((c >> 7) & 0xF) << 4) | ((c >> 1) & 0xF));
  }
  for (int b = 0; b < 256; b++) {
    gPair565[b] = (uint32_t)sw[b >> 4] | ((uint32_t)sw[b & 0x0F] << 16);
    uint16_t a4 = p444[b >> 4], b4 = p444[b & 0x0F];       // px0[11:4], px0[3:0]|px1[11:8], px1[7:0]
    gP3Nd[b] = (uint32_t)(a4 >> 4) | ((uint32_t)(((a4 & 0xF) << 4) | (b4 >> 8)) << 8) |
               ((uint32_t)(b4 & 0xFF) << 16);
  }
}

// Prefer internal SRAM (fast draw target), fall back to PSRAM only if internal is
// exhausted — so the display buffers live in SRAM on a normal boot but a marginal
// boot (e.g. a transient during radio bring-up) degrades to PSRAM instead of a
// null buffer / black screen. Never returns null unless PSRAM is also full.
static void *allocPref(size_t bytes) {
  void *p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (!p) p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return p;
}

// Decode + push rows [y0, y1] of an encoded frame to a panel: per chunk, decode
// PackRLE rows into one bounce half while the previous chunk rides the SPI DMA
// (split polling — see NanoGFX ST7789/RM690B0).
#define TFT_PUSH_LPC 12                      // lines per chunk (bounce = 2*LPC*rowBytes + 4)
// rowBytes: W*2 for RGB565, (W/2)*3 for RGB444 (rgb444=true decodes via prle_decode_p3;
// bounce halves need +4 pad bytes for its overlapping stores).
static void tftPushBand(ST7789 &tft, const uint8_t *comp, const uint16_t *lineLen,
                        size_t slot, int W, uint8_t *bounce, int y0, int y1, bool rgb444) {
  const size_t rowB = rgb444 ? (size_t)(W / 2) * 3 : (size_t)W * 2;
  const size_t halfB = (size_t)TFT_PUSH_LPC * rowB + 4;
  tft.setAddrWindow(0, (uint16_t)y0, (uint16_t)(W - 1), (uint16_t)y1);
  tft.ramBegin();
  bool inflight = false;
  int  bb = 0;
  for (int yb = y0; yb <= y1; yb += TFT_PUSH_LPC) {
    int lines = y1 + 1 - yb; if (lines > TFT_PUSH_LPC) lines = TFT_PUSH_LPC;
    uint8_t *dst = bounce + (size_t)bb * halfB;
    for (int j = 0; j < lines; j++) {
      const uint8_t *ln = comp + (size_t)(yb + j) * slot;
      bool ok = rgb444
        ? prle_decode_p3(ln, lineLen[yb + j], W, dst + (size_t)j * rowB, gP3Nd)
        : prle_decode_lut32(ln, lineLen[yb + j], W, (uint32_t *)(dst + (size_t)j * rowB), gPair565);
      if (!ok) memset(dst + (size_t)j * rowB, 0, rowB);
    }
    if (inflight) tft.ramWriteEnd();         // prev chunk finished under our decode
    tft.ramWriteStart(dst, (uint32_t)lines * rowB);
    inflight = true;
    bb ^= 1;
  }
  if (inflight) tft.ramWriteEnd();
  tft.ramEnd();
}
#endif // !COMBINED_DISPLAY

// ----------------------------------------------------------------------------
//  Tasks
// ----------------------------------------------------------------------------

// Polls every sensor and publishes the result. Fast sensors (IMU) are read
// every loop; the slower I2C devices are throttled to ~25 Hz.
void sensorTask(void *params) {
  unsigned long lastSlow = 0;
  for (;;) {
    unsigned long now = millis();
    // GPS / baro / airspeed at 25 Hz: these are EXPENSIVE reads (GPS UART parse, baro/airspeed
    // I2C) and slow-changing values, so 25 Hz keeps the alt/airspeed tapes visually smooth without
    // stealing core-0 time from the displays (bumping to 50 Hz cost the PFD ~5 fps). The fast-moving
    // sensor — the IMU attitude — streams far above the fps and is drained every loop below.
    if (now - lastSlow > 40) {
      updateGPS(&gLocal);
      updateBPS(&gLocal);
      updateASI(&gLocal);
      remoteid_fill(&gLocal);     // pull in Remote ID traffic (cheap; ages out stale targets)
      touchPoll(&gLocal);         // capacitive tap -> map zoom in/out (top/bottom half)
#if BATT_VIA_PMIC
      updateBatteryPMIC();        // BOARD_D: sample VBAT from the SY6970 PMIC (owns the I2C bus here)
#endif
      lastSlow = now;
    }
    updateIMU(&gLocal);            // IMU as fast as it streams (FIFO drained each loop)
#if BOARD_D && BENCH_MOTION
    { void benchMotion(state *); benchMotion(&gLocal); }   // bench: fake all-moving data
#endif
    flightLogTick(&gLocal);        // 10 Hz flight-log sample (self-throttled)
    setState(&gLocal);
    gSensCount++;                  // publish-rate counter (telemetry)
    // ~200 Hz loop (was ~575): the IMU FIFO is still fully drained each pass (no lag) and 200 Hz
    // is ~13x the display rate, so attitude stays smooth — but core0 is preempted far less, which
    // gives the ND map draw more contiguous time. (vTaskDelay(1)=575Hz cost the render fps.)
    vTaskDelay(3);
  }
}

#if !COMBINED_DISPLAY   // dual-display PFD + ND tasks (combined build: combinedTask)
// Primary Flight Display: artificial horizon, speed/alt tapes, VSI, G, etc.
// Single packed dual-mode canvas; the frame is draw -> encode -> dirty-band push
// (PackFlush + split-polling SPI): the panel's GRAM persists, so only rows the
// instruments actually changed cost wire time.
static PackFlush gPfdFlush;
static volatile bool gNdPalDirty = false;    // pfdTask rebuilt the LUT -> ND must redraw

void pfdTask(void *params) {
  state snap;
  init_state(&snap);

  static MyCanvas8 canvas(SCREEN1_WIDTH, SCREEN1_HEIGHT, false);
  canvas.packed4 = true;
  canvas.dualMode = true;
  canvas.useBuffer((uint8_t *)allocPref(MyCanvas8::bufBytes(SCREEN1_WIDTH, SCREEN1_HEIGHT, true)));
  const size_t SLOT = canvas.lineSlotBytes();

  // The pitch-ladder texture is expensive to build, so generate it once and
  // sample it every frame inside drawHorizonDisplay(). Route it to PSRAM (as BOARD_C/D
  // do) — it's a read-only source texture, not a display canvas, and keeping it out of
  // internal SRAM is what leaves room for the WiFi AP + both RID radios to init on
  // BOARD_A (internal is shared and tight once the display canvas is in SRAM).
  heap_caps_malloc_extmem_enable(8 * 1024);
  GFXcanvas8 inc_map = generate_inc_map(0.6 * canvas.height(), lyt::txtScale(canvas.width()));
  heap_caps_malloc_extmem_enable(256 * 1024);

  // comp (the encoded frame, NOT a canvas) -> PSRAM: it's read sequentially by the
  // decode, so it gains nothing from internal SRAM and must not compete with the
  // CANVAS + the three radios for it. The canvas (the random-access draw target)
  // is what stays in SRAM.
  static uint8_t  *comp   = (uint8_t *)heap_caps_malloc((size_t)SCREEN1_HEIGHT * canvas.lineSlotBytes(),
                                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  static uint16_t *lens   = (uint16_t *)heap_caps_malloc(SCREEN1_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  static uint32_t *hash   = (uint32_t *)heap_caps_malloc(SCREEN1_HEIGHT * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
  static uint8_t  *bounce = (uint8_t *)heap_caps_malloc((size_t)2 * (TFT_PUSH_LPC * SCREEN1_WIDTH * 2 + 4),
                                                        MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  gPfdFlush.beginHashed((uint32_t *)heap_caps_malloc(SCREEN1_HEIGHT * sizeof(uint32_t), MALLOC_CAP_INTERNAL),
                        (uint16_t *)heap_caps_malloc(SCREEN1_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL),
                        SCREEN1_HEIGHT);
  USBSerial.printf("[PFD] canvas=%p(%s) comp=%p bounce=%p | iram=%u\n",
                   canvas.rawBuffer(), esp_ptr_internal(canvas.rawBuffer()) ? "SRAM" : "PSRAM", comp, bounce,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

  tftRebuildPalette();
  gPfdTft.begin(SPI2_HOST, ST7789::Pins{ LCD_DC, LCD_CS, LCD_SCK, LCD_MOSI, LCD_RST, LCD_BL },
                LCD_SPI_SPEED, (uint32_t)TFT_PUSH_LPC * SCREEN1_WIDTH * 2 * 16 + 8);
  // Panel absorbs the mounting: canvas rot0 + tft rot3 == the old canvas rot2 +
  // tft rot1 image. 240x280-in-240x320 GRAM: landscape rotations anchor at (20, 0).
  gPfdTft.setRotation(PFD_TFT_ROTATION, PFD_TFT_OFFX, PFD_TFT_OFFY);

  unsigned long prevTime = millis();
  for (;;) {
    if (gPaletteDirty) {                     // portal palette edit: recolor EVERYTHING
      gPaletteDirty = false;
      tftRebuildPalette();                   // (palette applies at decode now)
      gPfdFlush.invalidate();
      gNdPalDirty = true;
    }
    getState(&snap);
    unsigned long _t0 = micros();
    drawHorizonDisplay(&canvas, &inc_map, &snap, true);
    canvas.encodeFrame(comp, lens, SLOT, 0, SCREEN1_HEIGHT, hash);
    gPfdDrawUs = micros() - _t0;
    gPfdFlush.flushHashed(lens, hash, /*gap*/ 8, [&](int y0, int y1) {
      tftPushBand(gPfdTft, comp, lens, SLOT, SCREEN1_WIDTH, bounce, y0, y1, /*rgb444*/ false);
    });
    gPfdBlitUs = micros() - _t0 - gPfdDrawUs;   // telemetry "blit=": the flush

    unsigned long now = millis();
    unsigned long dt  = now - prevTime;
    prevTime = now;
    if (dt > 0) gPfdFps = 0.9f * gPfdFps + 0.1f * (1000.0f / dt);

    vTaskDelay(1);   // brief yield (loopTask telemetry / idle watchdog)
  }
}

#if ENABLE_NAV_DISPLAY
// Navigation Display: rotating compass card / HSI over the moving map. Same
// pipeline as the PFD on its own SPI host; the ND additionally SKIPS entire
// frames whose inputs hash unchanged (ndFrameChanged), and PackFlush trims the
// redraws it does make down to the rows that differ.
static PackFlush gNdFlush;

void ndTask(void *params) {
  state snap;
  init_state(&snap);

  static MyCanvas8 nd(SCREEN2_WIDTH, SCREEN2_HEIGHT, false);
  nd.packed4 = true;
  nd.dualMode = true;
  // ND (map/compass) canvas -> PSRAM. It ALLOCATES fine in SRAM (both canvases fit
  // with ~80 KB to spare), but running it there reliably tripped the Interrupt WDT on
  // core 0 — the ND draw+encode+push loop, sped up by the SRAM canvas, starves the
  // core's ISR budget. PSRAM keeps it stable; the ND is the slower free-running map
  // anyway, so it costs nothing perceptible. The PFD canvas (the fast path) stays SRAM.
  nd.useBuffer((uint8_t *)heap_caps_malloc(
      MyCanvas8::bufBytes(SCREEN2_WIDTH, SCREEN2_HEIGHT, true), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  const size_t SLOT = nd.lineSlotBytes();

  // comp (encoded frame, not a canvas) -> PSRAM: sequential access, must not compete
  // with the canvas + radios for internal SRAM.
  static uint8_t  *comp = (uint8_t *)heap_caps_malloc((size_t)SCREEN2_HEIGHT * SLOT,
                                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  static uint16_t *lens = (uint16_t *)heap_caps_malloc(SCREEN2_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL);
  static uint32_t *hash = (uint32_t *)heap_caps_malloc(SCREEN2_HEIGHT * sizeof(uint32_t), MALLOC_CAP_INTERNAL);
#if ND_HAS_PANEL
  // The ND runs RGB444 (COLMOD 0x53): 3 wire bytes per 2 px = 25% less time on the
  // 40 MHz jumper-limited panel, lossless for the 15-color palette.
  static uint8_t  *bounce = (uint8_t *)heap_caps_malloc((size_t)2 * (TFT_PUSH_LPC * (SCREEN2_WIDTH / 2) * 3 + 4),
                                                        MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
  gNdFlush.beginHashed((uint32_t *)heap_caps_malloc(SCREEN2_HEIGHT * sizeof(uint32_t), MALLOC_CAP_INTERNAL),
                       (uint16_t *)heap_caps_malloc(SCREEN2_HEIGHT * sizeof(uint16_t), MALLOC_CAP_INTERNAL),
                       SCREEN2_HEIGHT);
  USBSerial.printf("[ND] canvas=%p(%s) | iram=%u\n", nd.rawBuffer(),
                   esp_ptr_internal(nd.rawBuffer()) ? "SRAM" : "PSRAM",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  gNdTft.begin(SPI3_HOST, ST7789::Pins{ LCD2_DC, LCD2_CS, LCD2_SCK, LCD2_MOSI, LCD2_RST, LCD2_BL },
               LCD2_SPI_SPEED, (uint32_t)TFT_PUSH_LPC * SCREEN2_WIDTH * 2 * 16 + 8,
               /*ips*/ true, /*colmod RGB444*/ 0x53);
  gNdTft.setRotation(ND_TFT_ROTATION, ND_TFT_OFFX, ND_TFT_OFFY);
#endif

  unsigned long prevTime = millis();
  for (;;) {
    getState(&snap);
    // Skip the whole draw + push when the ND's inputs hash unchanged (the shared
    // ndFrameChanged, which also quantizes the snapshot heading so drawn == keyed).
    // The ST7789 keeps its GRAM, so a skipped frame leaves the identical image.
    // The palette now applies at DECODE, so an edit needs one redraw + full push.
    bool changed = ndFrameChanged(&snap);
    if (gNdPalDirty) { gNdPalDirty = false; gNdFlush.invalidate(); changed = true; }
    if (!changed) { vTaskDelay(2); continue; }
    unsigned long t0 = micros();
    drawNavigationDisplay(&nd, &snap);
    nd.encodeFrame(comp, lens, SLOT, 0, SCREEN2_HEIGHT, hash);
    gNdDrawUs = micros() - t0;
#if ND_HAS_PANEL
    unsigned long t1 = micros();
    gNdFlush.flushHashed(lens, hash, /*gap*/ 8, [&](int y0, int y1) {
      tftPushBand(gNdTft, comp, lens, SLOT, SCREEN2_WIDTH, bounce, y0, y1, /*rgb444*/ true);
    });
    gNdBlitUs = micros() - t1;
#endif

    unsigned long now = millis();
    unsigned long dt  = now - prevTime;
    prevTime = now;
    if (dt > 0) gNdFps = 0.9f * gNdFps + 0.1f * (1000.0f / dt);

    vTaskDelay(1);
  }
}
#endif
#endif // !COMBINED_DISPLAY (pfd + nd tasks)

// ----------------------------------------------------------------------------
//  Setup / loop
// ----------------------------------------------------------------------------
#if COMBINED_DISPLAY
void combinedDisplayInit();
void combinedTask(void *params);
#endif
void setup(void) {
#if ENABLE_POWER_MGMT
  pinMode(SYS_EN, OUTPUT);
  digitalWrite(SYS_EN, HIGH);     // latch system power on
  pinMode(SYS_OUT, INPUT);
#endif

#if !COMBINED_DISPLAY
  pinMode(LCD_BL, OUTPUT);
  digitalWrite(LCD_BL, HIGH);
#if ENABLE_NAV_DISPLAY && (LCD2_BL >= 0)
  pinMode(LCD2_BL, OUTPUT);
  digitalWrite(LCD2_BL, HIGH);
#endif
#endif // !COMBINED_DISPLAY (the combined build PWMs the backlight in combinedDisplayInit)

  USBSerial.begin(115200);
  delay(500);

  // The blit task saturates core 0 (the higher-priority sensor task still
  // preempts it), so the core-0 idle task barely runs and would trip the Task
  // Watchdog. Tear the TWDT down entirely rather than leave it half-disabled
  // (which spams "task_wdt: task not found" from the idle hook). The interrupt
  // watchdog still catches genuine ISR hangs.
  disableLoopWDT();        // unsubscribe the Arduino loopTask first
  esp_task_wdt_deinit();   // then tear down the TWDT (it unsubscribes the idles)

  // 8 MB octal PSRAM is enabled, but PSRAM is slower than internal SRAM. By
  // default Arduino sends allocations >16 KB to PSRAM; raise that limit so the
  // speed-critical PFD buffers (two 67 KB canvases + the 83 KB pitch-ladder
  // texture, which is sampled per-pixel) stay in fast internal SRAM. Second-
  // display (ND) buffers are placed in PSRAM explicitly where they're created.
  heap_caps_malloc_extmem_enable(256 * 1024);

  Wire.begin(IIC_SDA, IIC_SCL);   // explicit I2C pins for this board
  Wire.setClock(I2C_CLOCK_HZ);

  pinMode(0, INPUT_PULLUP);        // IO0 (BOOT button) — adjusts the altimeter setting
  baroPrefs.begin("baro", false);  // recall the saved altimeter setting (default 29.92)
  gBaroInHg = baroPrefs.getFloat("inHg", 29.92f);
  if (gBaroInHg < BARO_MIN_INHG || gBaroInHg > BARO_MAX_INHG) gBaroInHg = 29.92f;

  mapZoomInit();                  // set the boot map zoom level (range/tier)
  webConfigLoadSettings();        // apply saved IMU orientation + default map zoom (NVS)
  flightLogInit();                // alloc the 30-min flight-log ring (PSRAM) + reload from flash
  fplanLoad();                    // reload the saved flight plan (waypoints) from flash

  init_state(&State);
  init_state(&gLocal);

  initIMU(&gLocal);
  initASI(&gLocal);
  initGPS(&gLocal);
  initBPS(&gLocal);
  copy_state(&State, &gLocal);

  bigLock = xSemaphoreCreateMutex();

#if ENABLE_NAV_DISPLAY
  // One-shot, contention-free benchmark: how long does an ND frame take to draw
  // in PSRAM vs internal SRAM? (Runs before the tasks start, so it's clean.)
  {
    const size_t ndsz = MyCanvas8::bufBytes(SCREEN2_WIDTH, SCREEN2_HEIGHT, true);
    for (int pass = 0; pass < 2; pass++) {
      uint32_t cap = (pass == 0) ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                                 : (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
      uint8_t *b = (uint8_t *)heap_caps_malloc(ndsz, cap);
      if (!b) { USBSerial.printf("ND bench %s: alloc failed\n", pass ? "internal" : "PSRAM"); continue; }
      MyCanvas8 nd(SCREEN2_WIDTH, SCREEN2_HEIGHT, false);
      nd.packed4 = true; nd.dualMode = true;
      nd.useBuffer(b);
      unsigned long t0 = micros();
      for (int i = 0; i < 8; i++) drawNavigationDisplay(&nd, &gLocal);
      unsigned long us = (micros() - t0) / 8;
      USBSerial.printf("ND draw bench (%-8s): %lu us/frame (%.0f fps draw-only)\n",
                       pass ? "internal" : "PSRAM", us, 1e6 / (double)us);
      heap_caps_free(b);
    }
  }
#endif

#if COMBINED_DISPLAY && !PIPE_BENCH
  combinedDisplayInit();   // bring up the RGB panel before the tasks start (so the
                           // ST7701/expander I2C traffic can't race the sensor task)
#endif

  touchInit();             // GT911/CST226 reset + start (AFTER the expander is up; no-op on BOARD_A)

  xTaskCreatePinnedToCore(sensorTask, "sensors", STACK_SENSORS, NULL, PRIO_SENSORS, NULL, CORE_SENSORS);
#if PIPE_BENCH
  void pipeBenchInit();
  pipeBenchInit();         // BOARD_A/C pipeline bench on this hardware (PipeBench.ino);
                           // the AMOLED pipeline is NOT started — panel stays dark
#elif COMBINED_DISPLAY
  xTaskCreatePinnedToCore(combinedTask, "combined", STACK_PFD, NULL, PRIO_PFD, NULL, CORE_PFD);
#else
  xTaskCreatePinnedToCore(pfdTask,    "pfd",     STACK_PFD,     NULL, PRIO_PFD,     NULL, CORE_PFD);
#if ENABLE_NAV_DISPLAY
  xTaskCreatePinnedToCore(ndTask,     "nd",      STACK_ND,      NULL, PRIO_ND,      NULL, CORE_ND);
#endif
#endif

  // Start Remote ID LAST, AFTER the render/sensor tasks have grabbed their stacks
  // from contiguous internal SRAM. The BLE controller's ~70 KB of internal allocs
  // otherwise fragments the heap so the (later) task stacks can't fit — even with
  // the PFD canvas internal. The delay lets combinedTask spin up its ndDrawTask
  // (created on first run) before the radios carve up what's left.
  delay(150);
#if ALWAYS_ON_MODE
  // ONE always-on mode: WiFi AP + settings portal + BLE RID + WiFi RID + the glass display,
  // all up together. The 4-bit canvas + right-sized stacks + streamed /flog leave the headroom
  // that the old all-8-bit single-mode-per-boot scheme lacked (it boot-looped at ~10KB free).
  webConfigBegin();
  remoteid_begin_ap();   // AP-shared-radio path: BLE RID + WiFi RID per the runtime toggles
#else
  // Legacy: WiFi AP and BLE can't both fit with the 8-bit canvas, so run one per boot.
  // Hold BOOT ~3 s to switch (handled in loop()).
  if (webConfigApMode()) { webConfigBegin();   // config mode: WiFi AP + captive settings portal
                           remoteid_begin_ap(); }  // + RID on the AP's radio (BLE / WiFi per toggles)
  else                     remoteid_begin();   // flight mode: FAA Remote ID (BLE / WiFi per toggles)
#endif
}

// loop() runs in the Arduino loopTask (core 1, low priority). It only handles
// the soft power button and optional debug telemetry — the displays and sensors
// are driven by their own tasks above.
void loop() {
  if (gPendingReboot) {            // "Exit to flight mode" pressed on the config page
    flightLogSave();               // persist the flight log before the reboot
    delay(150);
    ESP.restart();
  }
#if ENABLE_POWER_MGMT
  // Soft power button: long-press latches SYS_EN low to power down.
  // TODO(board A): enable once SYS_EN/SYS_OUT pins are wired and set in config.h.
  static bool          pressed   = false;
  static unsigned long pressTime = 0;

  if (!digitalRead(SYS_OUT)) {                 // button held (active low)
    if (!pressed) { pressed = true; pressTime = millis(); }
    else if (millis() - pressTime > PWR_OFF_HOLD_MS) digitalWrite(SYS_EN, LOW);
  } else {
    pressed = false;
  }
#endif

  // IO0 (BOOT button): tap = +0.01 inHg on the altimeter setting; hold (>450 ms) =
  // continuous. One button, so it only counts up and wraps 31.00 -> 28.00.
  {
    static bool bprev = false, bdirty = false, bmodeToggled = false;
    static uint32_t bpress = 0, brepeat = 0, bsaveT = 0;
    bool bdown = (digitalRead(0) == LOW);
    uint32_t bnow = millis();
    bool tap = bdown && !bprev;
    bool rep = bdown && bprev && (bnow - bpress > 450) && (bnow - brepeat > 90);
    if (tap) bpress = bnow;
#if !ALWAYS_ON_MODE
    // BOOT held >=3 s -> switch between config (WiFi AP) and flight (BLE Remote ID) mode and
    // reboot (the two radios can't coexist; see WebConfig.ino). GPIO0 read at RUNTIME is safe —
    // only HOLDING it across a reset/power-on would enter the ROM bootloader.
    // (Disabled in ALWAYS_ON_MODE: there is only one mode — AP + BLE + WiFi RID + display.)
    if (bdown && !bmodeToggled && (bnow - bpress) >= 3000) {
      bmodeToggled = true;
      flightLogSave();            // persist the flight log so it survives the reboot
      webConfigToggleApMode();
      delay(40);                  // let the NVS write flush
      ESP.restart();
    }
    if (!bdown) bmodeToggled = false;
#else
    (void)bmodeToggled;
#endif
    if (tap || rep) {
      brepeat = bnow;
      gBaroInHg = roundf((gBaroInHg + 0.01f) * 100.0f) / 100.0f;
      if (gBaroInHg > BARO_MAX_INHG + 0.005f) gBaroInHg = BARO_MIN_INHG;
      bdirty = true; bsaveT = bnow;
    }
    if (bdirty && bnow - bsaveT > 1500) {        // persist once the user settles (coalesces a scroll into one write)
      baroPrefs.putFloat("inHg", gBaroInHg);
      bdirty = false;
    }
    bprev = bdown;
  }

#if DEBUG_SERIAL
  static bool s_stackReported = false;
  if (!s_stackReported && millis() > 9000) {     // one-shot: internal-heap headroom (non-allocating)
    s_stackReported = true;
    USBSerial.printf("=== HEADROOM iram_free=%u largest_block=%u ===\n",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  }
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > DEBUG_PRINT_MS) {
    lastPrint = millis();
#if ENABLE_POWER_MGMT
    USBSerial.printf("pfd_fps=%.1f nd_fps=%.1f vbat=%.2f\n",
                     gPfdFps, gNdFps, readBatteryVoltage());
#else
    int isrc = imuSource();
    const char *src = isrc == 1 ? "BNO" : isrc == 2 ? "QMI" : isrc == 3 ? "ICM" : "--";
    static uint32_t lastSensCount = 0, lastImuCount = 0; static unsigned long lastSensT = 0;
    unsigned long sdt = millis() - lastSensT;
    int sensHz = sdt ? (int)((gSensCount - lastSensCount) * 1000UL / sdt) : 0;
    int imuHz  = sdt ? (int)((gImuCount  - lastImuCount)  * 1000UL / sdt) : 0;
    lastSensCount = gSensCount; lastImuCount = gImuCount; lastSensT = millis();
    USBSerial.printf("pfd_fps=%.1f nd_fps=%.1f sens=%dHz imu=%dHz draw=%luus blit=%luus nd_draw=%luus nd_blit=%luus iram=%u psram=%u/%u IMU=%d(%s) BPS=%d ASI=%d(%.1fmph) GPS=%d uasi=%d q9acc=%d\n",
                     gPfdFps, gNdFps, sensHz, imuHz, gPfdDrawUs, gPfdBlitUs, gNdDrawUs, gNdBlitUs,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)ESP.getFreePsram(), (unsigned)ESP.getPsramSize(),
                     gLocal.IMU, src, gLocal.BPS, gLocal.ASI, gLocal.air_speed, gLocal.GPS, (int)gUnitAsi, gIcmQ9Acc);
#endif
  }
#endif

  vTaskDelay(20);
}
