// ============================================================================
//  WebConfig.ino — always-on WiFi access point + captive-portal settings page.
//
//  NanoPFD broadcasts a WiFi AP ("NanoPFD") at all times, alongside the display and
//  both Remote ID receivers. Join it from a phone and a captive portal pops the page:
//  two primary tabs (Log / Flight Plan) plus a Settings dropdown (Attitude / Display /
//  Nav / Air / Tune / WiFi) — IMU orientation + mount trim, heading offset, the color
//  palette, map zoom, pressure, units + V-speeds, smoothing, AP password, RID toggles.
//  Most changes apply LIVE on the panel; SAVE TO FLASH persists them.
//
//  The page is one self-contained document (source: webpage/cfg_page.html), stored
//  pre-gzipped in flash and served with Content-Encoding: gzip (no filesystem); the
//  JSON API is hand-built (no JSON library) to keep flash + RAM tiny.
// ============================================================================
#include <WiFi.h>          // IPAddress + the WebServer/DNSServer Arduino glue
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include "esp_wifi.h"      // raw WiFi driver — lean buffer config (Arduino softAP is too heavy)
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi_default.h"   // esp_netif_create_default_wifi_ap()
#include "esp_coexist.h"        // esp_coex_preference_set — favour WiFi when BLE RID shares the radio
#include "nvs_flash.h"
#include "config.h"       // ORI_*_DEF, BARO_*, CORE_SENSORS, gBaroInHg, gOri* externs
#include "map_zoom.h"     // mapZoomSet / mapZoomIdx / mapZoomCount / mapZoomRangeM

// Runtime IMU orientation (shared by both IMUs; declared extern in config.h). These
// power-on defaults are overwritten by webConfigLoadSettings() from NVS.
volatile uint8_t gOriFlipV = ORI_FLIP_VERTICAL_DEF;
volatile uint8_t gOriFlipR = ORI_FLIP_ROLL_DEF;
volatile uint8_t gOriFlipP = ORI_FLIP_PITCH_DEF;
volatile uint8_t gOriSwap  = ORI_SWAP_ROLL_PITCH_DEF;

extern uint16_t color_index[];   // live RGB565 palette (defined in InstrumentPanel.ino)

// RGB565 <-> "#rrggbb" for the web color pickers (expand/quantize the 5/6/5 channels).
static void rgb565ToHex(uint16_t c, char out[8]) {
  uint8_t r = (uint8_t)(((c >> 11) & 0x1F) * 255 / 31);
  uint8_t g = (uint8_t)(((c >> 5)  & 0x3F) * 255 / 63);
  uint8_t b = (uint8_t)(( c        & 0x1F) * 255 / 31);
  snprintf(out, 8, "#%02x%02x%02x", r, g, b);
}
static uint16_t hexToRgb565(const String &s) {
  int i = (s.length() && s[0] == '#') ? 1 : 0;
  long v = strtol(s.c_str() + i, nullptr, 16);
  uint8_t r = (v >> 16) & 0xFF, g = (v >> 8) & 0xFF, b = v & 0xFF;
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

#define AP_SSID         "NanoPFD"
#define AP_PASS_DEFAULT "NanoPFD"     // < 8 chars -> WPA2 minimum not met -> open AP (see below)

static WebServer  cfgServer(80);
static DNSServer  cfgDns;

static String cfgGetPass() {
  Preferences p; p.begin("cfg", true);
  String s = p.getString("appass", AP_PASS_DEFAULT);
  p.end();
  return s;
}

// Load all persisted settings into the live globals. Called at EVERY boot (flight or
// config), so the saved orientation / zoom apply in normal use too.
void webConfigLoadSettings() {
  Preferences p; p.begin("cfg", true);
  gOriFlipV = p.getUChar("oriV", ORI_FLIP_VERTICAL_DEF) ? 1 : 0;
  gOriFlipR = p.getUChar("oriR", ORI_FLIP_ROLL_DEF) ? 1 : 0;
  gOriFlipP = p.getUChar("oriP", ORI_FLIP_PITCH_DEF) ? 1 : 0;
  gOriSwap  = p.getUChar("oriS", ORI_SWAP_ROLL_PITCH_DEF) ? 1 : 0;
  gRidBle   = p.getUChar("ridble",  RID_USE_BLE)  ? 1 : 0;   // RID enables (applied at boot)
  gRidWifi  = p.getUChar("ridwifi", RID_USE_WIFI) ? 1 : 0;
  gHeadingOffset = p.getFloat("hdg", HEADING_OFFSET_DEF);
  gPitchTrim = p.getFloat("ptrim", 0);  gRollTrim = p.getFloat("rtrim", 0);   // IMU mount trim
  gAlphaAtt  = p.getFloat("aatt", gAlphaAtt);  gAlphaG   = p.getFloat("ag",   gAlphaG);
  gAlphaAlt  = p.getFloat("aalt", gAlphaAlt);  gAlphaVs  = p.getFloat("avs",  gAlphaVs);
  gAlphaAsi  = p.getFloat("aasi", gAlphaAsi);
  gVsiFs     = p.getFloat("vsifs", gVsiFs);    gGmeterFs = p.getFloat("gmfs", gGmeterFs);
  gUnitAsi   = p.getUChar("uasi", gUnitAsi);   gUnitGs   = p.getUChar("ugs", gUnitGs);   gUnitAlt = p.getUChar("ualt", gUnitAlt);
  gCrossStyle = p.getUChar("cross", CROSS_STYLE_DEF);
  gV1        = p.getFloat("v1", gV1);   gVr = p.getFloat("vr", gVr);   gVStall = p.getFloat("vst", gVStall);
  gVCaut     = p.getFloat("vcaut", gVCaut);   gVMax = p.getFloat("vmx", gVMax);
  if (p.getUChar("sver", 0) < 1) {   // one-time migration: push the new knots + V-speed defaults
    gUnitAsi = UNIT_ASI_DEF; gUnitGs = UNIT_GS_DEF;
    gV1 = V1_DEF; gVr = VR_DEF; gVStall = VSTALL_DEF; gVCaut = VCAUT_DEF; gVMax = VMAX_DEF;
  }
  gMiniMap = p.getBool("minimap", gMiniMap);   // must precede the mapZoomSet(zoom) below
  int zoom  = p.getInt("zoom", -1);
  if (p.getBytesLength("pal") == NUM_COLORS * sizeof(uint16_t)) {   // restore a saved palette
    p.getBytes("pal", (void *)color_index, NUM_COLORS * sizeof(uint16_t));
    gPaletteDirty = true;                                          // AMOLED rebuilds its LUT next frame
  }
  p.end();
  if (zoom >= 0) {                     // gBaroInHg is restored separately (baroPrefs)
    // Never RESTORE into a field-mode level: the frozen field point isn't persisted,
    // so a saved deep-zoom index would boot as a near-empty real chart at 125-1250 m.
    while (zoom < mapZoomCount() - 1 && mapZoomRangeM(zoom) < FIELD_THRESH_M) zoom++;
    mapZoomSet(zoom);
  }
}

// ---- the settings page (dark EFIS theme, matches the display palette) -------
// The page SOURCE lives in webpage/cfg_page.html (edit it there). build.sh runs
// tools/webpage/gzip_page.py to regenerate the pre-gzipped PROGMEM array below —
// served with Content-Encoding: gzip, it is ~1/3 the transfer size over the lean
// SoftAP and ~21 KB less flash than the old uncompressed string. Every control
// LIVE-applies on change; SAVE persists all (the AP password + RID toggles are
// save-only and take effect at the next boot).
#include "webpage/cfg_page_gz.h"

static void cfgHandleRoot() {
  // Served pre-gzipped unconditionally: every real client (phone browsers AND the
  // iOS/Android captive-portal mini-browsers) sends Accept-Encoding: gzip. A bare
  // `curl` needs --compressed.
  cfgServer.sendHeader("Content-Encoding", "gzip");
  cfgServer.send_P(200, "text/html", (PGM_P)CFG_PAGE_GZ, CFG_PAGE_GZ_LEN);
}

static void cfgHandleApiGet() {
  String j = "{";
  j += "\"oriV\":" + String(gOriFlipV) + ",\"oriR\":" + String(gOriFlipR) +
       ",\"oriP\":" + String(gOriFlipP) + ",\"oriS\":" + String(gOriSwap) + ",";
  j += "\"zoom\":" + String(mapZoomIdx()) + ",";
  j += "\"baro\":" + String(gBaroInHg, 2) + ",";
  j += "\"hdg\":" + String((int)lroundf(gHeadingOffset)) + ",";
  j += "\"ridble\":" + String((int)gRidBle) + ",\"ridwifi\":" + String((int)gRidWifi) + ",";
  j += "\"ptrim\":" + String(gPitchTrim, 1) + ",\"rtrim\":" + String(gRollTrim, 1) + ",";
  j += "\"aatt\":" + String(gAlphaAtt, 3) + ",\"ag\":" + String(gAlphaG, 3) + ",\"aalt\":" + String(gAlphaAlt, 3) +
       ",\"avs\":" + String(gAlphaVs, 3) + ",\"aasi\":" + String(gAlphaAsi, 3) + ",";
  j += "\"vsifs\":" + String(gVsiFs, 1) + ",\"gmfs\":" + String(gGmeterFs, 1) + ",";
  j += "\"uasi\":" + String((int)gUnitAsi) + ",\"ugs\":" + String((int)gUnitGs) + ",\"ualt\":" + String((int)gUnitAlt) + ",";
  j += "\"v1\":" + String(gV1, 0) + ",\"vr\":" + String(gVr, 0) + ",\"vst\":" + String(gVStall, 0) +
       ",\"vcaut\":" + String(gVCaut, 0) + ",\"vmx\":" + String(gVMax, 0) + ",";
  j += "\"minimap\":" + String(gMiniMap ? 1 : 0) + ",";
  j += "\"cross\":" + String((int)gCrossStyle) + ",";
  j += "\"pal\":[";
  for (int i = 0; i < NUM_COLORS; i++) {
    char hx[8]; rgb565ToHex(color_index[i], hx);
    j += "\""; j += hx; j += "\"";
    if (i + 1 < NUM_COLORS) j += ",";
  }
  j += "],";
  j += "\"pass\":\"";
  jsonEsc(j, cfgGetPass().c_str());   // a quote/backslash in the password bricked the portal
  j += "\",\"zooms\":[";
  for (int i = 0; i < mapZoomCount(); i++) {
    int r = mapZoomRangeM(i);
    char b[20];
    if (r >= 1852) snprintf(b, sizeof b, "\"%d NM\"", (int)lroundf(r / 1852.0f));
    else           snprintf(b, sizeof b, "\"%d m\"", r);
    j += b; if (i + 1 < mapZoomCount()) j += ",";
  }
  j += "]}";
  cfgServer.send(200, "application/json", j);
}

static void cfgHandleApiSet() {
  if (cfgServer.hasArg("exit")) {            // "Reboot" button -> save log + restart (back into always-on)
#if !ALWAYS_ON_MODE
    webConfigSetFlightMode();                // legacy: exit to flight (no AP)
#endif
    cfgServer.send(200, "text/plain", "ok");
    gPendingReboot = true;                   // loop() saves the log + reboots
    return;
  }
  if (cfgServer.hasArg("oriV")) gOriFlipV = cfgServer.arg("oriV").toInt() ? 1 : 0;
  if (cfgServer.hasArg("oriR")) gOriFlipR = cfgServer.arg("oriR").toInt() ? 1 : 0;
  if (cfgServer.hasArg("oriP")) gOriFlipP = cfgServer.arg("oriP").toInt() ? 1 : 0;
  if (cfgServer.hasArg("oriS")) gOriSwap  = cfgServer.arg("oriS").toInt() ? 1 : 0;
  if (cfgServer.hasArg("zoom")) mapZoomSet(cfgServer.arg("zoom").toInt());
  if (cfgServer.hasArg("baro")) {
    float b = cfgServer.arg("baro").toFloat();
    if (b >= BARO_MIN_INHG && b <= BARO_MAX_INHG) {
      gBaroInHg = b;
      Preferences bp; bp.begin("baro", false); bp.putFloat("inHg", b); bp.end();
    }
  }
  if (cfgServer.hasArg("hdg")) {
    float h = cfgServer.arg("hdg").toFloat();
    while (h < 0)       h += 360.0f;
    while (h >= 360.0f) h -= 360.0f;
    gHeadingOffset = h;
  }
  if (cfgServer.hasArg("ridble"))  gRidBle  = cfgServer.arg("ridble").toInt() ? 1 : 0;   // applied next boot
  if (cfgServer.hasArg("ridwifi")) gRidWifi = cfgServer.arg("ridwifi").toInt() ? 1 : 0;
  if (cfgServer.hasArg("level"))   gLevelCapture = true;                                 // capture mount level
  if (cfgServer.hasArg("ptrim"))   gPitchTrim = cfgServer.arg("ptrim").toFloat();
  if (cfgServer.hasArg("rtrim"))   gRollTrim  = cfgServer.arg("rtrim").toFloat();
  if (cfgServer.hasArg("aatt")) gAlphaAtt = constrain(cfgServer.arg("aatt").toFloat(), 0.01f, 1.0f);
  if (cfgServer.hasArg("ag"))   gAlphaG   = constrain(cfgServer.arg("ag").toFloat(),   0.01f, 1.0f);
  if (cfgServer.hasArg("aalt")) gAlphaAlt = constrain(cfgServer.arg("aalt").toFloat(), 0.01f, 1.0f);
  if (cfgServer.hasArg("avs"))  gAlphaVs  = constrain(cfgServer.arg("avs").toFloat(),  0.01f, 1.0f);
  if (cfgServer.hasArg("aasi")) gAlphaAsi = constrain(cfgServer.arg("aasi").toFloat(), 0.01f, 1.0f);
  if (cfgServer.hasArg("vsifs")) gVsiFs   = constrain(cfgServer.arg("vsifs").toFloat(), 1.0f, 200.0f);
  if (cfgServer.hasArg("gmfs"))  gGmeterFs= constrain(cfgServer.arg("gmfs").toFloat(),  1.0f, 20.0f);
  if (cfgServer.hasArg("uasi")) {
    // V-speeds are stored in the DISPLAY unit: rescale them when that unit changes so
    // the markers stay at the same physical speed (90 kt -> 166.7 km/h, not "90 km/h").
    uint8_t nu = constrain(cfgServer.arg("uasi").toInt(), 0, 2);
    if (nu != gUnitAsi) {
      auto asiFac = [](uint8_t u) { return u == 0 ? 0.868976f : u == 2 ? 1.60934f : 1.0f; };
      float k = asiFac(nu) / asiFac(gUnitAsi);
      gV1 *= k; gVr *= k; gVStall *= k; gVCaut *= k; gVMax *= k;
    }
    gUnitAsi = nu;
  }
  if (cfgServer.hasArg("ugs"))  gUnitGs  = constrain(cfgServer.arg("ugs").toInt(),  0, 2);
  if (cfgServer.hasArg("ualt")) gUnitAlt = constrain(cfgServer.arg("ualt").toInt(), 0, 1);
  if (cfgServer.hasArg("v1"))  gV1     = constrain(cfgServer.arg("v1").toFloat(),  0.0f, 2000.0f);
  if (cfgServer.hasArg("vr"))  gVr     = constrain(cfgServer.arg("vr").toFloat(),  0.0f, 2000.0f);
  if (cfgServer.hasArg("vst")) gVStall = constrain(cfgServer.arg("vst").toFloat(), 0.0f, 2000.0f);
  if (cfgServer.hasArg("vcaut")) gVCaut = constrain(cfgServer.arg("vcaut").toFloat(), 0.0f, 2000.0f);
  if (cfgServer.hasArg("vmx")) gVMax   = constrain(cfgServer.arg("vmx").toFloat(), 0.0f, 2000.0f);
  if (cfgServer.hasArg("minimap")) { gMiniMap = cfgServer.arg("minimap").toInt() ? 1 : 0; mapZoomReclamp(); }
  if (cfgServer.hasArg("cross")) gCrossStyle = cfgServer.arg("cross").toInt() ? 1 : 0;
  bool palChanged = false;
  for (int i = 0; i < NUM_COLORS; i++) {
    char key[8]; snprintf(key, sizeof key, "pal%d", i);
    if (cfgServer.hasArg(key)) { color_index[i] = hexToRgb565(cfgServer.arg(key)); palChanged = true; }
  }
  if (palChanged) gPaletteDirty = true;   // AMOLED rebuilds its RGB332 LUT next frame

  Preferences p; p.begin("cfg", false);
  p.putUChar("oriV", gOriFlipV); p.putUChar("oriR", gOriFlipR);
  p.putUChar("oriP", gOriFlipP); p.putUChar("oriS", gOriSwap);
  p.putInt("zoom", mapZoomIdx());
  p.putFloat("hdg", gHeadingOffset);
  p.putUChar("ridble", gRidBle); p.putUChar("ridwifi", gRidWifi);
  p.putFloat("ptrim", gPitchTrim); p.putFloat("rtrim", gRollTrim);
  p.putFloat("aatt", gAlphaAtt); p.putFloat("ag", gAlphaG); p.putFloat("aalt", gAlphaAlt);
  p.putFloat("avs", gAlphaVs); p.putFloat("aasi", gAlphaAsi);
  p.putFloat("vsifs", gVsiFs); p.putFloat("gmfs", gGmeterFs);
  p.putUChar("uasi", gUnitAsi); p.putUChar("ugs", gUnitGs); p.putUChar("ualt", gUnitAlt);
  p.putFloat("v1", gV1); p.putFloat("vr", gVr); p.putFloat("vst", gVStall);
  p.putFloat("vcaut", gVCaut); p.putFloat("vmx", gVMax); p.putUChar("sver", 1);
  p.putBool("minimap", gMiniMap);
  p.putUChar("cross", gCrossStyle);
  if (palChanged) p.putBytes("pal", (const void *)color_index, NUM_COLORS * sizeof(uint16_t));
  if (cfgServer.hasArg("pass")) p.putString("appass", cfgServer.arg("pass"));   // applies next config boot
  p.end();
  cfgServer.send(200, "text/plain", "ok");
}

// ---- flight log endpoints (FlightLog.ino) ----------------------------------
// /flog          -> JSON: session peaks + the full raw 10 Hz series (streamed)
// /flog?since=N  -> JSON: only the samples after device sample-counter N (live poll)
// /flog.csv      -> full 10 Hz log as a CSV download (streamed)
// /flog/reset    -> clear the log + peaks
extern volatile float gFlogMaxGs, gFlogMaxAsi, gFlogMaxAlt, gFlogMaxG;
extern uint32_t flightLogLastEpochSec();   // epoch (UTC s) of the newest sample; 0 if never stamped
extern uint8_t  flightLogTimeSrc();        // 0=none 1=system(relative) 2=GPS UTC
extern uint32_t flightLogGen();            // log generation nonce (new per boot / per reset)

// Stream one downsampled metric array as a chunked JSON fragment: "key":[v,v,...]
// which: 0=gps-speed 1=airspeed 2=altitude 3=g. Bucket = the peak over `step` samples.
// Kept to a ~1.6KB chunk so the whole /flog response peaks at ~2KB heap (was ~34KB when it
// built four arrays + a combined String — that OOM'd at low free memory and boot-looped).
// head = the ring snapshot taken once per request (see flightLogGetAt): without it the
// 10 Hz writer shifts the base mid-stream and rows mix old/new samples.
static void flogStreamArray(const char *key, uint32_t head, uint32_t j0, uint32_t cnt, int step, int which) {
  String chunk; chunk.reserve(1700);
  chunk = "\""; chunk += key; chunk += "\":[";
  bool first = true;
  for (uint32_t b = j0; b < cnt; b += step) {
    float m = (which == 2) ? -1e9f : 0.0f;                  // altitude can be negative
    uint32_t end = b + step; if (end > cnt) end = cnt;
    for (uint32_t k = b; k < end; k++) {
      float gs, asi, alt, g; flightLogGetAt(head, k, &gs, &asi, &alt, &g);
      float v = which == 0 ? gs : which == 1 ? asi : which == 2 ? alt : g;
      if (v > m) m = v;
    }
    if (!first) chunk += ",";
    first = false;
    if      (which == 2) chunk += String((int)m);
    else if (which == 3) chunk += String(m, 2);
    else                 chunk += String(m, 1);
    if (chunk.length() > 1500) { cfgServer.sendContent(chunk); chunk = ""; }
  }
  chunk += "]";
  cfgServer.sendContent(chunk);
}

// Live-updating log protocol. The CURSOR is the device's own monotonic sample counter
// (the ring head) — the client echoes the head it has via ?since= and gets only the
// samples after it. No wall-clock is involved in the protocol on either side, so a
// phone whose clock disagrees with the device (or with GPS time) can never request
// the wrong window; UTC labels still come from the device's tend back-count alone.
// A head that went BACKWARDS (device rebooted / log reset) answers {"resync":1}; a
// "gen" nonce (new per boot and per reset) catches the case where the head REGROWS
// past the client's cursor while its timers were suspended (locked phone) — without
// it, two unrelated logs would splice seamlessly. Either signal makes the client
// reload from scratch.
static void cfgHandleFlog() {
  uint32_t hsnap = flightLogHead();          // ring snapshot: one consistent view per request
  uint32_t cnt = hsnap < (uint32_t)FLOG_CAP ? hsnap : (uint32_t)FLOG_CAP;
  uint32_t j0 = 0;                           // first sample index (0 = oldest retained)
  if (cfgServer.hasArg("since")) {
    uint32_t since = (uint32_t)cfgServer.arg("since").toInt();
    if (since > hsnap || hsnap - since > cnt) {   // rebooted/reset, or the ring lapped
      cfgServer.send(200, "application/json", "{\"resync\":1,\"gen\":" + String(flightLogGen()) +
                                              ",\"head\":" + String(hsnap) + "}");
      return;                                     // the client reloads from scratch
    }
    j0 = cnt - (hsnap - since);                   // tail after the client's cursor
  } else if (cfgServer.hasArg("tail")) {
    // ?tail=N -> just the last N samples (the viewer's selected time range): the
    // client fetches only what it will display instead of the whole 30-min ring.
    uint32_t want = (uint32_t)cfgServer.arg("tail").toInt();
    if (want > 0 && want < cnt) j0 = cnt - want;
  }
  cfgServer.setContentLength(CONTENT_LENGTH_UNKNOWN);        // chunked
  cfgServer.send(200, "application/json", "");
  String head = "{\"hz\":10,\"gen\":" + String(flightLogGen()) +
                ",\"head\":" + String(hsnap) + ",\"secs\":" + String((cnt - j0) / 10) +
                ",\"tend\":" + String(flightLogLastEpochSec()) + ",\"tsrc\":" + String((int)flightLogTimeSrc()) + ",";
  head += "\"maxgs\":" + String(gFlogMaxGs, 1) + ",\"maxasi\":" + String(gFlogMaxAsi, 1) +
          ",\"maxalt\":" + String((int)gFlogMaxAlt) + ",\"maxg\":" + String(gFlogMaxG, 2) + ",";
  // Per-channel sensor presence [gps, airspeed, baro/alt, imu/g]. Absent channels
  // stream an EMPTY array (the client shows N/A + hides that plot, and doesn't hold
  // the data) — so a missing GPS or pitot never plots a flat line of zeros.
  state fs; getState(&fs);
  bool pr[4] = { fs.GPS, fs.ASI, fs.BPS, fs.IMU };
  head += "\"p\":[" + String(pr[0] ? 1 : 0) + "," + String(pr[1] ? 1 : 0) + "," +
                      String(pr[2] ? 1 : 0) + "," + String(pr[3] ? 1 : 0) + "],";
  head += "\"n\":" + String(cnt - j0) + ",";
  cfgServer.sendContent(head);
  static const char *KEY[4] = { "gs", "asi", "alt", "g" };
  for (int c = 0; c < 4; c++) {
    if (c) cfgServer.sendContent(",");
    if (pr[c]) flogStreamArray(KEY[c], hsnap, j0, cnt, 1, c);
    else       cfgServer.sendContent("\"" + String(KEY[c]) + "\":[]");
  }
  cfgServer.sendContent("}");
  cfgServer.sendContent("");                                // terminate the chunked response
}

static void cfgHandleFlogCsv() {
  cfgServer.sendHeader("Content-Disposition", "attachment; filename=flightlog.csv");
  cfgServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  cfgServer.send(200, "text/csv", "");
  cfgServer.sendContent("t_s,utc,gps_kt,asi_mph,alt_ft,g\n");
  uint32_t hsnap = flightLogHead();          // ring snapshot: one consistent view per request
  uint32_t cnt = hsnap < (uint32_t)FLOG_CAP ? hsnap : (uint32_t)FLOG_CAP;
  uint32_t tend = flightLogLastEpochSec();      // UTC epoch (s) of the NEWEST sample
  bool utcOk = (flightLogTimeSrc() == 2) && tend;
  String chunk; chunk.reserve(2048);
  for (uint32_t j = 0; j < cnt; j++) {
    float gs, asi, alt, g; flightLogGetAt(hsnap, j, &gs, &asi, &alt, &g);
    chunk += String(j / 10.0f, 1); chunk += ',';
    if (utcOk) {                                // actual UTC clock time of this sample (10 Hz back-count)
      // 64-bit: (epoch ~1.8e9) * 10 overflows 32-bit long and back-dated every CSV
      // row to ~1971 once GPS time was locked.
      int64_t tenths = (int64_t)tend * 10 - (int64_t)(cnt - 1 - j);
      time_t sec = (time_t)(tenths / 10); int f = (int)(tenths % 10);
      struct tm tmv; gmtime_r(&sec, &tmv);
      char ts[24]; strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tmv);
      chunk += ts; chunk += '.'; chunk += String(f); chunk += 'Z';
    }
    chunk += ','; chunk += String(gs, 1); chunk += ',';
    chunk += String(asi, 1); chunk += ','; chunk += String((int)alt); chunk += ','; chunk += String(g, 2);
    chunk += '\n';
    if (chunk.length() > 1800) { cfgServer.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) cfgServer.sendContent(chunk);
  cfgServer.sendContent("");          // terminate the chunked response
}

static void cfgHandleFlogReset() { flightLogReset(); cfgServer.send(200, "text/plain", "ok"); }

// ---- Flight plan -----------------------------------------------------------
extern int      fplanCount();
extern bool     fplanGet(int, float *, float *, char *);
extern int      fplanSetFromText(const String &);
static void jsonEsc(String &j, const char *s) { for (; s && *s; s++) { if (*s == '"' || *s == '\\') j += '\\'; if ((uint8_t)*s >= 32) j += *s; } }

// GET /plan -> {def, gps, wp:[{n,lat,lon}]}: the saved waypoints + map-center hints for the editor.
static void cfgHandlePlanGet() {
  state s; getState(&s);
  float glat = s.has_pos ? s.last_lat : (float)MAP_DEFAULT_LAT;
  float glon = s.has_pos ? s.last_lon : (float)MAP_DEFAULT_LON;
  String j = "{\"def\":{\"lat\":" + String((float)MAP_DEFAULT_LAT, 5) + ",\"lon\":" + String((float)MAP_DEFAULT_LON, 5) + "},";
  j += "\"gps\":{\"ok\":" + String(s.GPS ? 1 : 0) + ",\"lat\":" + String(glat, 6) + ",\"lon\":" + String(glon, 6) + "},\"wp\":[";
  int n = fplanCount();
  for (int i = 0; i < n; i++) {
    float la, lo; char nm[10]; fplanGet(i, &la, &lo, nm);
    if (i) j += ",";
    j += "{\"n\":\""; jsonEsc(j, nm);
    j += "\",\"lat\":" + String(la, 6) + ",\"lon\":" + String(lo, 6) + "}";
  }
  j += "]}";
  cfgServer.send(200, "application/json", j);
}

// POST /plan  form-urlencoded: wp=<url-encoded "name\tlat\tlon\n" per line> -> replace + persist.
// (Form args are parsed reliably by the WebServer; a raw text/plain body via arg("plain") is not.)
static void cfgHandlePlanPost() {
  String body = cfgServer.hasArg("wp") ? cfgServer.arg("wp") : cfgServer.arg("plain");
  int n = fplanSetFromText(body);
  cfgServer.send(200, "text/plain", String(n) + " waypoints");
}

static inline void bmFlush(String &c) { if (c.length() > 1500) { cfgServer.sendContent(c); c = ""; } }

// GET /basemap?lod=N&la0=&la1=&lo0=&lo1= -> the LOD-N chart features whose bbox intersects
// the requested window, as the SAME layers the device ND draws so the web map can match it:
//   w  water fills   [[la,lo,...],...]            (dark blue)
//   p  polylines     [[type,la,lo,...],...]       (type = ChartPolyType: border/state/road/river/lake/restricted)
//   s  segments      [[type,la1,lo1,la2,lo2],...] (river/glidepath/coast), lod>=3
//   mr medium roads  [[la,lo,...],...]            (the dense street layer), close zoom only (lod>=5)
//   rg airport rings [[la,lo,rad_m,type],...]     lod>=3
//   rw runways       [[la,lo,hdg,len_m],...]      lod>=4
//   a  point symbols [[la,lo,type,"id"],...]      (ChartPtType: twr/ntwr/navaid/landmark/closed/city)
// The editor streams the visible viewport at the zoom-appropriate LOD in one request; heavy
// layers gate by LOD so a national overview stays small. Defaults (no params) = whole world.
static void cfgHandleBasemap() {
  int lod = cfgServer.hasArg("lod") ? cfgServer.arg("lod").toInt() : 1;
  if (lod < 0) lod = 0; if (lod >= MAP_NLOD) lod = MAP_NLOD - 1;
  // requested window; default to "everything" so a param-less call = the old behavior
  float qla0 = cfgServer.hasArg("la0") ? cfgServer.arg("la0").toFloat() : -90.0f;
  float qla1 = cfgServer.hasArg("la1") ? cfgServer.arg("la1").toFloat() :  90.0f;
  float qlo0 = cfgServer.hasArg("lo0") ? cfgServer.arg("lo0").toFloat() : -180.0f;
  float qlo1 = cfgServer.hasArg("lo1") ? cfgServer.arg("lo1").toFloat() :  180.0f;
  // Harden the window: a direct or degenerate request (non-finite, inverted, or out-of-range
  // bounds) must not defeat the cull and serialize a whole LOD to this single-threaded server.
  if (!isfinite(qla0) || !isfinite(qla1)) { qla0 = -90.0f;  qla1 = 90.0f;  }
  if (!isfinite(qlo0) || !isfinite(qlo1)) { qlo0 = -180.0f; qlo1 = 180.0f; }
  if (qla0 > qla1) { float t = qla0; qla0 = qla1; qla1 = t; }
  if (qlo0 > qlo1) { float t = qlo0; qlo0 = qlo1; qlo1 = t; }
  if (qla0 < -90.0f)  qla0 = -90.0f;   if (qla1 > 90.0f)   qla1 = 90.0f;
  if (qlo0 < -180.0f) qlo0 = -180.0f;  if (qlo1 > 180.0f)  qlo1 = 180.0f;

  cfgServer.setContentLength(CONTENT_LENGTH_UNKNOWN);
  cfgServer.send(200, "application/json", "");
  String chunk; chunk.reserve(1900);
  chunk = "{\"lod\":" + String(lod);

  // ---- water fills (ocean+lake) : "w":[[la,lo,...],...] , client fills dark blue (even-odd).
  // Ocean + lakes at EVERY LOD so water stays blue as you zoom in. (The device drops ocean at
  // close zoom because re-filling its whole-US continent ring every frame is slow, but the web
  // fetches it once per zoom and clamps the fill, so that cost doesn't apply here.)
  chunk += ",\"w\":[";
  { bool wf = true;
    for (int pass = 0; pass < 2; pass++) {
      const ChartFill *F = pass ? LOD_LAKE[lod] : LOD_OCEAN[lod];
      int nf = pass ? LOD_NLAKE[lod] : LOD_NOCEAN[lod];
      for (int i = 0; i < nf; i++) {
        const ChartFill &W = F[i];
        if (W.la1 < qla0 || W.la0 > qla1 || W.lo1 < qlo0 || W.lo0 > qlo1) continue;
        if (!wf) chunk += ","; wf = false; chunk += "[";
        for (int k = 0; k < W.n; k++) { if (k) chunk += ","; chunk += String(W.pts[2*k],4); chunk += ","; chunk += String(W.pts[2*k+1],4); bmFlush(chunk); }
        chunk += "]"; bmFlush(chunk);
      }
    }
  }

  // ---- polylines : "p":[[type,la,lo,...],...] (type drives the color, matching the ND) ----
  chunk += "],\"p\":[";
  { const ChartPoly *POLYS = LOD_POLYS[lod]; int np = LOD_NPOLYS[lod]; bool pf = true;
    // Linear scan + full bbox cull. A lat-window binary search is UNSAFE here: coast/border
    // polylines span many degrees of latitude, so one whose la0 sits below the window would be
    // skipped by the search start and the border would vanish at mid zooms.
    for (int i = 0; i < np; i++) {
      const ChartPoly &P = POLYS[i];
      if (P.la1 < qla0 || P.la0 > qla1 || P.lo1 < qlo0 || P.lo0 > qlo1) continue;
      if (!pf) chunk += ","; pf = false;
      chunk += "["; chunk += String(P.type);
      for (int k = 0; k < P.n; k++) { chunk += ","; chunk += String(P.pts[2*k],4); chunk += ","; chunk += String(P.pts[2*k+1],4); bmFlush(chunk); }
      chunk += "]"; bmFlush(chunk);
    }
  }

  // ---- line segments (river/glidepath/coast) : "s":[[type,la1,lo1,la2,lo2],...] ----
  chunk += "],\"s\":[";
  if (lod >= 3) { const ChartSeg *SEGS = LOD_SEGS[lod]; int ns = LOD_NSEGS[lod]; bool sf = true;
    for (int i = 0; i < ns; i++) {
      const ChartSeg &s = SEGS[i];
      float a0 = min(s.lat1, s.lat2), a1 = max(s.lat1, s.lat2), o0 = min(s.lon1, s.lon2), o1 = max(s.lon1, s.lon2);
      if (a1 < qla0 || a0 > qla1 || o1 < qlo0 || o0 > qlo1) continue;
      if (!sf) chunk += ","; sf = false;
      chunk += "[" + String(s.type) + "," + String(s.lat1,4) + "," + String(s.lon1,4) + "," + String(s.lat2,4) + "," + String(s.lon2,4) + "]"; bmFlush(chunk);
    }
  }

  // ---- medium/regional roads (the dense street layer) : "mr":[[la,lo,...],...], close zoom ----
  chunk += "],\"mr\":[";
  if (lod >= 5) { bool mf = true; int mv = 0;   // hard vertex cap so a dense viewport can't dump the whole layer
    for (int i = 0; i < N_MEDROADS && mv < 40000; i++) {
      const ChartPoly &P = MEDROADS[i];
      if (P.la1 < qla0 || P.la0 > qla1 || P.lo1 < qlo0 || P.lo0 > qlo1) continue;
      if (!mf) chunk += ","; mf = false; chunk += "[";
      for (int k = 0; k < P.n; k++) { if (k) chunk += ","; chunk += String(P.pts[2*k],4); chunk += ","; chunk += String(P.pts[2*k+1],4); bmFlush(chunk); }
      chunk += "]"; bmFlush(chunk); mv += P.n;
    }
  }

  // ---- airport distance rings : "rg":[[la,lo,rad_m,type],...] ----
  chunk += "],\"rg\":[";
  if (lod >= 3) { const ChartRing *RG = LOD_RINGS[lod]; int nr = LOD_NRINGS[lod]; bool gf = true;
    for (int i = 0; i < nr; i++) {
      const ChartRing &g = RG[i];
      if (g.lat < qla0 || g.lat > qla1 || g.lon < qlo0 || g.lon > qlo1) continue;
      if (!gf) chunk += ","; gf = false;
      chunk += "[" + String(g.lat,4) + "," + String(g.lon,4) + "," + String((int)g.rad_m) + "," + String(g.type) + "]"; bmFlush(chunk);
    }
  }

  // ---- runways : "rw":[[la,lo,hdg,len_m],...] ----
  chunk += "],\"rw\":[";
  if (lod >= 4) { const ChartRwy *RW = LOD_RWYS[lod]; int nw = LOD_NRWYS[lod]; bool yf = true;
    for (int i = 0; i < nw; i++) {
      const ChartRwy &r = RW[i];
      if (r.lat < qla0 || r.lat > qla1 || r.lon < qlo0 || r.lon > qlo1) continue;
      if (!yf) chunk += ","; yf = false;
      chunk += "[" + String(r.lat,4) + "," + String(r.lon,4) + "," + String((int)r.hdg) + "," + String((int)r.len_m) + "]"; bmFlush(chunk);
    }
  }

  // ---- point symbols (airports/navaids/cities/landmarks) : "a":[[la,lo,type,"id"],...] ----
  chunk += "],\"a\":[";
  { const ChartPt *PTS = LOD_PTS[lod]; int na = LOD_NPTS[lod]; bool af = true;
    for (int i = 0; i < na; i++) {
      const ChartPt &pt = PTS[i];
      if (pt.lat < qla0 || pt.lat > qla1 || pt.lon < qlo0 || pt.lon > qlo1) continue;
      if (!af) chunk += ","; af = false;
      chunk += "[" + String(pt.lat,4) + "," + String(pt.lon,4) + "," + String(pt.type) + ",\"";
      jsonEsc(chunk, pt.id); chunk += "\"]"; bmFlush(chunk);
    }
  }

  chunk += "]}";
  cfgServer.sendContent(chunk);
  cfgServer.sendContent("");
}

// esp_netif's default AP gateway (we bring the AP up via raw esp_wifi, below).
#define AP_IP_STR "192.168.4.1"

// Captive portal: any other URL (the OS connectivity probes) -> redirect to the page
// so the "sign in to network" sheet pops automatically.
static void cfgHandleNotFound() {
  cfgServer.sendHeader("Location", "http://" AP_IP_STR "/", true);
  cfgServer.send(302, "text/plain", "");
}

// Run the portal off the render core, at low priority (below the sensors).
static void cfgTask(void *) {
  for (;;) {
    cfgDns.processNextRequest();
    cfgServer.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// Bring up the AP + captive portal + web server. Called every boot, BEFORE
// remoteid_begin_ap() — the BLE RID scanner rides alongside once the AP is up.
//
// We do NOT use Arduino's WiFi.softAP(): it always allocates the core's DEFAULT WiFi
// buffer pool (10 static + 32 dynamic RX, AMPDU reorder buffers, ...), which can't fit
// in the ~80 KB of internal SRAM left after the PFD canvas + BLE controller — esp_wifi_init
// fails with "alloc pm_beacon_offset fail". So bring the AP up by hand with the WiFi
// driver buffers trimmed hard, the same lean approach the Remote ID monitor uses
// (RemoteID.cpp). WiFi's DMA-capable buffers must live in internal SRAM, hence the diet.
// ---- config-vs-flight mode -------------------------------------------------
// The WiFi AP and the Remote ID BLE scanner can't share this board's internal SRAM:
// the PFD canvas (kept in SRAM for fps) leaves only ~85 KB of internal heap, and WiFi
// (~44 KB) + BLE (~68 KB) together overflow it (measured on hardware — WiFi's PHY/DMA
// buffers can't move to PSRAM at runtime). So the two are MUTUALLY EXCLUSIVE, chosen at
// boot from an NVS flag. Default = AP on (so the config page is reachable out of the box);
// hold the BOOT button ~3 s in flight to toggle + reboot (InstrumentPanel.ino).
bool webConfigApMode() {
#if ALWAYS_ON_MODE
  return true;                             // one always-on mode: AP is always up (ignores NVS)
#else
  Preferences p; p.begin("cfg", true);
  bool m = p.getBool("apmode", false);     // default: flight (8-bit, no AP); BOOT-hold to config
  p.end();
  return m;
#endif
}
void webConfigToggleApMode() {
  Preferences p; p.begin("cfg", false);
  bool m = p.getBool("apmode", true);
  p.putBool("apmode", !m);
  p.end();
}
// Force flight mode (used by the page's "Exit to flight mode" button — definitive, not a toggle).
void webConfigSetFlightMode() {
  Preferences p; p.begin("cfg", false);
  p.putBool("apmode", false);
  p.end();
}

void webConfigBegin() {
  String pass = cfgGetPass();
  bool   wpa2 = pass.length() >= 8;

  // netif + event-loop + AP netif/DHCP. In AP mode no BLE is up, so ~85 KB of internal SRAM
  // is free here and these allocate without OOM (this is what aborted when attempted after BLE).
  nvs_flash_init();                     // no-ops (ESP_ERR_INVALID_STATE) if already done — ignore
  esp_netif_init();
  esp_event_loop_create_default();
  esp_netif_create_default_wifi_ap();   // AP netif + built-in DHCP server (gateway 192.168.4.1)

  // Still push WiFi's heap buffers to PSRAM where the driver allows it (small extra headroom).
  size_t saved_thresh = 256 * 1024;
  heap_caps_malloc_extmem_enable(4096);

  wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
  wc.static_rx_buf_num  = 4;            // default 10  (~1.6 KB each, DMA -> internal)
  wc.dynamic_rx_buf_num = 8;            // default 32
  wc.dynamic_tx_buf_num = 8;            // the AP transmits (beacons / DHCP / HTTP) — keep a few
  wc.cache_tx_buf_num   = 0;
  wc.ampdu_rx_enable    = 0;            // no aggregation / reorder buffers
  wc.ampdu_tx_enable    = 0;
  wc.amsdu_tx_enable    = 0;
  wc.nvs_enable         = 0;
  wc.rx_ba_win          = 0;
  esp_err_t ie = esp_wifi_init(&wc);
  heap_caps_malloc_extmem_enable(saved_thresh);   // restore: big allocs -> PSRAM, small -> internal

  esp_wifi_set_storage(WIFI_STORAGE_RAM);
  esp_wifi_set_mode(WIFI_MODE_AP);

  wifi_config_t ap = {};
  strncpy((char *)ap.ap.ssid, AP_SSID, sizeof(ap.ap.ssid) - 1);
  ap.ap.ssid_len        = strlen(AP_SSID);
  ap.ap.channel         = 6;            // ch 6: where Remote-ID WiFi beacons almost always live, so
                                        // WiFi RID (which rides the AP's channel, no hop) actually
                                        // catches drones. The phone scans all channels to find us.
  ap.ap.max_connection  = 2;           // allow a reconnect slot (config mode has the RAM now)
  ap.ap.beacon_interval = 100;         // default cadence -> easier discovery + association
                                        // (we no longer starve coex: BLE RID runs at low duty)
  if (wpa2) {
    strncpy((char *)ap.ap.password, pass.c_str(), sizeof(ap.ap.password) - 1);
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
  } else {
    ap.ap.authmode = WIFI_AUTH_OPEN;   // the default <8-char pass -> open network
  }
  esp_wifi_set_config(WIFI_IF_AP, &ap);
  esp_err_t se = esp_wifi_start();
  esp_coex_preference_set(ESP_COEX_PREFER_WIFI);   // BLE RID shares this radio — let the AP win
  esp_wifi_set_ps(WIFI_PS_NONE);        // AP: never modem-sleep
  esp_wifi_set_max_tx_power(44);        // ~11 dBm (0.25 dBm units); plenty for cockpit range

  cfgDns.start(53, "*", IPAddress(192, 168, 4, 1));   // all DNS -> us (captive)
  cfgServer.on("/", cfgHandleRoot);
  cfgServer.on("/api", HTTP_GET,  cfgHandleApiGet);
  cfgServer.on("/api", HTTP_POST, cfgHandleApiSet);
  cfgServer.on("/flog", HTTP_GET, cfgHandleFlog);
  cfgServer.on("/flog.csv", HTTP_GET, cfgHandleFlogCsv);
  cfgServer.on("/flog/reset", HTTP_POST, cfgHandleFlogReset);
  cfgServer.on("/plan", HTTP_GET,  cfgHandlePlanGet);
  cfgServer.on("/plan", HTTP_POST, cfgHandlePlanPost);
  cfgServer.on("/basemap", HTTP_GET, cfgHandleBasemap);
  cfgServer.onNotFound(cfgHandleNotFound);
  cfgServer.begin();
  USBSerial.printf("WiFi AP '%s' (%s) init=%d start=%d internal_free=%u at http://%s/\n",
                   AP_SSID, wpa2 ? "WPA2" : "OPEN", (int)ie, (int)se,
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), AP_IP_STR);
  // Priority PRIO_ND+1 (above the free-running ND, below the sensor task): a moving
  // IMU keeps the ND redrawing continuously on this core, and at the old priority 1
  // that starved the web server so the live plot updated erratically. Now a portal
  // request preempts an ND frame briefly to respond promptly; sensor timing is intact.
  xTaskCreatePinnedToCore(cfgTask, "cfgweb", 4096, NULL, PRIO_ND + 1, NULL, CORE_SENSORS);
}
