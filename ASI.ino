// ============================================================================
//  ASI.ino — air-data drivers
//
//  Two sensors live here because the airspeed calculation needs both:
//    MS4525DO  (pitot)  - differential pressure -> indicated airspeed
//    BMP390    (baro)   - static pressure -> altitude + vertical speed, and the
//                         air density (P, T) used to convert pitot dP to speed
//
//  Altitude uses the runtime Kollsman setting (gBaroInHg, config portal).
// ============================================================================
#include <Adafruit_I2CDevice.h>

#include "Adafruit_BMP3XX.h"

Adafruit_BMP3XX bmp;

#define ASI_ADDR 0x28

class MS4525DO {
public:
  float pressure, tempurature;
  int status;
  uint8_t addr;
  uint8_t buf[4];
  static constexpr float P_CNT_ = 16383;
  static constexpr float T_CNT_ = 2047;
  static constexpr float T_MAX_ = 150;
  static constexpr float T_MIN_ = -50;
  static constexpr float c_ = 0.1f;
  static constexpr float d_ = 0.8f;
  Adafruit_I2CDevice *i2c_dev = NULL;
  MS4525DO(uint8_t addr_ = 0x28) {
    pressure = 0;
    tempurature = 0;
    status = 0;
    addr = addr_;
    i2c_dev = new Adafruit_I2CDevice(addr);
    for (int n = 0; n < 4; n++)
      buf[n] = 0;
  }
  bool begin() {
    return i2c_dev->begin();
  }
  bool read() {
    // The MS4525DO drops reads at the full bus speed once the bus is loaded (long
    // pitot harness + a second IMU like the GY-912), so read it slower, then
    // restore the bus for the fast IMU/baro devices.
    Wire.setClock(ASI_I2C_CLOCK_HZ);
    bool ok = i2c_dev->read(buf, 4);
    Wire.setClock(I2C_CLOCK_HZ);
    if (!ok)
      return false;
    status = buf[0] >> 6;
    if (status != 0)
      return false;
    int p_raw = (unsigned int)(buf[0] & 0x3F) << 8 | (unsigned int)buf[1];
    int t_raw = (unsigned int)buf[2] << 8 | (unsigned int)(buf[3] >> 5);

    float p_min_ = -1.0;
    float p_max_ = 1.0;
    pressure = (((float)(p_raw)-c_ * P_CNT_) * ((p_max_ - p_min_) / (d_ * P_CNT_)) + p_min_) * 0.45359237f * 9.80665f / 0.0254f / 0.0254f;
    tempurature = ((float)(t_raw) * (T_MAX_ - T_MIN_) / T_CNT_) + T_MIN_;

    return true;
  }
};

MS4525DO pitot(ASI_ADDR);

float pitot_offset = 0;
float pitot_pressure = 0;

void initASI(state *s) {
  if (pitot.begin()) {
    int N = 0;
    for (int n = 0; n < 10; n++) {
      if (pitot.read()) {
        N++;
        pitot_offset += pitot.pressure;
      }
    }
    if (N > 0) {
      pitot_offset /= N;
      s->ASI = true;
    } else {
      s->ASI = false;
    }
  } else {
    s->ASI = false;
  }
}

void updateASI(state *s) {
  static int asi_fail = 0;
  if (pitot.read()) {
    asi_fail = 0;
    s->ASI = true;
    pitot_pressure = pitot_pressure * 0.9 + 0.1 * (pitot_offset - pitot.pressure);
    // INDICATED airspeed is BY DEFINITION dynamic pressure against the ISA sea-level
    // density (1.225 kg/m^3) — never substitute the actual baro density here: doing so
    // turns the tape into ~TAS at altitude, while the stall/overspeed V-speed markers
    // (fixed IAS numbers) stay put. (A TAS readout, if ever wanted, is a separate value
    // computed FROM this IAS with real static pressure + OAT.)
    float v = 2.23694f * sqrt(fabsf(pitot_pressure) * 2.0f / 1.225f);
    s->air_speed = s->air_speed * (1 - gAlphaAsi) + gAlphaAsi * v;
  } else if (++asi_fail > 5) {
    // tolerate brief dropouts (occasional stale/NAK read on a loaded bus) — keep
    // showing the last airspeed; only blank to N/A after several misses in a row.
    s->ASI = false;
  }
}

// State for the vertical-speed derivative
unsigned long vs_last_time = 0;     // millis() of the previous VS sample
float         vs_last_alt  = 0;     // altitude (ft) at the previous VS sample

// Probe + configure the baro. Shared by boot init and the runtime auto-recovery.
// The Adafruit BMP390 breakout sits at 0x77; the GY-912's BMP388 is at 0x76.
static bool bpsBegin() {
  // The BMP388 is as bus-timing-touchy as the airspeed sensor on the loaded GY-912
  // bus: at 400 kHz its address byte took bit errors (probe showed the ACK flipping
  // 0x76<->0x77 or dropping), so it fell off and couldn't be re-detected. Detect +
  // configure it at the slower ASI clock, then restore the bus for the fast IMU.
  Wire.setClock(ASI_I2C_CLOCK_HZ);
  bool ok = (bmp.begin_I2C(0x77) || bmp.begin_I2C(0x76));
  if (ok) {
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);
  }
  Wire.setClock(I2C_CLOCK_HZ);
  return ok;
}

void initBPS(state *s) {
  s->BPS = bpsBegin();
  vs_last_time = 0;
  bmp.performReading();
}

void updateBPS(state *s) {
  static unsigned long lastOkMs = 0;
  Wire.setClock(ASI_I2C_CLOCK_HZ);          // read the baro slow (see bpsBegin), then restore
  bool gotReading = bmp.performReading();
  Wire.setClock(I2C_CLOCK_HZ);
  if (gotReading) {
    // Altitude from THIS reading's pressure (bmp.pressure, Pa). The old
    // readAltitude() call fired a SECOND conversion on the shared bus whose
    // failure returned garbage straight into the altitude EMA — and doubled
    // the baro's I2C traffic for nothing. Same barometric formula.
    float hPa = bmp.pressure / 100.0f;
    float altM = 44330.0f * (1.0f - powf(hPa / (gBaroInHg * 33.8639f), 0.1903f));
    float new_alt = s->alt * (1 - gAlphaAlt) + gAlphaAlt * 3.28084f * altM;

    // Vertical speed = d(altitude)/dt, expressed in ft/min and smoothed.
    unsigned long now = millis();
    if (vs_last_time != 0) {
      float dt = (now - vs_last_time) / 1000.0f;   // seconds
      if (dt > 0) {
        float vs = (new_alt - vs_last_alt) / dt * 60.0f;   // ft/min (instantaneous)
        s->vertical_speed = s->vertical_speed * (1 - gAlphaVs) + gAlphaVs * vs;
      }
    }
    vs_last_time = now;
    vs_last_alt  = new_alt;

    s->alt = new_alt;
    s->BPS = true;
    lastOkMs = millis();
  } else {
    s->BPS = false;
    // AUTO-RECOVERY: a persistently failing chip (brownout, hot-plug glitch on
    // the shared bus, crashed sensor) never comes back on its own — the old code
    // just reported BPS=0 forever ("the altimeter eventually disconnects").
    // After 2 s of failures, re-probe + reconfigure; paced so a genuinely absent
    // chip only costs one probe per 2 s.
    if (millis() - lastOkMs > 2000) {
      if (bpsBegin()) {
        vs_last_time = 0;              // restart the VS derivative cleanly
        bmp.performReading();
        USBSerial.println("[BPS] recovered: baro re-initialized");
      }
      lastOkMs = millis();
    }
  }
}