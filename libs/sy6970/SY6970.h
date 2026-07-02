// ============================================================================
//  SY6970.h — the essentials for the SY6970 / BQ25896-compatible charger PMIC
//  found on LilyGO (and similar) ESP32 boards, over an existing TwoWire bus.
//
//  Why these three calls exist (NanoPFD bring-up lessons):
//   - disableWatchdog(): the PMIC ships with a ~40 s I2C watchdog that RESETS
//     the panel power rail if nobody talks to it — the classic "display blacks
//     out every 40 seconds then fades back" symptom.
//   - enableBatteryADC(): continuous ~1 Hz conversions (REG02 CONV_RATE) keep
//     REG0E fresh, and SYS_MIN drops to 3.0 V (REG03) so readings stay valid
//     down into the low-battery zone on battery-only power.
//   - readVbat(): VBAT = 2.304 V + 20 mV * REG0E[6:0]; returns 0 if the PMIC
//     doesn't answer. Shares the caller's I2C bus — call it from whatever task
//     owns that bus.
//
//  Part of the NanoPFD libs/ collection; reusable in any Arduino ESP32 project.
// ============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>

class SY6970 {
public:
  explicit SY6970(TwoWire &bus = Wire, uint8_t addr = 0x6A) : w(bus), a(addr) {}

  // Clear WATCHDOG[5:4] in REG07. Returns false if the PMIC doesn't answer.
  bool disableWatchdog() {
    int v = readReg(0x07);
    if (v < 0) return false;
    writeReg(0x07, (uint8_t)(v & 0xCF));
    return true;
  }

  // Continuous battery ADC + SYS_MIN 3.0 V (see header).
  void enableBatteryADC() {
    int v = readReg(0x03);
    if (v >= 0) writeReg(0x03, (uint8_t)(v & ~0x0E));
    v = readReg(0x02);
    if (v >= 0) writeReg(0x02, (uint8_t)(v | 0x40));
  }

  // Smoothing is the caller's job; 0.0f = no answer from the PMIC.
  float readVbat() {
    int v = readReg(0x0E);
    if (v < 0) return 0.0f;
    return 2.304f + 0.020f * (v & 0x7F);
  }

private:
  TwoWire &w;
  uint8_t a;
  int readReg(uint8_t reg) {
    w.beginTransmission(a); w.write(reg);
    if (w.endTransmission(false) != 0) return -1;
    if (w.requestFrom(a, (uint8_t)1) != 1) return -1;
    return w.read();
  }
  void writeReg(uint8_t reg, uint8_t val) {
    w.beginTransmission(a); w.write(reg); w.write(val); w.endTransmission();
  }
};
