// =============================================================================
//  ads1115.h  -  Minimal non-blocking ADS1115 driver (single-shot, single-ended)
// =============================================================================
#pragma once
#include <Arduino.h>
#include <Wire.h>

class ADS1115 {
 public:
  // Programmable gain (full-scale range) - config register bits 11:9
  enum Pga : uint16_t {
    FSR_6V144 = 0x0000,
    FSR_4V096 = 0x0200,
    FSR_2V048 = 0x0400,
    FSR_1V024 = 0x0600,
    FSR_0V512 = 0x0800,
    FSR_0V256 = 0x0A00,
  };

  bool begin(uint8_t addr, TwoWire* wire, uint16_t dataRateSps);

  // Start a single-shot conversion of AINx (x = 0..3) vs GND
  bool start(uint8_t channel, Pga pga);

  // true when the conversion started by start() is finished
  bool ready();

  // Read the finished result in volts (uses the PGA of the last start())
  bool read(float& volts, int16_t& raw);

  // Earliest time (micros) at which polling ready() makes sense
  uint32_t earliestReadyUs() const { return startUs_ + convUs_; }

  static float fsrVolts(Pga pga);
  bool present();

 private:
  bool writeReg(uint8_t reg, uint16_t val);
  bool readReg(uint8_t reg, uint16_t& val);

  TwoWire* wire_ = nullptr;
  uint8_t addr_ = 0x48;
  uint16_t drBits_ = 0x00A0;   // 250 SPS
  uint32_t convUs_ = 4000;
  uint32_t startUs_ = 0;
  Pga pga_ = FSR_4V096;
};
