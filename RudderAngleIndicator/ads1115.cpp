// =============================================================================
//  ads1115.cpp
// =============================================================================
#include "ads1115.h"

namespace {
constexpr uint8_t REG_CONVERSION = 0x00;
constexpr uint8_t REG_CONFIG     = 0x01;

constexpr uint16_t CFG_OS_START   = 0x8000;  // write: start single conversion / read: 1 = idle
constexpr uint16_t CFG_MUX_SINGLE = 0x4000;  // MUX = 1xx -> AINx vs GND
constexpr uint16_t CFG_MODE_SS    = 0x0100;  // single-shot mode
constexpr uint16_t CFG_COMP_OFF   = 0x0003;  // comparator disabled
}  // namespace

bool ADS1115::begin(uint8_t addr, TwoWire* wire, uint16_t sps) {
  addr_ = addr;
  wire_ = wire;
  struct { uint16_t sps; uint16_t bits; } table[] = {
      {8, 0x0000}, {16, 0x0020}, {32, 0x0040}, {64, 0x0060},
      {128, 0x0080}, {250, 0x00A0}, {475, 0x00C0}, {860, 0x00E0}};
  drBits_ = 0x00A0;
  uint16_t chosen = 250;
  for (auto& e : table) {
    if (e.sps == sps) { drBits_ = e.bits; chosen = e.sps; }
  }
  // conversion time + 10 % (internal oscillator tolerance)
  convUs_ = (uint32_t)(1100000UL / chosen);
  return present();
}

bool ADS1115::present() {
  uint16_t v;
  return readReg(REG_CONFIG, v);
}

bool ADS1115::start(uint8_t channel, Pga pga) {
  pga_ = pga;
  const uint16_t mux = CFG_MUX_SINGLE | ((uint16_t)(channel & 0x03) << 12);
  const uint16_t cfg = CFG_OS_START | mux | (uint16_t)pga | CFG_MODE_SS | drBits_ | CFG_COMP_OFF;
  startUs_ = micros();
  return writeReg(REG_CONFIG, cfg);
}

bool ADS1115::ready() {
  if ((uint32_t)(micros() - startUs_) < convUs_) return false;
  uint16_t cfg;
  if (!readReg(REG_CONFIG, cfg)) return false;
  return (cfg & CFG_OS_START) != 0;
}

bool ADS1115::read(float& volts, int16_t& raw) {
  uint16_t v;
  if (!readReg(REG_CONVERSION, v)) return false;
  raw = (int16_t)v;
  volts = (float)raw * fsrVolts(pga_) / 32768.0f;
  return true;
}

float ADS1115::fsrVolts(Pga pga) {
  switch (pga) {
    case FSR_6V144: return 6.144f;
    case FSR_4V096: return 4.096f;
    case FSR_2V048: return 2.048f;
    case FSR_1V024: return 1.024f;
    case FSR_0V512: return 0.512f;
    default:        return 0.256f;
  }
}

bool ADS1115::writeReg(uint8_t reg, uint16_t val) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  wire_->write((uint8_t)(val >> 8));
  wire_->write((uint8_t)(val & 0xFF));
  return wire_->endTransmission() == 0;
}

bool ADS1115::readReg(uint8_t reg, uint16_t& val) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  if (wire_->endTransmission() != 0) return false;
  if (wire_->requestFrom((int)addr_, 2) != 2) return false;
  const uint8_t hi = wire_->read();
  const uint8_t lo = wire_->read();
  val = ((uint16_t)hi << 8) | lo;
  return true;
}
