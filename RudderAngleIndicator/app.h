// =============================================================================
//  app.h  -  Application state shared between the main loop and the console
// =============================================================================
#pragma once
#include <Arduino.h>
#include "config.h"

// ---------------- Measurements ----------------
struct ChannelData {
  float rawV = 0;          // last reading, volts at the pin
  int16_t rawCounts = 0;
  float v = 0;             // last reading after ratiometric correction (if on)
  float filtV = 0;         // filtered corrected value
  bool valid = false;      // at least one sample received
  uint32_t lastUs = 0;
  uint32_t samples = 0;
  float ring[CAPTURE_AVG_SAMPLES] = {0};
  uint8_t ringPos = 0;
  uint8_t ringCount = 0;
  float ringAvg() const;
};

enum class DisplayMode : uint8_t { Auto, TestFixed, Sweep };

struct AppState {
  ChannelData ch[4];
  bool adcOk = false;
  uint32_t adcErrors = 0;

  // Rudder
  float rudderDeg = 0;        // from the sensor (unclamped)
  float shownDeg = 0;         // what the HMI is showing (clamped / test)
  int z0 = 0, z1 = 0, n0 = 0;
  bool angleFaultNow = false; // instantaneous wire-fault condition

  // Oil
  int level = 0;              // 1..13, 0 = unknown / fault
  int percent = 0;
  float floatOhms = 0;
  bool oilFaultNow = false;

  DisplayMode mode = DisplayMode::Auto;
  float testDeg = 0;
  uint32_t sweepStart = 0;
};

extern AppState g_app;

// ---------------- Alarms ----------------
enum AlarmId : uint8_t {
  AL_ADC_FAIL,
  AL_VDD_LOW,
  AL_VDD_HIGH,
  AL_GND_REF,
  AL_ANGLE_OPEN,
  AL_ANGLE_SHORT,
  AL_RUDDER_LIMIT,
  AL_OIL_OPEN,
  AL_OIL_SHORT,
  AL_OIL_LOW,
  AL_COUNT
};

struct Alarm {
  explicit Alarm(const char* t) : text(t) {}
  const char* text;
  bool cond = false;        // raw condition
  bool active = false;      // debounced
  bool acked = false;
  uint32_t changedAt = 0;
};

extern Alarm g_alarms[AL_COUNT];
int alarmsActiveCount();

// ---------------- Entry points ----------------
void appSetup();
void appLoop();

// ---------------- Services used by the console ----------------
void appApplyMode(DisplayMode m, float testDeg = 0);
void appPushNow();              // recompute + force a full HMI refresh
void buzzerRestartCycle();
void buzzerTest();
void alarmsAck();
