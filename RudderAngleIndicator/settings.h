// =============================================================================
//  settings.h  -  Runtime settings (calibration etc.), stored in NVS flash
// =============================================================================
#pragma once
#include <stdint.h>
#include "config.h"
#include "rai_logic.h"

struct Settings {
  uint32_t magic;
  uint16_t version;

  // Rudder angle sensor calibration (volts, after ratiometric correction if on)
  float angCentreV;
  float angMaxV;       // +45 deg
  float angMinV;       // -45 deg
  float angShortV;
  float angOpenV;
  float rudderAlarmDeg;

  // HMI pointer mapping
  float meterCentre;
  float meterScale;
  int8_t meterDir;
  float meterLimit;

  // Float sensor (always stored, used only when FEATURE_OIL_LEVEL)
  float levelV[FLOAT_LEVELS];
  float floatShortV;
  float floatOpenV;
  uint8_t lowLevelAlarm;

  // General
  bool ratioOn;
  uint32_t monMs;

  // Buzzer
  uint32_t buzOnMs;
  uint32_t buzOffMs;
  bool buzEnabled;

  uint32_t crc;
};

extern Settings g_set;

// Pointer 2 (z1) mapping - stored under its own NVS key so that adding it did
// not change the main Settings blob (existing calibrations stay valid).
struct Pointer2Settings {
  float left;    // pointer 2 value at -P2_RUDDER_SPAN_DEG
  float zero;    // pointer 2 value at 0
  float right;   // pointer 2 value at +P2_RUDDER_SPAN_DEG
};
extern Pointer2Settings g_p2;
void settingsDefaultsPointer2();
rai::Pointer2Map settingsPointer2Map();

void settingsDefaultsAngle();
void settingsDefaultsMeter();
void settingsDefaultsLevel();
void settingsDefaultsAll();

bool settingsLoad();   // false -> defaults were applied
bool settingsSave();

rai::PointerMap settingsPointerMap();
