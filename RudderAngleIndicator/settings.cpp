// =============================================================================
//  settings.cpp
// =============================================================================
#include "settings.h"
#include <Preferences.h>
#include <stddef.h>
#include <string.h>

Settings g_set;

namespace {
constexpr uint32_t SETTINGS_MAGIC   = 0x52414931;   // "RAI1"
constexpr uint16_t SETTINGS_VERSION = 1;
const char* NVS_NAMESPACE = "rai";
const char* NVS_KEY       = "cfg";

uint32_t crc32(const uint8_t* d, size_t n) {
  uint32_t c = 0xFFFFFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320 & (0 - (c & 1)));
  }
  return ~c;
}

uint32_t settingsCrc(const Settings& s) {
  return crc32(reinterpret_cast<const uint8_t*>(&s), offsetof(Settings, crc));
}
}  // namespace

void settingsDefaultsAngle() {
  g_set.angCentreV     = DEFAULT_ANGLE_CENTRE_V;
  g_set.angMaxV        = DEFAULT_ANGLE_MAX_V;
  g_set.angMinV        = DEFAULT_ANGLE_MIN_V;
  g_set.angShortV      = DEFAULT_ANGLE_SHORT_V;
  g_set.angOpenV       = DEFAULT_ANGLE_OPEN_V;
  g_set.rudderAlarmDeg = DEFAULT_RUDDER_ALARM_DEG;
}

void settingsDefaultsMeter() {
  g_set.meterCentre = DEFAULT_METER_CENTRE;
  g_set.meterScale  = DEFAULT_METER_SCALE;
  g_set.meterDir    = DEFAULT_METER_DIR;
  g_set.meterLimit  = DEFAULT_METER_LIMIT;
}

void settingsDefaultsLevel() {
  for (int n = 1; n <= FLOAT_LEVELS; n++) {
    const float ohms = rai::defaultLevelOhms(n, FLOAT_LEVELS, FLOAT_SENSOR_MAX_OHMS,
                                             FLOAT_LOW_OHMS_IS_EMPTY != 0);
    g_set.levelV[n - 1] = rai::floatOhmsToVolts(ohms, VDD_NOMINAL_V, FLOAT_PULLUP_OHMS);
  }
  g_set.floatShortV   = DEFAULT_FLOAT_SHORT_V;
  g_set.floatOpenV    = DEFAULT_FLOAT_OPEN_V;
  g_set.lowLevelAlarm = DEFAULT_LOW_LEVEL_ALARM;
}

void settingsDefaultsAll() {
  memset(&g_set, 0, sizeof(g_set));
  g_set.magic   = SETTINGS_MAGIC;
  g_set.version = SETTINGS_VERSION;
  settingsDefaultsAngle();
  settingsDefaultsMeter();
  settingsDefaultsLevel();
  g_set.ratioOn    = DEFAULT_RATIO_ON;
  g_set.monMs      = DEFAULT_MON_MS;
  g_set.buzOnMs    = DEFAULT_BUZZER_ON_MS;
  g_set.buzOffMs   = DEFAULT_BUZZER_OFF_MS;
  g_set.buzEnabled = DEFAULT_BUZZER_ENABLED;
}

bool settingsLoad() {
  Preferences p;
  Settings tmp;
  bool ok = false;
  if (p.begin(NVS_NAMESPACE, true)) {
    if (p.getBytesLength(NVS_KEY) == sizeof(Settings) &&
        p.getBytes(NVS_KEY, &tmp, sizeof(Settings)) == sizeof(Settings) &&
        tmp.magic == SETTINGS_MAGIC && tmp.version == SETTINGS_VERSION &&
        tmp.crc == settingsCrc(tmp)) {
      g_set = tmp;
      ok = true;
    }
    p.end();
  }
  if (!ok) settingsDefaultsAll();
  return ok;
}

bool settingsSave() {
  g_set.magic   = SETTINGS_MAGIC;
  g_set.version = SETTINGS_VERSION;
  g_set.crc     = settingsCrc(g_set);
  Preferences p;
  if (!p.begin(NVS_NAMESPACE, false)) return false;
  const size_t n = p.putBytes(NVS_KEY, &g_set, sizeof(Settings));
  p.end();
  return n == sizeof(Settings);
}

rai::PointerMap settingsPointerMap() {
  rai::PointerMap m;
  m.centre = g_set.meterCentre;
  m.scale  = g_set.meterScale;
  m.dir    = g_set.meterDir >= 0 ? 1 : -1;
  m.limit  = g_set.meterLimit;
  return m;
}
