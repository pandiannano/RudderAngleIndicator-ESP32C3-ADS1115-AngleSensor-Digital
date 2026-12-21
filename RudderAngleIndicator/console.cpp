// =============================================================================
//  console.cpp  -  USB serial command interpreter (115200 baud, line based)
//  Commands are case-insensitive. Type HELP for the list.
// =============================================================================
#include "console.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "rai_logic.h"
#include "settings.h"
#include "hmi.h"
#include "app.h"

namespace {

char s_line[96];
size_t s_len = 0;
uint32_t s_lastMon = 0;

// ---------------------------------------------------------------- helpers
const char* tok[6];
int ntok = 0;

void tokenize(char* s) {
  ntok = 0;
  for (char* p = strtok(s, " \t,="); p && ntok < 6; p = strtok(nullptr, " \t,=")) tok[ntok++] = p;
}

bool is(int i, const char* w) { return i < ntok && strcmp(tok[i], w) == 0; }

bool parseFloat(int i, float& out) {
  if (i >= ntok) return false;
  char* end;
  out = strtof(tok[i], &end);
  return end != tok[i] && *end == 0;
}

bool parseInt(int i, long& out) {
  if (i >= ntok) return false;
  char* end;
  out = strtol(tok[i], &end, 10);
  return end != tok[i] && *end == 0;
}

void ok()  { Serial.println(F("OK")); }
void err(const __FlashStringHelper* m) { Serial.print(F("ERROR: ")); Serial.println(m); }

void saveAndReport() {
  if (settingsSave()) Serial.println(F("Saved to flash."));
  else Serial.println(F("ERROR: flash save failed!"));
}

bool adcReady(uint8_t ch) {
  if (!g_app.adcOk || !g_app.ch[ch].valid || g_app.ch[ch].ringCount < CAPTURE_AVG_SAMPLES / 2) {
    err(F("no valid ADC data on this channel (check ADS1115 / wiring)"));
    return false;
  }
  return true;
}

// ---------------------------------------------------------------- printing
void printPointerMap() {
  const rai::PointerMap m = settingsPointerMap();
  Serial.printf("  Meter: centre %.1f  scale %.2f  dir %+d  limit %.1f deg\n",
                m.centre, m.scale, m.dir, m.limit);
  Serial.printf("  Left  mapping (z0/z1): %+.0f deg -> %.0f ,  0 deg -> %.0f\n",
                -m.limit, rai::wrap360(rai::leftMinOut(m)), rai::leftZeroOut(m) > 360 ? rai::wrap360(rai::leftZeroOut(m)) : rai::leftZeroOut(m));
  Serial.printf("  Right mapping (z0/z1):   0 deg -> %.0f , %+.0f deg -> %.0f\n",
                rai::wrap360(rai::rightZeroOut(m)), m.limit, rai::wrap360(rai::rightMaxOut(m)));
}

void printPointer2Map() {
  const rai::Pointer2Map m = settingsPointer2Map();
  Serial.printf("  Meter2: left %.1f  zero %.1f  right %.1f  span %.0f deg\n", m.leftEnd, m.zero, m.rightEnd, m.span);
  Serial.printf("  Pointer 2 (z1): %+.0f deg -> %d ,  0 deg -> %d ,  %+.0f deg -> %d\n", -m.span,
                rai::pointerToVal(rai::rudderToPointer2(-m.span, m)), rai::pointerToVal(rai::rudderToPointer2(0, m)),
                m.span, rai::pointerToVal(rai::rudderToPointer2(m.span, m)));
}

void printAngleCal() {
  Serial.printf("  Rudder cal: CENTRE %.4f V | MAX(+%.0f) %.4f V | MIN(-%.0f) %.4f V\n",
                g_set.angCentreV, CAL_RUDDER_DEG, g_set.angMaxV, CAL_RUDDER_DEG, g_set.angMinV);
  Serial.printf("  Rudder wire fault: SHORT < %.3f V, OPEN > %.3f V   over-limit alarm > %.1f deg\n",
                g_set.angShortV, g_set.angOpenV, g_set.rudderAlarmDeg);
  const bool maxUp = g_set.angMaxV > g_set.angCentreV;
  const bool minDown = g_set.angMinV < g_set.angCentreV;
  if (maxUp != minDown) Serial.println(F("  WARNING: MAX and MIN are on the same side of CENTRE - recalibrate!"));
}

void printLevels() {
#if FEATURE_OIL_LEVEL
  Serial.println(F("  Level  Volts    ~Ohms   Percent"));
  for (int n = 1; n <= FLOAT_LEVELS; n++) {
    const float v = g_set.levelV[n - 1];
    Serial.printf("  %3d   %.4f  %7.1f   %3d %%%s\n", n, v,
                  rai::floatVoltsToOhms(v, VDD_NOMINAL_V, FLOAT_PULLUP_OHMS),
                  rai::levelToPercent(n, FLOAT_LEVELS), (g_app.level == n) ? "   <== now" : "");
  }
  Serial.printf("  Wire fault: SHORT < %.3f V, OPEN > %.3f V   low-level alarm at level <= %u%s\n",
                g_set.floatShortV, g_set.floatOpenV, g_set.lowLevelAlarm,
                g_set.lowLevelAlarm ? "" : " (off)");
  if (!rai::tableMonotonic(g_set.levelV, FLOAT_LEVELS))
    Serial.println(F("  WARNING: level voltages are not in order - check the calibration!"));
#else
  Serial.println(F("  Oil level function is disabled in this build (Option 1)."));
#endif
}

const char* hmiStateName() { return g_hmi.live() ? "LIVE" : "BOOT-SYNC (sending defaults)"; }

const char* modeName() {
  switch (g_app.mode) {
    case DisplayMode::TestFixed: return "TEST GUI";
    case DisplayMode::Sweep:     return "SWEEP";
    default:                     return "AUTO";
  }
}

void printRaw() {
  static const char* names[4] = {"AIN0 angle", "AIN1 float", "AIN2 GND  ", "AIN3 VDD  "};
  Serial.printf("ADS1115 %s, %lu errors, ratio %s\n", g_app.adcOk ? "OK" : "NOT RESPONDING",
                (unsigned long)g_app.adcErrors, g_set.ratioOn ? "ON" : "OFF");
  for (int i = 0; i < 4; i++) {
#if !FEATURE_OIL_LEVEL
    if (i == CH_FLOAT) { Serial.printf("  %s : (not used in this build)\n", names[i]); continue; }
#endif
    const ChannelData& d = g_app.ch[i];
    if (!d.valid) { Serial.printf("  %s : no data\n", names[i]); continue; }
    Serial.printf("  %s : raw %6d cnt  %.4f V   corrected %.4f V   filtered %.4f V   avg %.4f V\n",
                  names[i], d.rawCounts, d.rawV, d.v, d.filtV, d.ringAvg());
  }
}

void printAlarms() {
  int n = 0;
  for (auto& a : g_alarms) {
    if (!a.active) continue;
    Serial.printf("  ALARM: %s%s\n", a.text, a.acked ? " (acknowledged)" : "");
    n++;
  }
  if (!n) Serial.println(F("  No active alarms."));
}

void printStatus() {
  const ChannelData& a = g_app.ch[CH_ANGLE];
  Serial.println(F("------------------------------ STATUS ------------------------------"));
  Serial.printf("Firmware %s   %s\n", FIRMWARE_VERSION, BUILD_OPTION_NAME);
  Serial.printf("Uptime %lu s   HMI %s (%lu ms)   last HMI event: %s\n",
                (unsigned long)(millis() / 1000), hmiStateName(),
                (unsigned long)g_hmi.msInState(millis()), g_hmi.lastEvent());
  Serial.printf("Supply AIN3 %.4f V   GND AIN2 %.4f V   ratio %s   ADC %s\n",
                g_app.ch[CH_VDD].filtV, g_app.ch[CH_GND].filtV,
                g_set.ratioOn ? "ON" : "OFF", g_app.adcOk ? "OK" : "FAULT");
  Serial.println(F("RUDDER"));
  Serial.printf("  Sensor %.4f V (~%.1f deg sensor)   rudder %+.2f deg   shown %+.1f deg   mode %s\n",
                a.filtV, rai::voltsToSensorDeg(a.filtV, VDD_NOMINAL_V, SENSOR_FULL_SCALE_DEG),
                g_app.rudderDeg, g_app.shownDeg, modeName());
  Serial.printf("  HMI  z0=%d  z1=%d  n0=%d\n", g_app.z0, g_app.z1, g_app.n0);
  printAngleCal();
  printPointerMap();
  printPointer2Map();
#if FEATURE_OIL_LEVEL
  const ChannelData& f = g_app.ch[CH_FLOAT];
  Serial.println(F("HYDRAULIC OIL"));
  Serial.printf("  Float %.4f V (~%.1f ohm)   level %d/%d   %d %%%s\n", f.filtV, g_app.floatOhms,
                g_app.level, FLOAT_LEVELS, g_app.percent, g_app.oilFaultNow ? "   WIRE FAULT" : "");
  printLevels();
#else
  Serial.println(F("HYDRAULIC OIL: disabled in this build (Option 1)"));
#endif
  Serial.printf("BUZZER  %s   ON %lu ms / OFF %lu ms\n", g_set.buzEnabled ? "enabled" : "DISABLED",
                (unsigned long)g_set.buzOnMs, (unsigned long)g_set.buzOffMs);
  printAlarms();
  Serial.println(F("--------------------------------------------------------------------"));
}

void printMonLine() {
  Serial.printf("[MON] V0=%.4f rud=%+6.2f z0=%3d n0=%+3d", g_app.ch[CH_ANGLE].filtV, g_app.rudderDeg,
                g_app.z0, g_app.n0);
#if FEATURE_OIL_LEVEL
  Serial.printf(" | V1=%.4f R=%.1f L=%d %d%%", g_app.ch[CH_FLOAT].filtV, g_app.floatOhms,
                g_app.level, g_app.percent);
#endif
  Serial.printf(" | VDD=%.3f | HMI %s | alarms %d\n", g_app.ch[CH_VDD].filtV,
                g_hmi.live() ? "live" : "sync", alarmsActiveCount());
}

void printHelp() {
  Serial.println(F(
      "========================= COMMANDS =========================\n"
      "RUDDER CALIBRATION (put the sensor in position first)\n"
      "  CENTRE | CENTER | SET 0   record current position as 0   (sensor 180 deg)\n"
      "  MAX | SET +45             record current position as +45 (sensor 225 deg)\n"
      "  MIN | SET -45             record current position as -45 (sensor 135 deg)\n"
      "  ANGLE CENTRE|MAX|MIN <V>  type in a calibration voltage\n"
      "  ANGLE SHORTV|OPENV <V>    rudder sensor wire-fault thresholds\n"
      "  DEFAULTS ANGLE            restore default rudder calibration\n"
      "FLOAT SENSOR CALIBRATION (13 levels, 1 = empty, 13 = full)\n"
      "  LEVEL <n>                 record current float voltage as level n (1..13)\n"
      "  LEVEL <n> <V>             type in the voltage for level n\n"
      "  LEVELS                    list all level voltages\n"
      "  SHORTV <V> / OPENV <V>    wire fault thresholds\n"
      "  DEFAULTS LEVEL            restore default level table\n"
      "METER / GUI  (HMI pointers z0 + z1)\n"
      "  METER                     show the pointer mapping\n"
      "  METER CENTRE <deg>        pointer value for rudder 0 (default 0 = 360)\n"
      "  METER SCALE <x>           pointer deg per rudder deg (default 2.0)\n"
      "  METER DIR <1|-1>          reverse pointer direction\n"
      "  METER LIMIT <deg>         clamp displayed rudder angle (default 45)\n"
      "  DEFAULTS METER            restore default pointer mapping\n"
      "  METER2                    show the pointer 2 (z1, boat graphic) mapping\n"
      "  METER2 LEFT <val>         z1 value at -45 deg (default 45)\n"
      "  METER2 ZERO <val>         z1 value at 0 deg (default 0 = 360)\n"
      "  METER2 RIGHT <val>        z1 value at +45 deg (default 315)\n"
      "  DEFAULTS METER2           restore default pointer 2 mapping\n"
      "  HOME                      re-synchronise the HMI (re-send everything)\n"
      "  TEST GUI <deg>            show a fixed rudder angle -45..+45 (manual test)\n"
      "  SWEEP                     continuous full-scale sweep test\n"
      "  AUTO                      back to normal rudder tracking\n"
      "ALARMS / BUZZER (HMI built-in buzzer)\n"
      "  BUZZER                    show buzzer settings\n"
      "  BUZZER <on_ms> <off_ms>   set ON and OFF time, e.g. BUZZER 1000 2000\n"
      "  BUZZER ON <ms>            set ON time\n"
      "  BUZZER OFF <ms>           set OFF time\n"
      "  BUZZER ENABLE | DISABLE   switch the alarm buzzer on / off\n"
      "  BUZZER TEST               one beep with the current ON time\n"
      "  ACK                       silence the buzzer for the alarms active now\n"
      "  ALARM RUDDER <deg>        rudder over-limit alarm threshold (default 48)\n"
      "  ALARM LOWLEVEL <n>        low oil alarm at level <= n (0 = off, default 2)\n"
      "  ALARMS                    list active alarms\n"
      "GENERAL\n"
      "  STATUS | S                detailed status\n"
      "  RAW                       raw ADC pin voltages\n"
      "  MON ON|OFF|<ms>           periodic status line\n"
      "  RATIO ON|OFF              VDD (AIN3) ratiometric correction\n"
      "  SAVE | LOAD               store / reload settings (changes auto-save)\n"
      "  DEFAULTS ALL              factory defaults for everything\n"
      "  HELP | ?                  this list\n"
      "============================================================"));
}

// ---------------------------------------------------------------- rudder cal
void afterAngleCal() {
  printAngleCal();
  saveAndReport();
  appApplyMode(DisplayMode::Auto);
  appPushNow();
  Serial.printf("Rudder now %+.2f deg -> HMI z0=%d z1=%d n0=%d\n", g_app.rudderDeg, g_app.z0,
                g_app.z1, g_app.n0);
}

bool checkAngleVolt(float v) {
  if (v < g_set.angShortV || v > g_set.angOpenV) {
    Serial.printf("ERROR: %.4f V is inside the wire-fault zone (<%.3f or >%.3f V)\n", v,
                  g_set.angShortV, g_set.angOpenV);
    return false;
  }
  return true;
}

// which: 0 = centre, 1 = max (+45), -1 = min (-45); v < 0 -> capture
void setAngleCal(int which, float v) {
  const bool capture = v < 0;
  if (capture) {
    if (!adcReady(CH_ANGLE)) return;
    v = g_app.ch[CH_ANGLE].ringAvg();
  }
  if (!checkAngleVolt(v)) return;
  if (which != 0 && fabsf(v - g_set.angCentreV) < 0.05f) {
    Serial.printf("ERROR: %.4f V is too close to CENTRE (%.4f V). Move the rudder to %s45 deg first.\n",
                  v, g_set.angCentreV, which > 0 ? "+" : "-");
    return;
  }
  const char* name = which == 0 ? "CENTRE (0 deg)" : (which > 0 ? "MAX (+45 deg)" : "MIN (-45 deg)");
  if (which == 0) g_set.angCentreV = v;
  else if (which > 0) g_set.angMaxV = v;
  else g_set.angMinV = v;
  Serial.printf("%s %s = %.4f V\n", name, capture ? "recorded" : "set", v);
  afterAngleCal();
}

// ---------------------------------------------------------------- float cal
#if FEATURE_OIL_LEVEL
void setLevel(int n, float v) {
  const bool capture = v < 0;
  if (capture) {
    if (!adcReady(CH_FLOAT)) return;
    v = g_app.ch[CH_FLOAT].ringAvg();
  }
  if (v <= g_set.floatShortV || v >= g_set.floatOpenV) {
    Serial.printf("ERROR: %.4f V is inside the wire-fault zone (<=%.3f or >=%.3f V)\n", v,
                  g_set.floatShortV, g_set.floatOpenV);
    return;
  }
  g_set.levelV[n - 1] = v;
  Serial.printf("LEVEL %d %s = %.4f V (~%.1f ohm)\n", n, capture ? "recorded" : "set", v,
                rai::floatVoltsToOhms(v, VDD_NOMINAL_V, FLOAT_PULLUP_OHMS));
  if (!rai::tableMonotonic(g_set.levelV, FLOAT_LEVELS))
    Serial.println(F("NOTE: table not in order yet (fine while you are still calibrating)."));
  saveAndReport();
  appPushNow();
}
#endif

bool oilDisabled() {
#if FEATURE_OIL_LEVEL
  return false;
#else
  err(F("oil level function is disabled in this build (Option 1, see config.h)"));
  return true;
#endif
}

// ---------------------------------------------------------------- buzzer
void printBuzzer() {
  Serial.printf("Buzzer %s: ON %lu ms, OFF %lu ms (repeats while an alarm is active)\n",
                g_set.buzEnabled ? "ENABLED" : "DISABLED", (unsigned long)g_set.buzOnMs,
                (unsigned long)g_set.buzOffMs);
}

bool buzMsOk(long ms) {
  if (ms < BUZZER_MIN_MS || ms > BUZZER_MAX_MS) {
    Serial.printf("ERROR: time must be %d..%d ms\n", BUZZER_MIN_MS, BUZZER_MAX_MS);
    return false;
  }
  return true;
}

void afterBuzzer() {
  printBuzzer();
  saveAndReport();
  buzzerRestartCycle();   // new timing takes effect immediately
}

// ---------------------------------------------------------------- dispatcher
void handle(char* line) {
  for (char* p = line; *p; p++) *p = toupper((unsigned char)*p);
  tokenize(line);
  if (ntok == 0) return;
  float f;
  long l;

  // ---------- rudder calibration ----------
  if (is(0, "CENTRE") || is(0, "CENTER") || (is(0, "SET") && (is(1, "0") || is(1, "+0")))) {
    setAngleCal(0, -1);
  } else if (is(0, "MAX") || (is(0, "SET") && (is(1, "+45") || is(1, "45")))) {
    setAngleCal(1, -1);
  } else if (is(0, "MIN") || (is(0, "SET") && is(1, "-45"))) {
    setAngleCal(-1, -1);
  } else if (is(0, "ANGLE")) {
    if (!parseFloat(2, f)) { err(F("usage: ANGLE CENTRE|MAX|MIN|SHORTV|OPENV <volts>")); return; }
    if (f < 0 || f > 4.0f) { err(F("voltage must be 0..4.0 V")); return; }
    if (is(1, "CENTRE") || is(1, "CENTER")) setAngleCal(0, f);
    else if (is(1, "MAX")) setAngleCal(1, f);
    else if (is(1, "MIN")) setAngleCal(-1, f);
    else if (is(1, "SHORTV")) { g_set.angShortV = f; printAngleCal(); saveAndReport(); }
    else if (is(1, "OPENV"))  { g_set.angOpenV = f;  printAngleCal(); saveAndReport(); }
    else err(F("usage: ANGLE CENTRE|MAX|MIN|SHORTV|OPENV <volts>"));
  }

  // ---------- float calibration ----------
  else if (is(0, "LEVEL")) {
    if (oilDisabled()) return;
#if FEATURE_OIL_LEVEL
    if (!parseInt(1, l) || l < 1 || l > FLOAT_LEVELS) { err(F("usage: LEVEL <1..13> [volts]")); return; }
    if (ntok >= 3) {
      if (!parseFloat(2, f) || f < 0 || f > 2.1f) { err(F("voltage must be 0..2.1 V")); return; }
      setLevel((int)l, f);
    } else {
      setLevel((int)l, -1);
    }
#endif
  } else if (is(0, "LEVELS")) {
    if (oilDisabled()) return;
    printLevels();
  } else if (is(0, "SHORTV") || is(0, "OPENV")) {
    if (oilDisabled()) return;
    if (!parseFloat(1, f) || f < 0 || f > 2.1f) { err(F("usage: SHORTV|OPENV <volts 0..2.1>")); return; }
    if (is(0, "SHORTV")) g_set.floatShortV = f; else g_set.floatOpenV = f;
    printLevels();
    saveAndReport();
  }

  // ---------- defaults ----------
  else if (is(0, "DEFAULTS")) {
    if (is(1, "ANGLE"))      { settingsDefaultsAngle(); printAngleCal(); }
    else if (is(1, "LEVEL") || is(1, "LEVELS")) { settingsDefaultsLevel(); printLevels(); }
    else if (is(1, "METER")) { settingsDefaultsMeter(); printPointerMap(); }
    else if (is(1, "METER2")) { settingsDefaultsPointer2(); printPointer2Map(); }
    else if (is(1, "ALL"))   { settingsDefaultsAll(); Serial.println(F("All settings reset to factory defaults.")); }
    else { err(F("usage: DEFAULTS ANGLE|LEVEL|METER|METER2|ALL")); return; }
    saveAndReport();
    appPushNow();
  }

  // ---------- meter ----------
  else if (is(0, "METER")) {
    if (ntok == 1) { printPointerMap(); return; }
    if (!parseFloat(2, f)) { err(F("usage: METER CENTRE|SCALE|DIR|LIMIT <value>")); return; }
    if (is(1, "CENTRE") || is(1, "CENTER")) {
      if (f < 0 || f >= 360) { err(F("centre must be 0..359")); return; }
      g_set.meterCentre = f;
    } else if (is(1, "SCALE")) {
      if (f < 0.1f || f > 4.0f) { err(F("scale must be 0.1..4.0")); return; }
      g_set.meterScale = f;
    } else if (is(1, "DIR")) {
      if (f != 1 && f != -1) { err(F("dir must be 1 or -1")); return; }
      g_set.meterDir = (int8_t)f;
    } else if (is(1, "LIMIT")) {
      if (f < 5 || f > 90) { err(F("limit must be 5..90")); return; }
      g_set.meterLimit = f;
    } else { err(F("usage: METER CENTRE|SCALE|DIR|LIMIT <value>")); return; }
    printPointerMap();
    saveAndReport();
    appPushNow();
  } else if (is(0, "METER2")) {
    if (ntok == 1) { printPointer2Map(); return; }
    if (!parseFloat(2, f) || f < 0 || f > 360) { err(F("usage: METER2 LEFT|ZERO|RIGHT <0..360>")); return; }
    if (is(1, "LEFT")) g_p2.left = f;
    else if (is(1, "ZERO")) g_p2.zero = f;
    else if (is(1, "RIGHT")) g_p2.right = f;
    else { err(F("usage: METER2 LEFT|ZERO|RIGHT <0..360>")); return; }
    printPointer2Map();
    saveAndReport();
    appPushNow();
  } else if (is(0, "HOME")) {
    g_hmi.restartSync("HOME command");
    Serial.printf("HMI re-sync started: defaults for %d ms, then live values.\n", HMI_BOOT_TIME_MS);
  } else if (is(0, "TEST")) {
    const int i = is(1, "GUI") ? 2 : 1;
    const float lim = g_set.meterLimit;
    if (!parseFloat(i, f) || f < -lim || f > lim) {
      Serial.printf("ERROR: usage TEST GUI <deg>, deg = %.0f..%.0f\n", -lim, lim);
      return;
    }
    appApplyMode(DisplayMode::TestFixed, f);
    appPushNow();
    Serial.printf("TEST: rudder %+.1f deg -> z0=%d z1=%d n0=%d  (AUTO to exit)\n", f, g_app.z0,
                  g_app.z1, g_app.n0);
  } else if (is(0, "SWEEP")) {
    appApplyMode(DisplayMode::Sweep);
    Serial.println(F("SWEEP running: 0 -> +limit -> -limit -> 0 every 8 s (AUTO to exit)"));
  } else if (is(0, "AUTO")) {
    appApplyMode(DisplayMode::Auto);
    appPushNow();
    Serial.println(F("AUTO: normal rudder tracking."));
  }

  // ---------- buzzer / alarms ----------
  else if (is(0, "BUZZER") || is(0, "BUZ")) {
    if (ntok == 1) { printBuzzer(); return; }
    if (is(1, "ON") && ntok == 2)  { g_set.buzEnabled = true;  afterBuzzer(); return; }
    if (is(1, "OFF") && ntok == 2) { g_set.buzEnabled = false; afterBuzzer(); return; }
    if (is(1, "ENABLE"))  { g_set.buzEnabled = true;  afterBuzzer(); return; }
    if (is(1, "DISABLE")) { g_set.buzEnabled = false; afterBuzzer(); return; }
    if (is(1, "TEST")) {
      if (!g_hmi.live()) { err(F("HMI is still synchronising, try again in a moment")); return; }
      buzzerTest();
      ok();
      return;
    }
    if (is(1, "ON") || is(1, "OFF")) {
      if (!parseInt(2, l) || !buzMsOk(l)) return;
      if (is(1, "ON")) g_set.buzOnMs = (uint32_t)l; else g_set.buzOffMs = (uint32_t)l;
      afterBuzzer();
      return;
    }
    long on, off;
    if (parseInt(1, on) && parseInt(2, off) && buzMsOk(on) && buzMsOk(off)) {
      g_set.buzOnMs = (uint32_t)on;
      g_set.buzOffMs = (uint32_t)off;
      afterBuzzer();
      return;
    }
    err(F("usage: BUZZER <on_ms> <off_ms> | ON <ms> | OFF <ms> | ENABLE | DISABLE | TEST"));
  } else if (is(0, "ACK")) {
    alarmsAck();
    Serial.println(F("Alarms acknowledged - buzzer silenced until a new alarm occurs."));
  } else if (is(0, "ALARMS")) {
    printAlarms();
  } else if (is(0, "ALARM")) {
    if (is(1, "RUDDER") && parseFloat(2, f) && f > 0 && f <= 90) {
      g_set.rudderAlarmDeg = f;
      printAngleCal();
      saveAndReport();
    } else if (is(1, "LOWLEVEL") && parseInt(2, l) && l >= 0 && l <= FLOAT_LEVELS) {
      if (oilDisabled()) return;
      g_set.lowLevelAlarm = (uint8_t)l;
      printLevels();
      saveAndReport();
    } else {
      err(F("usage: ALARM RUDDER <deg 1..90> | ALARM LOWLEVEL <0..13>"));
    }
  }

  // ---------- general ----------
  else if (is(0, "STATUS") || is(0, "S")) {
    printStatus();
  } else if (is(0, "RAW")) {
    printRaw();
  } else if (is(0, "MON")) {
    if (is(1, "ON")) g_set.monMs = 1000;
    else if (is(1, "OFF")) g_set.monMs = 0;
    else if (parseInt(1, l) && l >= 0 && l <= 600000) g_set.monMs = (l > 0 && l < 100) ? 100 : (uint32_t)l;
    else { err(F("usage: MON ON|OFF|<ms>")); return; }
    Serial.printf("Monitor %s", g_set.monMs ? "every " : "OFF");
    if (g_set.monMs) Serial.printf("%lu ms", (unsigned long)g_set.monMs);
    Serial.println();
    saveAndReport();
  } else if (is(0, "RATIO")) {
    if (is(1, "ON")) g_set.ratioOn = true;
    else if (is(1, "OFF")) g_set.ratioOn = false;
    else { Serial.printf("Ratio correction is %s\n", g_set.ratioOn ? "ON" : "OFF"); return; }
    Serial.printf("Ratiometric correction %s (re-check calibration after changing this)\n",
                  g_set.ratioOn ? "ON" : "OFF");
    saveAndReport();
  } else if (is(0, "SAVE")) {
    saveAndReport();
  } else if (is(0, "LOAD")) {
    Serial.println(settingsLoad() ? "Settings reloaded from flash." : "No valid settings in flash - defaults applied.");
    appPushNow();
  } else if (is(0, "HELP") || is(0, "?")) {
    printHelp();
  } else {
    Serial.printf("Unknown command '%s' - type HELP\n", tok[0]);
  }
}

}  // namespace

void consoleBegin() { s_lastMon = millis(); }

void consoleLoop(uint32_t now) {
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (s_len) {
        s_line[s_len] = 0;
        Serial.print(F("> "));
        Serial.println(s_line);
        handle(s_line);
        s_len = 0;
      }
    } else if (c == 8 || c == 127) {
      if (s_len) s_len--;
    } else if (s_len < sizeof(s_line) - 1 && c >= 32) {
      s_line[s_len++] = (char)c;
    }
  }
  if (g_set.monMs && now - s_lastMon >= g_set.monMs) {
    s_lastMon = now;
    printMonLine();
  }
}
