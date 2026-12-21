// =============================================================================
//  app.cpp  -  Sampling, processing, alarms, buzzer and display logic
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "rai_logic.h"
#include "ads1115.h"
#include "settings.h"
#include "hmi.h"
#include "app.h"
#include "console.h"

// On the ESP32-C3, GPIO20/21 (the HMI pins) are UART0's default pins. If the
// console "Serial" is not the native USB-CDC port it would fight the HMI.
#if defined(CONFIG_IDF_TARGET_ESP32C3) && !(defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT)
#error "Enable 'USB CDC On Boot' (Arduino IDE: Tools menu), or -DARDUINO_USB_CDC_ON_BOOT=1 (PlatformIO)"
#endif

AppState g_app;
static ADS1115 s_ads;

// Alarm texts shown in t0 (keep them short, ASCII)
Alarm g_alarms[AL_COUNT] = {
    Alarm("ADC (ADS1115) NOT RESPONDING"),
    Alarm("SUPPLY VOLTAGE LOW"),
    Alarm("SUPPLY VOLTAGE HIGH"),
    Alarm("ADC GND REFERENCE FAULT"),
    Alarm("RUDDER SENSOR OPEN CIRCUIT"),
    Alarm("RUDDER SENSOR SHORT CIRCUIT"),
    Alarm("RUDDER ANGLE OVER LIMIT"),
    Alarm("OIL SENSOR OPEN CIRCUIT"),
    Alarm("OIL SENSOR SHORT CIRCUIT"),
    Alarm("LOW HYDRAULIC OIL LEVEL"),
};

float ChannelData::ringAvg() const {
  if (!ringCount) return v;
  float s = 0;
  for (uint8_t i = 0; i < ringCount; i++) s += ring[i];
  return s / ringCount;
}

// =============================================================================
//  ADC sampling (non-blocking round robin)
// =============================================================================
#if FEATURE_OIL_LEVEL
static const uint8_t SCAN[] = {CH_ANGLE, CH_FLOAT, CH_ANGLE, CH_GND, CH_ANGLE, CH_VDD};
#else
static const uint8_t SCAN[] = {CH_ANGLE, CH_GND, CH_ANGLE, CH_VDD};
#endif
static uint8_t s_scanIdx = 0;
static bool s_convPending = false;
static uint32_t s_lastAdcRetry = 0;
static uint8_t s_consecErrors = 0;

static ADS1115::Pga pgaFor(uint8_t ch) {
  return ch == CH_FLOAT ? ADS1115::FSR_2V048 : ADS1115::FSR_4V096;
}

static bool vddPlausible() {
  const ChannelData& d = g_app.ch[CH_VDD];
  return d.valid && d.filtV > 2.8f && d.filtV < 3.8f;
}

static void onSample(uint8_t chn, float volts, int16_t counts) {
  ChannelData& d = g_app.ch[chn];
  const uint32_t nowUs = micros();
  const float dtMs = d.valid ? (nowUs - d.lastUs) / 1000.0f : 0.0f;
  d.lastUs = nowUs;
  d.rawV = volts;
  d.rawCounts = counts;
  d.samples++;

  float v = volts;
  if ((chn == CH_ANGLE || chn == CH_FLOAT) && g_set.ratioOn && vddPlausible()) {
    const float gnd = fabsf(g_app.ch[CH_GND].filtV) < GND_REF_MAX_V ? g_app.ch[CH_GND].filtV : 0.0f;
    v = rai::ratioCorrect(volts, gnd, g_app.ch[CH_VDD].filtV, VDD_NOMINAL_V);
  }
  d.v = v;

  float tau = 500;   // references
  if (chn == CH_ANGLE) tau = ANGLE_FILTER_TAU_MS;
  if (chn == CH_FLOAT) tau = FLOAT_FILTER_TAU_MS;
  if (!d.valid) d.filtV = v;
  else d.filtV += rai::emaAlpha(dtMs, tau) * (v - d.filtV);
  d.valid = true;

  d.ring[d.ringPos] = v;
  d.ringPos = (d.ringPos + 1) % CAPTURE_AVG_SAMPLES;
  if (d.ringCount < CAPTURE_AVG_SAMPLES) d.ringCount++;
}

static void adcLoop(uint32_t now) {
  if (!g_app.adcOk) {
    if (now - s_lastAdcRetry >= 1000) {
      s_lastAdcRetry = now;
      if (s_ads.begin(ADS1115_I2C_ADDR, &Wire, ADS_DATA_RATE_SPS)) {
        g_app.adcOk = true;
        s_consecErrors = 0;
        s_convPending = false;
      }
    }
    return;
  }

  bool err = false;
  if (!s_convPending) {
    if (s_ads.start(SCAN[s_scanIdx], pgaFor(SCAN[s_scanIdx]))) s_convPending = true;
    else err = true;
  } else if ((int32_t)(micros() - s_ads.earliestReadyUs()) >= 0) {
    if (s_ads.ready()) {
      float v; int16_t raw;
      if (s_ads.read(v, raw)) {
        onSample(SCAN[s_scanIdx], v, raw);
        s_consecErrors = 0;
      } else {
        err = true;
      }
      s_convPending = false;
      s_scanIdx = (s_scanIdx + 1) % sizeof(SCAN);
    } else if ((uint32_t)(micros() - s_ads.earliestReadyUs()) > 50000) {
      err = true;           // conversion never finished
      s_convPending = false;
    }
  }

  if (err) {
    g_app.adcErrors++;
    if (++s_consecErrors >= 5) {
      g_app.adcOk = false;
      s_lastAdcRetry = now;
      for (auto& c : g_app.ch) { c.valid = false; c.ringCount = 0; }
    }
  }
}

// =============================================================================
//  Processing: rudder angle, oil level
// =============================================================================
static float s_lastGoodRudder = 0;

static void processRudder() {
  const ChannelData& a = g_app.ch[CH_ANGLE];
  if (!a.valid) return;
  g_app.angleFaultNow = (a.filtV < g_set.angShortV) || (a.filtV > g_set.angOpenV);
  if (!g_app.angleFaultNow) {
    s_lastGoodRudder = rai::voltsToRudder(a.filtV, g_set.angCentreV, g_set.angMaxV,
                                          g_set.angMinV, CAL_RUDDER_DEG);
  }
  g_app.rudderDeg = s_lastGoodRudder;   // a wire fault freezes the last good value
}

#if FEATURE_OIL_LEVEL
static void processOil() {
  const ChannelData& f = g_app.ch[CH_FLOAT];
  if (!f.valid) return;
  const float fast = f.ringAvg();                 // ~0.7 s average for fault detection
  g_app.oilFaultNow = (fast < g_set.floatShortV) || (fast > g_set.floatOpenV);
  const float vdd = (g_set.ratioOn || !g_app.ch[CH_VDD].valid) ? VDD_NOMINAL_V : g_app.ch[CH_VDD].filtV;
  g_app.floatOhms = rai::floatVoltsToOhms(f.filtV, vdd, FLOAT_PULLUP_OHMS);
  if (g_app.oilFaultNow) {
    g_app.level = 0;
    g_app.percent = 0;
    return;
  }
  g_app.level = rai::detectLevel(f.filtV, g_set.levelV, FLOAT_LEVELS, g_app.level,
                                 FLOAT_LEVEL_HYSTERESIS);
  g_app.percent = rai::levelToPercent(g_app.level, FLOAT_LEVELS);
}
#endif

// =============================================================================
//  Alarms
// =============================================================================
static uint32_t s_bootMs = 0;

int alarmsActiveCount() {
  int n = 0;
  for (auto& a : g_alarms) n += a.active ? 1 : 0;
  return n;
}

void alarmsAck() {
  for (auto& a : g_alarms) if (a.active) a.acked = true;
}

static void setCond(AlarmId id, bool c) { g_alarms[id].cond = c; }

static void alarmsLoop(uint32_t now) {
  // Let the filters settle before judging anything
  if (now - s_bootMs < 1000) return;

  const ChannelData& vdd = g_app.ch[CH_VDD];
  const ChannelData& gnd = g_app.ch[CH_GND];
  const bool adc = g_app.adcOk;

  setCond(AL_ADC_FAIL, !adc);
  setCond(AL_VDD_LOW,  adc && vdd.valid && vdd.filtV < VDD_MIN_OK_V);
  setCond(AL_VDD_HIGH, adc && vdd.valid && vdd.filtV > VDD_MAX_OK_V);
  setCond(AL_GND_REF,  adc && gnd.valid && fabsf(gnd.filtV) > GND_REF_MAX_V);

  const ChannelData& a = g_app.ch[CH_ANGLE];
  setCond(AL_ANGLE_OPEN,  adc && a.valid && a.filtV > g_set.angOpenV);
  setCond(AL_ANGLE_SHORT, adc && a.valid && a.filtV < g_set.angShortV);
  setCond(AL_RUDDER_LIMIT, adc && a.valid && !g_app.angleFaultNow &&
                           fabsf(g_app.rudderDeg) > g_set.rudderAlarmDeg);

#if FEATURE_OIL_LEVEL
  const ChannelData& f = g_app.ch[CH_FLOAT];
  const float fast = f.ringAvg();
  setCond(AL_OIL_OPEN,  adc && f.valid && fast > g_set.floatOpenV);
  setCond(AL_OIL_SHORT, adc && f.valid && fast < g_set.floatShortV);
  setCond(AL_OIL_LOW,   adc && f.valid && !g_app.oilFaultNow && g_set.lowLevelAlarm > 0 &&
                        g_app.level > 0 && g_app.level <= g_set.lowLevelAlarm);
#endif

  for (auto& al : g_alarms) {
    if (al.cond == al.active) { al.changedAt = now; continue; }
    const uint32_t need = al.cond ? ALARM_SET_DELAY_MS : ALARM_CLEAR_DELAY_MS;
    if (now - al.changedAt >= need) {
      al.active = al.cond;
      al.changedAt = now;
      if (al.active) {
        al.acked = false;
        Serial.printf("ALARM  : %s\n", al.text);
        buzzerRestartCycle();
      } else {
        Serial.printf("CLEARED: %s\n", al.text);
      }
    }
  }
}

// =============================================================================
//  Buzzer: HMI "beep <ms>" repeated every ON+OFF while an un-acked alarm is active
// =============================================================================
static uint32_t s_buzCycleStart = 0;
static bool s_buzRunning = false;

void buzzerRestartCycle() { s_buzRunning = false; }

void buzzerTest() { g_hmi.beep(g_set.buzOnMs); }

static void buzzerLoop(uint32_t now) {
  bool want = g_set.buzEnabled && g_hmi.live();
  if (want) {
    bool anyUnacked = false;
    for (auto& a : g_alarms) if (a.active && !a.acked) anyUnacked = true;
    want = anyUnacked;
  }
  if (!want) { s_buzRunning = false; return; }

  if (!s_buzRunning || now - s_buzCycleStart >= g_set.buzOnMs + g_set.buzOffMs) {
    s_buzRunning = true;
    s_buzCycleStart = now;
    g_hmi.beep(g_set.buzOnMs);
  }
}

// =============================================================================
//  Display
// =============================================================================
static uint32_t s_textRotateAt = 0;
static uint8_t s_textIdx = 0;

void appApplyMode(DisplayMode m, float testDeg) {
  g_app.mode = m;
  g_app.testDeg = testDeg;
  g_app.sweepStart = millis();
}

static void updateDisplay(uint32_t now) {
  const rai::PointerMap pm = settingsPointerMap();

  // ---- rudder ----
  float deg = g_app.rudderDeg;
  if (g_app.mode == DisplayMode::TestFixed) deg = g_app.testDeg;
  if (g_app.mode == DisplayMode::Sweep) deg = rai::sweepAngle(now - g_app.sweepStart, 8000, pm.limit);
  deg = rai::clampf(deg, -pm.limit, pm.limit);
  g_app.shownDeg = deg;

  g_app.z0 = rai::pointerToVal(rai::rudderToPointer(deg, pm));
#if POINTER2_SAME_AS_POINTER1
  g_app.z1 = g_app.z0;                       // pointer 2 = identical mapping
#else
  {
    static const rai::Pointer2Map p2 = {P2_RUDDER_SPAN_DEG, P2_LEFT_END_OUT, P2_RIGHT_END_OUT, P2_ZERO_OUT};
    g_app.z1 = rai::pointerToVal(rai::rudderToPointer2(deg, p2));   // pointer 2: own mapping
  }
#endif
  g_app.n0 = (int)lroundf(deg);
  g_hmi.setRudder(g_app.z0, g_app.z1, g_app.n0);
  g_hmi.setBootPointer(rai::pointerToVal(rai::rudderToPointer(0, pm)));

  // ---- oil ----
#if FEATURE_OIL_LEVEL
#if N1_SHOWS_PERCENT
  g_hmi.setOil(g_app.percent, g_app.percent);
#else
  g_hmi.setOil(g_app.level, g_app.percent);
#endif
#endif

  // ---- t0 text: rotate through active alarms ----
  int idx[AL_COUNT];
  int n = 0;
  for (int i = 0; i < AL_COUNT; i++) if (g_alarms[i].active) idx[n++] = i;
  if (n > 0) {
    if (now >= s_textRotateAt) {
      s_textIdx++;
      s_textRotateAt = now + T0_ROTATE_MS;
    }
    g_hmi.setText(g_alarms[idx[s_textIdx % n]].text, T0_COLOUR_ALARM);
  } else if (g_app.mode == DisplayMode::TestFixed) {
    char b[32];
    snprintf(b, sizeof(b), "TEST MODE %+d DEG", (int)lroundf(g_app.testDeg));
    g_hmi.setText(b, T0_COLOUR_INFO);
  } else if (g_app.mode == DisplayMode::Sweep) {
    g_hmi.setText("SWEEP TEST", T0_COLOUR_INFO);
  } else {
    g_hmi.setText(T0_OK_TEXT, T0_COLOUR_OK);
  }
}

void appPushNow() {
  processRudder();
#if FEATURE_OIL_LEVEL
  processOil();
#endif
  updateDisplay(millis());
  g_hmi.forceRefresh();
}

// =============================================================================
//  Entry points (called from RudderAngleIndicator.ino)
// =============================================================================
void appSetup() {
  Serial.begin(CONSOLE_BAUD);
  g_hmi.begin();                 // start HMI sync immediately (it boots in parallel)

  const bool loaded = settingsLoad();
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  g_app.adcOk = s_ads.begin(ADS1115_I2C_ADDR, &Wire, ADS_DATA_RATE_SPS);
  s_bootMs = millis();

  g_hmi.setBootPointer(rai::pointerToVal(rai::rudderToPointer(0, settingsPointerMap())));

  delay(300);   // give USB-CDC a moment so the banner is not lost
  Serial.println();
  Serial.println(F("=================================================="));
  Serial.println(F(" Digital Rudder Angle Indicator  fw " FIRMWARE_VERSION));
  Serial.println(F(" " BUILD_OPTION_NAME));
  Serial.println(F("=================================================="));
  Serial.printf("Settings : %s\n", loaded ? "loaded from flash" : "FACTORY DEFAULTS");
  Serial.printf("ADS1115  : %s\n", g_app.adcOk ? "found" : "NOT FOUND (retrying)");
  Serial.println(F("Type HELP for commands."));
  consoleBegin();
}

void appLoop() {
  const uint32_t now = millis();
  adcLoop(now);
  processRudder();
#if FEATURE_OIL_LEVEL
  processOil();
#endif
  alarmsLoop(now);
  updateDisplay(now);
  buzzerLoop(now);
  g_hmi.loop(now);
  consoleLoop(now);
}
