// Host test: the RAI Configurator's sscanf patterns against lines produced with
// the firmware's own printf formats (copied verbatim from console.cpp; the
// FW_* strings are checked to still exist in console.cpp by run_tests.sh).
//   g++ -std=c++11 -Wall -I../tools/RaiConfigurator test_configurator_parse.cpp
#include <cmath>
#include <cstdio>
#include <cstring>
#include "parse_patterns.h"

#define FW_RUDDER_CAL  "  Rudder cal: CENTRE %.4f V | MAX(+%.0f) %.4f V | MIN(-%.0f) %.4f V\n"
#define FW_RUDDER_WIRE "  Rudder wire fault: SHORT < %.3f V, OPEN > %.3f V   over-limit alarm > %.1f deg\n"
#define FW_METER       "  Meter: centre %.1f  scale %.2f  dir %+d  limit %.1f deg\n"
#define FW_LEVEL_ROW   "  %3d   %.4f  %7.1f   %3d %%%s\n"
#define FW_FLOAT_WIRE  "  Wire fault: SHORT < %.3f V, OPEN > %.3f V   low-level alarm at level <= %u%s\n"
#define FW_LEVEL_SET   "LEVEL %d %s = %.4f V (~%.1f ohm)\n"
#define FW_SUPPLY      "Supply AIN3 %.4f V   GND AIN2 %.4f V   ratio %s   ADC %s\n"
#define FW_SENSOR      "  Sensor %.4f V (~%.1f deg sensor)   rudder %+.2f deg   shown %+.1f deg   mode %s\n"
#define FW_FLOAT       "  Float %.4f V (~%.1f ohm)   level %d/%d   %d %%%s\n"
#define FW_BUZ_STATUS  "BUZZER  %s   ON %lu ms / OFF %lu ms\n"
#define FW_BUZ_SHOW    "Buzzer %s: ON %lu ms, OFF %lu ms (repeats while an alarm is active)\n"
#define FW_UPTIME      "Uptime %lu s   HMI %s (%lu ms)   last HMI event: %s\n"
#define FW_RATIO_Q     "Ratio correction is %s\n"
#define FW_RATIO_SET   "Ratiometric correction %s (re-check calibration after changing this)\n"

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)
#define NEAR(a, b) CHECK(std::fabs((double)(a) - (double)(b)) < 1e-3)

// strip leading white space like the configurator's trim()
static const char* t(const char* s) { while (*s == ' ' || *s == '\t') s++; return s; }

int main() {
  char L[256];
  float a, b, c;
  int n, m, p;
  unsigned long u1, u2;
  char w[32];

  snprintf(L, sizeof L, FW_RUDDER_CAL, 1.6512, 45.0, 2.0633, 45.0, 1.2371);
  CHECK(sscanf(t(L), PAT_RUDDER_CAL, &a, &b, &c) == 3); NEAR(a, 1.6512); NEAR(b, 2.0633); NEAR(c, 1.2371);

  snprintf(L, sizeof L, FW_RUDDER_WIRE, 0.1, 3.2, 48.0);
  CHECK(sscanf(t(L), PAT_RUDDER_WIRE, &a, &b, &c) == 3); NEAR(a, 0.1); NEAR(b, 3.2); NEAR(c, 48);

  snprintf(L, sizeof L, FW_METER, 0.0, 2.0, -1, 45.0);
  CHECK(sscanf(t(L), PAT_METER, &a, &b, &n, &c) == 4); NEAR(a, 0); NEAR(b, 2); CHECK(n == -1); NEAR(c, 45);
  snprintf(L, sizeof L, FW_METER, 0.0, 2.0, 1, 45.0);
  CHECK(sscanf(t(L), PAT_METER, &a, &b, &n, &c) == 4); CHECK(n == 1);

  snprintf(L, sizeof L, FW_LEVEL_ROW, 7, 0.5180, 95.0, 50, "   <== now");
  CHECK(sscanf(t(L), PAT_LEVEL_ROW, &n, &a, &b, &m) == 4); CHECK(n == 7); NEAR(a, 0.518); CHECK(m == 50);
  CHECK(strstr(L, "<== now") != nullptr);
  snprintf(L, sizeof L, FW_LEVEL_ROW, 13, 0.8957, 190.0, 100, "");
  CHECK(sscanf(t(L), PAT_LEVEL_ROW, &n, &a, &b, &m) == 4); CHECK(n == 13); NEAR(a, 0.8957);
  // the table header and the MON line must NOT look like a level row
  CHECK(sscanf(t("  Level  Volts    ~Ohms   Percent"), PAT_LEVEL_ROW, &n, &a, &b, &m) != 4);
  CHECK(sscanf(t("[MON] V0=1.7200 rud= +8.73 z0= 17 n0= +9"), PAT_LEVEL_ROW, &n, &a, &b, &m) != 4);

  snprintf(L, sizeof L, FW_FLOAT_WIRE, 0.010, 1.5, 2u, "");
  CHECK(sscanf(t(L), PAT_FLOAT_WIRE, &a, &b, &n) == 3); NEAR(a, 0.01); NEAR(b, 1.5); CHECK(n == 2);
  snprintf(L, sizeof L, FW_FLOAT_WIRE, 0.010, 1.5, 0u, " (off)");
  CHECK(sscanf(t(L), PAT_FLOAT_WIRE, &a, &b, &n) == 3); CHECK(n == 0);

  snprintf(L, sizeof L, FW_LEVEL_SET, 5, "recorded", 0.3650, 63.3);
  CHECK(sscanf(t(L), PAT_LEVEL_SET, &n, w, &a) == 3); CHECK(n == 5); NEAR(a, 0.365);

  snprintf(L, sizeof L, FW_SUPPLY, 3.3012, 0.0004, "ON", "OK");
  CHECK(sscanf(t(L), PAT_SUPPLY, &a, &b, w) == 3); NEAR(a, 3.3012); CHECK(strcmp(w, "ON") == 0);

  snprintf(L, sizeof L, FW_SENSOR, 1.72, 187.6, 7.63, 7.6, "AUTO");
  CHECK(sscanf(t(L), PAT_SENSOR, &a, &b, &c) == 3); NEAR(a, 1.72); NEAR(c, 7.63);
  snprintf(L, sizeof L, FW_SENSOR, 1.30, 141.8, -38.18, -38.2, "AUTO");
  CHECK(sscanf(t(L), PAT_SENSOR, &a, &b, &c) == 3); NEAR(c, -38.18);

  snprintf(L, sizeof L, FW_FLOAT, 0.518, 95.0, 7, 13, 50, "");
  CHECK(sscanf(t(L), PAT_FLOAT, &a, &b, &n, &m, &p) == 5); CHECK(n == 7 && m == 13 && p == 50);

  snprintf(L, sizeof L, FW_BUZ_STATUS, "enabled", 1000ul, 2000ul);
  CHECK(sscanf(t(L), PAT_BUZZER_STATUS, w, &u1, &u2) == 3); CHECK(u1 == 1000 && u2 == 2000); CHECK(w[0] == 'e');
  snprintf(L, sizeof L, FW_BUZ_SHOW, "DISABLED", 500ul, 1500ul);
  CHECK(sscanf(t(L), PAT_BUZZER_SHOW, w, &u1, &u2) == 3); CHECK(u1 == 500 && u2 == 1500); CHECK(strcmp(w, "DISABLED") == 0);

  snprintf(L, sizeof L, FW_UPTIME, 42ul, "LIVE", 34000ul, "live: boot timer");
  CHECK(sscanf(t(L), PAT_UPTIME, &u1, w) == 2); CHECK(strcmp(w, "LIVE") == 0);
  snprintf(L, sizeof L, FW_UPTIME, 3ul, "BOOT-SYNC (sending defaults)", 3000ul, "sync: power-on");
  CHECK(sscanf(t(L), PAT_UPTIME, &u1, w) == 2); CHECK(strcmp(w, "BOOT-SYNC") == 0);

  snprintf(L, sizeof L, FW_RATIO_Q, "OFF");
  CHECK(sscanf(t(L), PAT_RATIO_QUERY, w) == 1); CHECK(strcmp(w, "OFF") == 0);
  snprintf(L, sizeof L, FW_RATIO_SET, "ON");
  CHECK(sscanf(t(L), PAT_RATIO_SET, w) == 1); CHECK(strcmp(w, "ON") == 0);

  CHECK(sscanf("Monitor every 500 ms", PAT_MON_EVERY, &u1) == 1); CHECK(u1 == 500);

  std::printf("%d checks, %d failures\n", checks, fails);
  return fails ? 1 : 0;
}
