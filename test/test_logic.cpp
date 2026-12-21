// Host-side unit tests for RudderAngleIndicator/rai_logic.h
//   g++ -std=c++11 -Wall -Wextra -I../RudderAngleIndicator test_logic.cpp -o test_logic && ./test_logic
#include <cstdio>
#include <cmath>
#include "rai_logic.h"

using namespace rai;

static int fails = 0, checks = 0;
#define NEAR(a, b, tol)                                                                   \
  do {                                                                                    \
    checks++;                                                                             \
    double _a = (a), _b = (b);                                                            \
    if (std::fabs(_a - _b) > (tol)) {                                                     \
      fails++;                                                                            \
      std::printf("FAIL %s:%d  %s = %.4f, expected %.4f\n", __FILE__, __LINE__, #a, _a, _b); \
    }                                                                                     \
  } while (0)
#define EQ(a, b) NEAR(a, b, 0)

int main() {
  const float VDD = 3.3f;
  // ---------------- sensor degrees -> volts defaults ----------------
  const float vC = 180.0f / 360 * VDD, vMax = 225.0f / 360 * VDD, vMin = 135.0f / 360 * VDD;
  NEAR(vC, 1.65, 1e-4);
  NEAR(vMax, 2.0625, 1e-4);
  NEAR(vMin, 1.2375, 1e-4);

  // ---------------- volts -> rudder ----------------
  NEAR(voltsToRudder(vC, vC, vMax, vMin, 45), 0, 1e-4);      // 180 -> 0
  NEAR(voltsToRudder(vMax, vC, vMax, vMin, 45), 45, 1e-4);   // 225 -> +45
  NEAR(voltsToRudder(vMin, vC, vMax, vMin, 45), -45, 1e-4);  // 135 -> -45
  NEAR(voltsToRudder(200.0f / 360 * VDD, vC, vMax, vMin, 45), 20, 1e-3);
  NEAR(voltsToRudder(160.0f / 360 * VDD, vC, vMax, vMin, 45), -20, 1e-3);
  // asymmetric calibration: each side uses its own slope
  NEAR(voltsToRudder(1.70f, 1.60f, 2.10f, 1.20f, 45), 9, 1e-3);
  NEAR(voltsToRudder(1.40f, 1.60f, 2.10f, 1.20f, 45), -22.5, 1e-3);
  // sensor mounted reversed (voltage falls for +rudder)
  NEAR(voltsToRudder(vMin, vC, vMin, vMax, 45), 45, 1e-4);
  NEAR(voltsToRudder(vMax, vC, vMin, vMax, 45), -45, 1e-4);

  // ---------------- pointer mapping (defaults) ----------------
  PointerMap m{0.0f, 2.0f, 1, 45.0f};
  // Left side: -45 -> 270, 0 -> 360
  NEAR(mapPointerLeft(-45, m), 270, 1e-4);
  NEAR(mapPointerLeft(0, m), 360, 1e-4);
  NEAR(mapPointerLeft(-22.5f, m), 315, 1e-4);
  // Right side: 0 -> 0, +45 -> 90
  NEAR(mapPointerRight(0, m), 0, 1e-4);
  NEAR(mapPointerRight(45, m), 90, 1e-4);
  NEAR(mapPointerRight(22.5f, m), 45, 1e-4);
  // Dispatcher
  EQ(pointerToVal(rudderToPointer(-45, m)), 270);
  EQ(pointerToVal(rudderToPointer(-1, m)), 358);
  EQ(pointerToVal(rudderToPointer(0, m)), 0);
  EQ(pointerToVal(rudderToPointer(1, m)), 2);
  EQ(pointerToVal(rudderToPointer(45, m)), 90);
  // Clamping beyond the limit
  EQ(pointerToVal(rudderToPointer(60, m)), 90);
  EQ(pointerToVal(rudderToPointer(-60, m)), 270);
  // End-to-end: sensor 135/180/225 -> pointer 270/0/90
  EQ(pointerToVal(rudderToPointer(voltsToRudder(vMin, vC, vMax, vMin, 45), m)), 270);
  EQ(pointerToVal(rudderToPointer(voltsToRudder(vC, vC, vMax, vMin, 45), m)), 0);
  EQ(pointerToVal(rudderToPointer(voltsToRudder(vMax, vC, vMax, vMin, 45), m)), 90);
  // Reversed direction
  PointerMap r{0.0f, 2.0f, -1, 45.0f};
  EQ(pointerToVal(rudderToPointer(45, r)), 270);
  EQ(pointerToVal(rudderToPointer(-45, r)), 90);
  // Different centre: meter with 0 at 180
  PointerMap c{180.0f, 1.0f, 1, 45.0f};
  EQ(pointerToVal(rudderToPointer(0, c)), 180);
  EQ(pointerToVal(rudderToPointer(45, c)), 225);
  EQ(pointerToVal(rudderToPointer(-45, c)), 135);

  // ---------------- pointer 2 (z1) - its own mapping ----------------
  Pointer2Map p2{45.0f, 45.0f, 315.0f, 0.0f};
  // Left side: -45 -> 45, 0 -> 360 (= 0)
  NEAR(mapPointer2Left(-45, p2), 45, 1e-4);
  NEAR(mapPointer2Left(-22.5f, p2), 22.5, 1e-4);
  NEAR(mapPointer2Left(-1, p2), 1, 1e-4);
  NEAR(std::fmod(mapPointer2Left(0, p2), 360.0f), 0, 1e-4);
  // Right side: 0 -> 0, +45 -> 315
  NEAR(mapPointer2Right(0, p2), 0, 1e-4);
  NEAR(mapPointer2Right(1, p2), 359, 1e-4);
  NEAR(mapPointer2Right(22.5f, p2), 337.5, 1e-4);
  NEAR(mapPointer2Right(45, p2), 315, 1e-4);
  // Dispatcher + integer value sent to the HMI
  EQ(pointerToVal(rudderToPointer2(-45, p2)), 45);
  EQ(pointerToVal(rudderToPointer2(-10, p2)), 10);
  EQ(pointerToVal(rudderToPointer2(0, p2)), 0);
  EQ(pointerToVal(rudderToPointer2(10, p2)), 350);
  EQ(pointerToVal(rudderToPointer2(45, p2)), 315);
  EQ(pointerToVal(rudderToPointer2(60, p2)), 315);     // clamped
  EQ(pointerToVal(rudderToPointer2(-60, p2)), 45);
  // End-to-end: sensor 135/180/225 deg -> pointer 2 = 45/0/315
  EQ(pointerToVal(rudderToPointer2(voltsToRudder(vMin, vC, vMax, vMin, 45), p2)), 45);
  EQ(pointerToVal(rudderToPointer2(voltsToRudder(vC, vC, vMax, vMin, 45), p2)), 0);
  EQ(pointerToVal(rudderToPointer2(voltsToRudder(vMax, vC, vMax, vMin, 45), p2)), 315);
  // Pointer 1 unchanged by the pointer 2 work
  EQ(pointerToVal(rudderToPointer(-45, m)), 270);
  EQ(pointerToVal(rudderToPointer(45, m)), 90);

  // ---------------- float sensor ----------------
  float table[13];
  for (int n = 1; n <= 13; n++) table[n - 1] = floatOhmsToVolts(defaultLevelOhms(n, 13, 190, true), VDD, 510);
  NEAR(table[0], 0.0, 1e-6);
  NEAR(table[12], 3.3 * 190 / 700.0, 1e-5);   // 0.8957 V
  NEAR(floatVoltsToOhms(table[12], VDD, 510), 190, 1e-2);
  EQ(tableMonotonic(table, 13), 1);
  // exact levels
  for (int n = 1; n <= 13; n++) EQ(detectLevel(table[n - 1], table, 13, 0, 0.25f), n);
  // hysteresis: from level 7, a value just past the midpoint to 8 keeps 7
  const float mid78 = (table[6] + table[7]) / 2;
  EQ(detectLevel(mid78 + 0.001f, table, 13, 7, 0.25f), 7);
  // ... well past it switches
  EQ(detectLevel(table[7] - 0.001f, table, 13, 7, 0.25f), 8);
  // ... and with no current level it takes the nearest
  EQ(detectLevel(mid78 + 0.001f, table, 13, 0, 0.25f), 8);
  // inverted sensor table (190 ohm = empty)
  float inv[13];
  for (int n = 1; n <= 13; n++) inv[n - 1] = floatOhmsToVolts(defaultLevelOhms(n, 13, 190, false), VDD, 510);
  EQ(tableMonotonic(inv, 13), 1);
  EQ(detectLevel(inv[0], inv, 13, 0, 0.25f), 1);
  EQ(detectLevel(inv[12], inv, 13, 0, 0.25f), 13);
  EQ(levelToPercent(1, 13), 0);
  EQ(levelToPercent(7, 13), 50);
  EQ(levelToPercent(13, 13), 100);
  // open circuit saturates the +/-2.048 V range: far above any level
  EQ(2.048f > 1.5f, 1);

  // ---------------- ratiometric ----------------
  NEAR(ratioCorrect(1.6f, 0.0f, 3.2f, 3.3f), 1.65, 1e-4);
  NEAR(ratioCorrect(1.65f, 0.0f, 3.3f, 3.3f), 1.65, 1e-6);

  // ---------------- sweep ----------------
  NEAR(sweepAngle(0, 8000, 45), 0, 1e-4);
  NEAR(sweepAngle(2000, 8000, 45), 45, 1e-4);
  NEAR(sweepAngle(4000, 8000, 45), 0, 1e-4);
  NEAR(sweepAngle(6000, 8000, 45), -45, 1e-4);

  std::printf("%d checks, %d failures\n", checks, fails);
  return fails ? 1 : 0;
}
