// =============================================================================
//  rai_logic.h  -  Pure maths (no Arduino dependencies, unit-tested on a PC)
// =============================================================================
#pragma once
#include <math.h>
#include <stdint.h>

namespace rai {

// Linear map with float arithmetic (Arduino's map() is integer only)
inline float mapRange(float x, float inMin, float inMax, float outMin, float outMax) {
  if (inMax == inMin) return outMin;
  return outMin + (x - inMin) * (outMax - outMin) / (inMax - inMin);
}

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// -----------------------------------------------------------------------------
//  Sensor voltage -> rudder angle
// -----------------------------------------------------------------------------
//  Piecewise-linear through the three calibration points:
//     vMin -> -calDeg,  vCentre -> 0,  vMax -> +calDeg
//  Each side has its own slope, so a sensor that is not perfectly linear or not
//  perfectly centred is still exact at all three points. Works whether the
//  sensor voltage rises or falls with positive rudder (vMax may be < vCentre).
//  Beyond the calibration points the slope of that side is extrapolated.
inline float voltsToRudder(float v, float vCentre, float vMax, float vMin, float calDeg) {
  const float dv = v - vCentre;
  const float dMax = vMax - vCentre;
  const float dMin = vMin - vCentre;
  if (dMax != 0.0f && (dv * dMax) >= 0.0f) return  calDeg * dv / dMax;   // + side
  if (dMin != 0.0f)                        return -calDeg * dv / dMin;   // - side
  return 0.0f;
}

// Ideal Hall-sensor reading in degrees (0..360) for information only
inline float voltsToSensorDeg(float v, float vdd, float fullScaleDeg) {
  return vdd > 0.0f ? v / vdd * fullScaleDeg : 0.0f;
}

// -----------------------------------------------------------------------------
//  Rudder angle -> HMI pointer value
// -----------------------------------------------------------------------------
//  Parameters (default: centre 0, scale 2, dir +1, limit 45) give
//    LEFT  side mapping:  -45 -> 270 ,  0 -> 360
//    RIGHT side mapping:    0 ->   0 , +45 ->  90
struct PointerMap {
  float centre;   // pointer value at rudder 0
  float scale;    // pointer degrees per rudder degree
  int   dir;      // +1 / -1
  float limit;    // rudder degrees at full deflection (and clamp)
};

inline float wrap360(float a) {
  while (a < 0.0f)   a += 360.0f;
  while (a > 360.0f) a -= 360.0f;
  return a;
}

// Left (negative) side end points
inline float leftZeroOut(const PointerMap& m) { return m.centre + 360.0f; }             // 360
inline float leftMinOut (const PointerMap& m) { return leftZeroOut(m) - m.dir * m.scale * m.limit; } // 270
// Right (positive) side end points
inline float rightZeroOut(const PointerMap& m) { return m.centre; }                     // 0
inline float rightMaxOut (const PointerMap& m) { return m.centre + m.dir * m.scale * m.limit; }     // 90

// Mapping function 1: left side, input -limit..0
inline float mapPointerLeft(float rudder, const PointerMap& m) {
  rudder = clampf(rudder, -m.limit, 0.0f);
  return wrap360(mapRange(rudder, -m.limit, 0.0f, leftMinOut(m), leftZeroOut(m)));
}

// Mapping function 2: right side, input 0..+limit
inline float mapPointerRight(float rudder, const PointerMap& m) {
  rudder = clampf(rudder, 0.0f, m.limit);
  return wrap360(mapRange(rudder, 0.0f, m.limit, rightZeroOut(m), rightMaxOut(m)));
}

// Dispatcher: picks the left or right mapping
inline float rudderToPointer(float rudder, const PointerMap& m) {
  return (rudder < 0.0f) ? mapPointerLeft(rudder, m) : mapPointerRight(rudder, m);
}

// -----------------------------------------------------------------------------
//  Rudder angle -> HMI pointer 2 (z1, boat graphic). Separate from pointer 1.
//    LEFT  side:  -45 -> 45 ,  0 -> 360 (= 0)
//    RIGHT side:    0 ->  0 , +45 -> 315
//  The pointer takes the short way across 0/360: -1 deg -> 1, +1 deg -> 359.
// -----------------------------------------------------------------------------
struct Pointer2Map {
  float span;       // rudder degrees at the end points (45)
  float leftEnd;    // pointer value at -span (45)
  float rightEnd;   // pointer value at +span (315)
  float zero;       // pointer value at 0 (0 = 360)
};

// Signed angular difference b - a, in -180..+180 (short way round the dial)
inline float shortDelta(float a, float b) {
  float d = b - a;
  while (d > 180.0f)  d -= 360.0f;
  while (d < -180.0f) d += 360.0f;
  return d;
}

// Pointer 2 mapping function 1: left side, input -span..0
inline float mapPointer2Left(float rudder, const Pointer2Map& m) {
  rudder = clampf(rudder, -m.span, 0.0f);
  const float t = (rudder + m.span) / m.span;                 // 0 at -span, 1 at 0
  float p = m.leftEnd + t * shortDelta(m.leftEnd, m.zero);
  while (p < 0.0f)    p += 360.0f;
  while (p >= 360.0f) p -= 360.0f;
  return p;
}

// Pointer 2 mapping function 2: right side, input 0..+span
inline float mapPointer2Right(float rudder, const Pointer2Map& m) {
  rudder = clampf(rudder, 0.0f, m.span);
  const float t = rudder / m.span;                            // 0 at 0, 1 at +span
  float p = m.zero + t * shortDelta(m.zero, m.rightEnd);
  while (p < 0.0f)    p += 360.0f;
  while (p >= 360.0f) p -= 360.0f;
  return p;
}

// Dispatcher for pointer 2
inline float rudderToPointer2(float rudder, const Pointer2Map& m) {
  return (rudder < 0.0f) ? mapPointer2Left(rudder, m) : mapPointer2Right(rudder, m);
}

// Integer value for the TJC pointer ".val" (0..360)
inline int pointerToVal(float p) {
  int v = (int)lroundf(p);
  if (v < 0) v = 0;
  if (v > 360) v = 360;
  return v;
}

// -----------------------------------------------------------------------------
//  Float sensor
// -----------------------------------------------------------------------------
// Ideal divider voltage for a sensor resistance
inline float floatOhmsToVolts(float ohms, float vdd, float pullup) {
  return vdd * ohms / (ohms + pullup);
}

// Sensor resistance from the measured divider voltage (info only)
inline float floatVoltsToOhms(float v, float vdd, float pullup) {
  if (v >= vdd) return INFINITY;
  if (v <= 0.0f) return 0.0f;
  return pullup * v / (vdd - v);
}

// Ideal sensor resistance for level n (1..levels), level 1 = empty
inline float defaultLevelOhms(int n, int levels, float maxOhms, bool lowOhmsIsEmpty) {
  const float step = maxOhms / (float)(levels - 1);
  return lowOhmsIsEmpty ? (n - 1) * step : (levels - n) * step;
}

// Nearest level with hysteresis.
//  table[0..levels-1] = calibrated voltage of level 1..levels (any order)
//  current            = currently displayed level (1..levels) or 0 if none yet
//  Returns the new level (1..levels).
//  A change only happens once the reading is clearly closer to another level:
//  dist(current) - dist(candidate) must exceed hyst * |V(candidate) - V(current)|.
inline int detectLevel(float v, const float* table, int levels, int current, float hyst) {
  int best = 0;
  float bestD = fabsf(v - table[0]);
  for (int i = 1; i < levels; i++) {
    const float d = fabsf(v - table[i]);
    if (d < bestD) { bestD = d; best = i; }
  }
  const int cand = best + 1;
  if (current < 1 || current > levels || cand == current) return cand;
  const float dCur = fabsf(v - table[current - 1]);
  const float gap  = fabsf(table[cand - 1] - table[current - 1]);
  return (dCur - bestD > hyst * gap) ? cand : current;
}

inline int levelToPercent(int level, int levels) {
  if (level < 1) return 0;
  return (int)lroundf((float)(level - 1) * 100.0f / (float)(levels - 1));
}

// True if the table is strictly monotonic (either direction)
inline bool tableMonotonic(const float* t, int n) {
  bool up = true, down = true;
  for (int i = 1; i < n; i++) {
    if (!(t[i] > t[i - 1])) up = false;
    if (!(t[i] < t[i - 1])) down = false;
  }
  return up || down;
}

// -----------------------------------------------------------------------------
//  Ratiometric correction:  scale a reading as if VDD were exactly nominal,
//  using AIN2 (GND) and AIN3 (VDD) as the two reference points.
// -----------------------------------------------------------------------------
inline float ratioCorrect(float v, float vGnd, float vVdd, float vNominal) {
  const float span = vVdd - vGnd;
  if (span <= 0.1f) return v;
  return (v - vGnd) * vNominal / span;
}

// Exponential moving average factor for a sample interval dt and time constant tau
inline float emaAlpha(float dtMs, float tauMs) {
  if (tauMs <= 0.0f) return 1.0f;
  return 1.0f - expf(-dtMs / tauMs);
}

// Triangle wave -limit..+limit for the SWEEP test (period in ms)
inline float sweepAngle(uint32_t tMs, uint32_t periodMs, float limit) {
  const float ph = (float)(tMs % periodMs) / (float)periodMs;      // 0..1
  // 0 -> 0, 0.25 -> +limit, 0.5 -> 0, 0.75 -> -limit, 1 -> 0
  if (ph < 0.25f) return  limit * ph * 4.0f;
  if (ph < 0.75f) return  limit * (1.0f - (ph - 0.25f) * 4.0f);
  return -limit * (1.0f - (ph - 0.75f) * 4.0f);
}

}  // namespace rai
