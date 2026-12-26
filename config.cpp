#include "config.h"
#include <cmath>

namespace deskarm {

// 270 deg servos: 2000 us / 270 deg = 7.41 us/deg. 180 deg servos: 11.11.
const JointConfig JOINTS[NUM_JOINTS] = {
    // name        min      max    vel    acc   us@0   us/deg
    {"base",     -170.0f, 170.0f, 60.0f, 120.0f,    0.0f,  0.0f},   // NEMA 17 + TMC2209
    {"shoulder",  -45.0f,  95.0f, 30.0f,  60.0f, 1500.0f,  7.41f},  // DS3235MG, 270 deg
    {"elbow",       0.0f, 120.0f, 40.0f,  80.0f, 1500.0f,  7.41f},  // DS3218, 270 deg
    {"wpitch",    -90.0f,  90.0f, 60.0f, 120.0f, 1500.0f,  7.41f},  // DS3218, 270 deg
    {"wroll",     -90.0f,  90.0f, 90.0f, 180.0f, 1500.0f, 11.11f},  // MG90S, 180 deg
    {"grip",        0.0f,  35.0f, 90.0f, 180.0f, 1500.0f, 11.11f},  // MG90S, 180 deg
};

// Jaw geometry from cad/claw.py, mm: finger pivot to the claw's centre line,
// and pivot to the inner front corner of the jaw pad (across, along).
static const float PIVOT_X = 11.25f, PAD_DX = 10.75f, PAD_DY = 50.0f;

float gripGapMm(float deg) {
  float t = deg * 0.017453293f;
  return 2.0f * (PIVOT_X - PAD_DX * cosf(t) + PAD_DY * sinf(t));
}

float gripDegForGap(float mm) {
  // The gap only grows with the angle, so halve the interval until it fits.
  float lo = JOINTS[GRIP].minDeg, hi = JOINTS[GRIP].maxDeg;
  if (mm <= gripGapMm(lo)) return lo;
  if (mm >= gripGapMm(hi)) return hi;
  for (int i = 0; i < 24; i++) {
    float mid = 0.5f * (lo + hi);
    (gripGapMm(mid) < mm ? lo : hi) = mid;
  }
  return 0.5f * (lo + hi);
}

Calibration defaultCalibration() {
  Calibration c{};
  c.version = CAL_VERSION;
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointConfig &d = JOINTS[j];
    c.j[j] = {d.usAtZero, d.usPerDeg, d.minDeg, d.maxDeg, 0.0f, 0.0f};  // home and rest: straight up
  }
  c.j[GRIP].homeDeg = GRIP_HOME_DEG;
  c.switchDeg = HOME_SWITCH_DEG;
  c.baseDir = 1.0f;
  return c;
}

bool validCalibration(const Calibration &c) {
  if (c.version != CAL_VERSION || fabsf(c.baseDir) != 1.0f || !std::isfinite(c.switchDeg)) return false;
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointCal &k = c.j[j];
    if (!(k.minDeg >= JOINTS[j].minDeg && k.maxDeg <= JOINTS[j].maxDeg && k.minDeg < k.maxDeg)) return false;
    if (j != BASE && !(std::isfinite(k.usAtZero) && fabsf(k.usPerDeg) >= 3.0f && fabsf(k.usPerDeg) <= 20.0f)) return false;
    if (!std::isfinite(k.homeDeg) || !std::isfinite(k.restDeg)) return false;
  }
  return true;
}

}  // namespace deskarm
