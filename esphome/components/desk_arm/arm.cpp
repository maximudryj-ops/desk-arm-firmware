#include "arm.h"
#include <Wire.h>
#include <math.h>

static const uint16_t TICKS_OFF = 4096;  // PCA9685 "full off" (no pulses)

bool Arm::begin() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.beginTransmission(PCA9685_ADDR);
  if (Wire.endTransmission() != 0) return false;

  pwm_.begin();
  pwm_.setOscillatorFrequency(PCA9685_OSC_HZ);
  pwm_.setPWMFreq(SERVO_FREQ_HZ);
  Wire.setClock(400000);
  delay(10);

  // Work out the real tick length from the prescaler the chip ended up with.
  uint8_t prescale = pwm_.readPrescale();
  usPerTick_ = (prescale + 1) * 1e6f / (float)PCA9685_OSC_HZ;

  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    js[j] = JointState();
    lastTicks_[j] = 0xFFFF;
    writeJoint(j);  // disabled -> full off
  }
  return true;
}

float Arm::pulseUs(uint8_t j) const {
  return cfg.j[j].usAtZero + cfg.j[j].usPerDeg * js[j].pos;
}

float Arm::degForPulse(uint8_t j, float us) const {
  return (us - cfg.j[j].usAtZero) / cfg.j[j].usPerDeg;
}

float Arm::absClamp(uint8_t j, float deg) const {
  float a = degForPulse(j, ABS_MIN_US);
  float b = degForPulse(j, ABS_MAX_US);
  return constrain(deg, min(a, b), max(a, b));
}

float Arm::softClamp(uint8_t j, float deg) const {
  float d = constrain(deg, cfg.j[j].minDeg, cfg.j[j].maxDeg);
  // The gripper never goes past closed (stall) or open, whatever is in flash.
  if (j == GRIP_JOINT) d = constrain(d, GRIP_CLOSED_DEG, GRIP_OPEN_DEG);
  return absClamp(j, d);
}

void Arm::setSpeedScale(float s) { scale_ = constrain(s, 0.05f, 1.0f); }

float Arm::setTarget(uint8_t j, float deg, bool ignoreSoft) {
  float t = ignoreSoft ? absClamp(j, deg) : softClamp(j, deg);
  js[j].target = t;
  js[j].vCap = 0.0f;
  return t;
}

void Arm::setTargetsCoordinated(const float deg[NUM_JOINTS], const bool use[NUM_JOINTS]) {
  // Trapezoid move time: T = d/v + v/a. Find the slowest joint's T, then pick
  // for each other joint the cruise speed v that also takes T:
  //   v = (aT - sqrt(a^2 T^2 - 4 a d)) / 2
  float dist[NUM_JOINTS] = {0};
  float T = 0.0f;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (!use[j]) continue;
    js[j].target = softClamp(j, deg[j]);
    dist[j] = fabsf(js[j].target - js[j].pos);
    float v = JOINT_DEFAULTS[j].maxVel * scale_;
    float a = JOINT_DEFAULTS[j].maxAcc * scale_;
    if (dist[j] > 0.01f) T = max(T, dist[j] / v + v / a);
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (!use[j]) continue;
    js[j].vCap = 0.0f;
    if (T <= 0.0f || dist[j] <= 0.01f) continue;
    float a = JOINT_DEFAULTS[j].maxAcc * scale_;
    float disc = a * a * T * T - 4.0f * a * dist[j];
    if (disc > 0.0f) js[j].vCap = max((a * T - sqrtf(disc)) * 0.5f, 0.5f);
  }
}

void Arm::enable(uint8_t j, float atDeg) {
  float d = absClamp(j, atDeg);
  js[j].pos = js[j].target = d;
  js[j].vel = 0.0f;
  js[j].vCap = 0.0f;
  js[j].enabled = true;
  writeJoint(j);
}

void Arm::releaseAll() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    js[j].enabled = false;
    js[j].vel = 0.0f;
    js[j].target = js[j].pos;
    writeJoint(j);
  }
}

void Arm::holdAll() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    js[j].target = js[j].pos;
    js[j].vel = 0.0f;
    js[j].vCap = 0.0f;
  }
}

bool Arm::moving() const {
  for (uint8_t j = 0; j < NUM_JOINTS; j++)
    if (js[j].enabled && (js[j].pos != js[j].target || js[j].vel != 0.0f)) return true;
  return false;
}

bool Arm::allEnabled() const {
  for (uint8_t j = 0; j < NUM_JOINTS; j++)
    if (!js[j].enabled) return false;
  return true;
}

void Arm::update(float dt) {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    JointState& s = js[j];
    if (!s.enabled) continue;

    float aMax = JOINT_DEFAULTS[j].maxAcc * scale_;
    float vMax = JOINT_DEFAULTS[j].maxVel * scale_;
    if (s.vCap > 0.0f && s.vCap < vMax) vMax = s.vCap;
    // The gripper always closes slowly, whatever command moved it, so the
    // jaws meet an object gently.
    if (j == GRIP_JOINT && s.target < s.pos && vMax > GRIP_CLOSE_VEL) vMax = GRIP_CLOSE_VEL;

    float err = s.target - s.pos;
    if (fabsf(err) < 0.01f && fabsf(s.vel) <= aMax * dt) {
      s.pos = s.target;
      s.vel = 0.0f;
      s.vCap = 0.0f;
    } else {
      // Fastest speed from which we can still stop at the target.
      float vStop = sqrtf(2.0f * aMax * fabsf(err));
      float vDes = copysignf(min(vMax, vStop), err);
      float dv = constrain(vDes - s.vel, -aMax * dt, aMax * dt);
      s.vel += dv;
      float np = s.pos + s.vel * dt;
      if ((err > 0 && np >= s.target) || (err < 0 && np <= s.target)) {
        np = s.target;
        s.vel = 0.0f;
        s.vCap = 0.0f;
      }
      s.pos = np;
    }
    writeJoint(j);
  }
}

void Arm::writeJoint(uint8_t j) {
  uint16_t ticks = TICKS_OFF;
  if (js[j].enabled) {
    float us = constrain(pulseUs(j), ABS_MIN_US, ABS_MAX_US);
    ticks = (uint16_t)lroundf(us / usPerTick_);
    if (ticks > 4095) ticks = 4095;
  }
  if (ticks == lastTicks_[j]) return;  // skip redundant I2C writes
  lastTicks_[j] = ticks;
  pwm_.setPWM(JOINT_DEFAULTS[j].channel, 0, ticks);
}
