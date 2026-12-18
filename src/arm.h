#pragma once
#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include "config.h"
#include "storage.h"

struct JointState {
  float pos = 0.0f;     // commanded angle right now (deg), ramps toward target
  float vel = 0.0f;     // deg/s
  float target = 0.0f;  // deg
  float vCap = 0.0f;    // per-move speed cap for coordinated moves, 0 = none
  bool enabled = false; // pulses being sent
};

class Arm {
 public:
  Stored cfg;
  JointState js[NUM_JOINTS];

  bool begin();                 // false if the PCA9685 does not answer
  void update(float dt);        // advance ramps and write pulses

  // Sets one joint's target. Clamped to soft limits (or, with ignoreSoft,
  // only to the absolute pulse range). Returns the target actually used.
  float setTarget(uint8_t j, float deg, bool ignoreSoft = false);
  // Moves the selected joints so they all finish at about the same time.
  void setTargetsCoordinated(const float deg[NUM_JOINTS], const bool use[NUM_JOINTS]);

  void enable(uint8_t j, float atDeg);  // start pulses at this angle at once
  void releaseAll();                    // stop pulses: servos go limp
  void holdAll();                       // freeze every joint where it is now

  bool moving() const;
  bool allEnabled() const;

  float pulseUs(uint8_t j) const;
  float degForPulse(uint8_t j, float us) const;
  float softClamp(uint8_t j, float deg) const;
  float absClamp(uint8_t j, float deg) const;

  void setSpeedScale(float s);
  float speedScale() const { return scale_; }

 private:
  Adafruit_PWMServoDriver pwm_{PCA9685_ADDR};
  float scale_ = 0.5f;          // start at 50 % speed
  float usPerTick_ = 4.88f;
  uint16_t lastTicks_[NUM_JOINTS];
  void writeJoint(uint8_t j);
};
