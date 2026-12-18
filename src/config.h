#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------------
constexpr uint8_t NUM_JOINTS = 6;

constexpr uint8_t PCA9685_ADDR = 0x40;
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

// PCA9685 internal oscillator. Nominally 25 MHz, real boards run roughly
// 23-27 MHz. Per-joint calibration absorbs most of the error.
constexpr uint32_t PCA9685_OSC_HZ = 27000000;
constexpr float SERVO_FREQ_HZ = 50.0f;

// Optional emergency-stop button: wire a normally-open button from this pin
// to GND. -1 = no button (the 'estop' serial command still works).
constexpr int ESTOP_PIN = -1;
// false: e-stop freezes the arm where it is (servos keep holding).
// true:  e-stop cuts the pulses so every servo goes limp (the arm will fall).
constexpr bool ESTOP_RELEASES = false;

// Absolute pulse limits no command can exceed, whatever the calibration says.
constexpr float ABS_MIN_US = 500.0f;
constexpr float ABS_MAX_US = 2500.0f;

// ---------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------
constexpr uint32_t CONTROL_PERIOD_MS = 10;   // 100 Hz motion update
constexpr uint32_t WAKE_STAGGER_MS = 600;    // delay between energizing joints

// ---------------------------------------------------------------------------
// Joints
// ---------------------------------------------------------------------------
// Angle convention (joint degrees, 0 = the straight-up CAD pose):
//   yaw          about +Z, positive = counter-clockwise seen from above
//   shoulder,
//   elbow,
//   wrist pitch  about +Y, positive tips the arm toward +X
//   wrist roll   about the link's Z axis, right-hand rule
//   gripper      finger opening angle: 0 = closed (1 mm gap), 35 = fully open
//
// pulse_us = usAtZero + usPerDeg * angle. The sign of usPerDeg sets the
// direction. Defaults are guesses until 'cal' is run on the real servos:
//   180-degree servo: about 2000 us / 180 deg = 11.11 us/deg
//   270-degree servo: about 2000 us / 270 deg =  7.41 us/deg
// The DS3235 (shoulder) and DS3218 (elbow) default to the 270-degree figure:
// if they turn out to be 180-degree units, they move LESS than commanded,
// which is the safe way to be wrong.
struct JointDefaults {
  const char* name;
  uint8_t channel;   // PCA9685 channel
  float usAtZero;    // pulse at joint angle 0
  float usPerDeg;    // signed
  float minDeg;      // soft limits
  float maxDeg;
  float homeDeg;     // pose after 'wake' and 'home'
  float restDeg;     // supported pose the arm is parked in before going limp
  float maxVel;      // deg/s at 100 % speed
  float maxAcc;      // deg/s^2 at 100 % speed
};

extern const JointDefaults JOINT_DEFAULTS[NUM_JOINTS];
