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

// ---------------------------------------------------------------------------
// Gripper (two-finger claw, cad/claw.py)
// ---------------------------------------------------------------------------
// MG90S on PCA9685 channel 5 (JOINT_DEFAULTS[5]). Its horn turns finger A
// directly and finger A's gear turns finger B, so the joint angle IS the
// finger angle. sim/viewer.html uses the same numbers: keep them in step.
constexpr uint8_t GRIP_JOINT = 5;
constexpr float GRIP_CLOSED_DEG = 0.0f;   // jaws 1 mm apart (claw.py CLOSED_GAP)
constexpr float GRIP_OPEN_DEG = 35.0f;    // fully open (claw.py OPEN_DEG)
// Hard bounds for the gripper, applied on top of the soft limits and to
// 'limit grip': below CLOSED the jaws push into each other and stall the
// servo, above OPEN the fingers leave the range checked in CAD.

// Jaw geometry from claw.py, used to turn a jaw gap (mm) into an angle.
// Finger A pivots at (-11.25, 32); the inner front corner of its pad is at
// (-0.5, 82) when closed. Gap at the tips = 2 * -x of that corner, rotated.
constexpr float GRIP_PIVOT_X = 11.25f;    // CD / 2
constexpr float GRIP_TIP_DX = 10.75f;     // pivot to pad inner edge, along X
constexpr float GRIP_TIP_DY = 50.0f;      // pivot to pad tip, along Y

// Every closing move of the gripper (grip, move, moveall, home, rest) runs no
// faster than this, so the jaws meet an object gently. Opening is normal speed.
constexpr float GRIP_CLOSE_VEL = 15.0f;   // deg/s at the finger
// 'grip hold W' aims this much tighter than the object width W, so the servo
// pushes only a few degrees past contact instead of driving to full close.
constexpr float GRIP_SQUEEZE_MM = 2.0f;

// Jaw gap at the tips (mm) for a gripper angle, and the inverse.
float gripGapMm(float deg);
float gripDegForGap(float mm);

// ---------------------------------------------------------------------------
// Arm geometry for kinematics (mm), from the CAD handoff. sim/viewer.html has
// the same numbers in its G table: keep the two in step.
// ---------------------------------------------------------------------------
constexpr float ARM_SHOULDER_Z = 85.0f;    // desk to shoulder axis
constexpr float ARM_UPPER = 140.35f;       // shoulder axis to elbow axis
constexpr float ARM_FORE = 113.0f;         // elbow axis to wrist pitch axis
constexpr float ARM_ROLL_Y = 16.5f;        // wrist-roll axis sits this far to the side (+Y at yaw 0)
constexpr float ARM_ROLL_FACE = 45.0f;     // wrist pitch axis to the roll horn face (ESTIMATE: measure)
constexpr float ARM_GRIP_FROM_FACE = 74.0f;  // roll horn face to the middle of the jaws (claw.py)
