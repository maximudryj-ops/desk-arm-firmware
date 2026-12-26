#pragma once
// Every number that describes the arm: sizes, joint limits, speeds, gripper.
// Source: the design document "Desk arm design recommendations". Pins are in
// esphome/desk-arm.yaml. sim/viewer.html draws the arm with the same sizes.
#include <stdint.h>

namespace deskarm {

// Joint angles in degrees. All zero = arm straight up, facing forward (+X).
//   base          + turns counter-clockwise seen from above
//   shoulder, elbow, wrist pitch   + tips the arm forward
//   wrist roll    + turns counter-clockwise seen from the claw side
//   grip          finger angle, 0 = closed (1 mm gap), 35 = open
enum Joint : uint8_t { BASE, SHOULDER, ELBOW, WPITCH, WROLL, GRIP, NUM_JOINTS };

struct JointConfig {
  const char *name;
  float minDeg, maxDeg;      // design limits; 'limit' can narrow them, never widen them
  float maxVel, maxAcc;      // deg/s and deg/s^2 at 100 % speed
  float usAtZero, usPerDeg;  // servo pulse = usAtZero + usPerDeg * angle, until calibrated
};
extern const JointConfig JOINTS[NUM_JOINTS];

// --- Folding limits: with these and every part above the table, the CAD
// sweep found no collisions in 36,000 random poses.
constexpr float MAX_ELBOW_PLUS_WRIST = 140.0f;
constexpr float MAX_SHOULDER_PLUS_ELBOW = 190.0f;
constexpr float TABLE_CLEARANCE = 3.0f;  // mm, lowest point of the arm to the table

// --- Sizes, mm.
constexpr float SHOULDER_Z = 165.0f;     // table to shoulder axis
constexpr float UPPER_ARM = 140.0f;      // shoulder axis to elbow axis
constexpr float FOREARM = 115.0f;        // elbow axis to wrist pitch axis
constexpr float WRIST_LINK = 55.0f;      // wrist pitch axis to the roll horn face
constexpr float GRIP_FROM_FACE = 74.0f;  // roll horn face to the middle of the jaws
constexpr float TOOL = WRIST_LINK + GRIP_FROM_FACE;
constexpr float SIDE_OFFSET = 4.5f;      // claw centreline, sideways (+Y) from the turret axis

// --- Base: 1.8 deg stepper, 16 microsteps, 5:1 planetary gear.
constexpr float STEPS_PER_DEG = 200.0f * 16.0f * 5.0f / 360.0f;
constexpr float HOME_SWITCH_DEG = 176.0f;    // turret angle where the switch clicks, until calibrated
constexpr float HOME_SEEK_VEL = 30.0f;       // deg/s while looking for the switch
constexpr float HOME_TOUCH_VEL = 5.0f;       // deg/s for the second, exact touch
constexpr float HOME_BACKOFF_DEG = 5.0f;     // retreat between the two touches
constexpr float HOME_CLEAR_DEG = 25.0f;      // still pressed after this far = stuck or unplugged
constexpr float HOME_MAX_TURN_DEG = 365.0f;  // no click after this far = failed
constexpr float SWITCH_EXPECTED_DEG = 165.0f;  // a click closer to the front than this is a fault

// --- Servos: PCA9685 output = joint number (1-5; 0 is unused).
constexpr float PCA9685_OSC_HZ = 27000000.0f;  // real boards 23-27 MHz; calibration absorbs the rest
constexpr float SERVO_HZ = 50.0f;
constexpr float PULSE_MIN_US = 500.0f;         // no command goes past these
constexpr float PULSE_MAX_US = 2500.0f;

// --- Motion.
constexpr uint32_t TICK_MS = 10;             // motion update period
constexpr uint32_t WAKE_STAGGER_MS = 600;    // between powering one servo and the next
constexpr float DEFAULT_SPEED = 0.5f;        // speed scale after power-up
constexpr float STOP_ACC_FACTOR = 3.0f;      // a stop brakes this much harder than maxAcc
constexpr float LINE_VEL = 80.0f;            // mm/s for straight lines at 100 % speed
constexpr float LINE_ACC = 200.0f;           // mm/s^2

// --- Gripper (cad/claw.py). The servo turns finger A, which is geared to B.
constexpr float GRIP_CLOSE_VEL = 15.0f;      // deg/s: the jaws always close slowly
constexpr float GRIP_SQUEEZE_MM = 2.0f;      // 'grip hold W' aims this much tighter than W
float gripGapMm(float deg);                  // finger angle -> gap at the jaw tips
float gripDegForGap(float mm);               // and back

// --- Home until 'sethome' stores another: in front of the arm with the claw
// pointing down, jaws 200 mm out and 100 mm up. Same order as Joint.
constexpr float HOME_POSE[NUM_JOINTS] = {0.0f, 41.0f, 70.0f, 69.0f, 0.0f, 10.0f};

// --- Handheld controller.
constexpr uint32_t PAD_TIMEOUT_MS = 300;     // no packet for this long = sticks centred

// --- Calibration, kept in flash by 'save'.
struct JointCal {
  float usAtZero, usPerDeg;  // servos only
  float minDeg, maxDeg, homeDeg, restDeg;
};
struct Calibration {
  uint32_t version;
  JointCal j[NUM_JOINTS];
  float switchDeg;    // turret angle where the base switch clicks
  float baseDir;      // +1 or -1: which way the stepper is wired
  uint32_t restSet;   // 1 once 'setrest' has stored a pose that holds itself up
};
constexpr uint32_t CAL_VERSION = 2;
Calibration defaultCalibration();
bool validCalibration(const Calibration &c);  // right version, numbers inside the design limits

}  // namespace deskarm
