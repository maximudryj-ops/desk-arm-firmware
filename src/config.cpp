#include "config.h"

// Channels 0-5: yaw, shoulder, elbow, wrist pitch, wrist roll, gripper.
// Pitch limits of +/-45 deg match the CAD clash checks (a test, not a proven
// travel limit). Shoulder and elbow are the slowest: they carry the most load.
const JointDefaults JOINT_DEFAULTS[NUM_JOINTS] = {
  // name       ch  usAtZero usPerDeg  min   max  home rest  vel   acc
  {"yaw",       0,  1500.0f, 11.11f, -90.0f, 90.0f, 0.0f, 0.0f, 45.0f,  90.0f},  // MG996R
  {"shoulder",  1,  1500.0f,  7.41f, -45.0f, 45.0f, 0.0f, 0.0f, 30.0f,  60.0f},  // DS3235 (180 or 270? VERIFY)
  {"elbow",     2,  1500.0f,  7.41f, -45.0f, 45.0f, 0.0f, 0.0f, 40.0f,  80.0f},  // DS3218 (180 or 270? VERIFY)
  {"wpitch",    3,  1500.0f, 11.11f, -45.0f, 45.0f, 0.0f, 0.0f, 60.0f, 120.0f},  // MG996R
  {"wroll",     4,  1500.0f, 11.11f, -90.0f, 90.0f, 0.0f, 0.0f, 90.0f, 180.0f},  // SG90
  // Two-finger claw (cad/claw.py), MG90S driving finger A 1:1.
  // 0 = jaws closed with a 1 mm gap, 35 = fully open. Never command below 0:
  // the jaws would push into each other and stall the servo.
  {"grip",      5,  1500.0f, 11.11f,   0.0f, 35.0f, 10.0f, 0.0f, 90.0f, 180.0f},  // MG90S (VERIFY zero)
};
