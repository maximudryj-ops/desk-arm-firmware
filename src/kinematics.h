#pragma once
// Forward and inverse kinematics for the arm's first four joints
// (yaw, shoulder, elbow, wrist pitch). Wrist roll and the gripper don't move
// the grip point, so they are left alone.
//
// Coordinates in mm, origin on the desk under the yaw axis, +Z up, +X where
// the arm leans at positive shoulder angles with yaw 0. The "grip point" is
// the middle of the jaws (the point the simulator shows as "tip").
//
// Tool pitch is the angle of the claw above horizontal, in degrees:
//   0 = level, pointing away from the base; -90 = straight down; 90 = up.
//
// No Arduino code in here, so the same file builds into the tests on a PC.
#include "config.h"

struct ToolPose {
  float x, y, z;  // grip point, mm
  float pitch;    // claw angle above horizontal, deg
};

// Joint angles (deg) -> grip point and pitch. Uses q[0..3].
ToolPose forwardKin(const float q[NUM_JOINTS]);

enum class IkStatus {
  Ok,
  OutOfReach,  // no arm shape puts the grip point there with that pitch
  OutOfLimits, // shapes exist, but each needs a joint past its limits
};

struct JointRange {
  float lo[4], hi[4];  // limits for yaw, shoulder, elbow, wrist pitch
};

// Grip point and pitch -> joint angles for yaw, shoulder, elbow, wrist pitch.
// Of the up to four arm shapes that fit, it picks the one within the limits
// that is closest to 'near' (pass the current angles so the arm doesn't flip).
// On success writes q[0..3]; q[4] and q[5] are not touched.
IkStatus inverseKin(const ToolPose& target, const JointRange& lim,
                    const float near[NUM_JOINTS], float q[NUM_JOINTS]);

// Same, but the pitch is chosen too: the reachable pitch closest to
// target.pitch, searched from -90 to 90 deg in 1 deg steps. Writes the pitch
// used into *pitchUsed.
IkStatus inverseKinAnyPitch(const ToolPose& target, const JointRange& lim,
                            const float near[NUM_JOINTS], float q[NUM_JOINTS],
                            float* pitchUsed);

const char* ikStatusText(IkStatus s);
