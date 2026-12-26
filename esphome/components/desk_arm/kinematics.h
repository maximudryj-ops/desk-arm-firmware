#pragma once
// Turns joint angles into a jaw position and back, and checks whether a pose
// is safe. Plain maths: no ESPHome or hardware code.
//
// Positions are mm from the point on the table under the turret axis: +X
// forward, +Y left, +Z up. The position is the middle of the jaws. Pitch is
// the claw's angle above level: 0 = level, -90 = straight down, 90 = up.
#include "config.h"

namespace deskarm {

struct ToolPose {
  float x, y, z, pitch;
};
ToolPose forwardKin(const float q[NUM_JOINTS]);

// The same thing seen in the arm's own vertical plane, which the base turns:
// a = distance forward of the turret axis, z = height, phi = claw direction
// from straight up (180 = down). The sticks move the claw in this plane.
struct PlanePose {
  float a, z, phi;
};
PlanePose planeKin(const float q[NUM_JOINTS]);
// Fills shoulder, elbow and wrist pitch. False if the point is too far or too
// close. Joint limits are not checked here.
bool planeInverse(const PlanePose &p, float q[NUM_JOINTS]);

// Why a pose or a move is refused.
enum class Problem {
  None,
  OutOfReach,         // no arm shape gets there at that pitch
  JointLimit,         // a joint would pass its limit
  FoldElbowWrist,     // elbow + wrist pitch too large
  FoldShoulderElbow,  // shoulder + elbow too large
  Table,              // part of the arm would touch the table
  TooClose,           // a straight line would swing the arm round near the turret axis
};
const char *problemText(Problem p);

// Height of the lowest moving part above the table, mm.
float lowestPoint(const float q[NUM_JOINTS]);

// Folding and table check. 'from' is where the arm is now: a pose that already
// breaks a rule may be left, but not made worse.
Problem checkPose(const float q[NUM_JOINTS], const float from[NUM_JOINTS]);

// Jaw position and pitch -> base, shoulder, elbow, wrist pitch. Picks the safe
// answer closest to 'near', which also supplies wrist roll and grip.
Problem inverseKin(const ToolPose &t, const Calibration &cal, const float near[NUM_JOINTS], float q[NUM_JOINTS]);
// Same, using the possible pitch closest to t.pitch, which it updates.
Problem inverseKinAnyPitch(ToolPose &t, const Calibration &cal, const float near[NUM_JOINTS], float q[NUM_JOINTS]);

}  // namespace deskarm
