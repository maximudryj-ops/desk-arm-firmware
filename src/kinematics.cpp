#include "kinematics.h"
#include <math.h>

static const float D2R = 0.017453293f;
static const float R2D = 57.29578f;

// Wrist pitch axis to grip point, along the claw.
static const float TOOL = ARM_ROLL_FACE + ARM_GRIP_FROM_FACE;

static float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// Angles here are measured from straight up, tipping toward +X of the arm's
// own plane (the plane the yaw joint turns). phi = shoulder + elbow + wpitch
// is the claw's direction in that plane.
ToolPose forwardKin(const float q[NUM_JOINTS]) {
  float s = q[1] * D2R, se = (q[1] + q[2]) * D2R, phi = (q[1] + q[2] + q[3]) * D2R;
  // In the arm plane: a = along the plane, z = height. The roll axis is
  // offset sideways by ARM_ROLL_Y, which doesn't depend on the pitch joints.
  float a = ARM_UPPER * sinf(s) + ARM_FORE * sinf(se) + TOOL * sinf(phi);
  float z = ARM_SHOULDER_Z + ARM_UPPER * cosf(s) + ARM_FORE * cosf(se) + TOOL * cosf(phi);
  float c = cosf(q[0] * D2R), n = sinf(q[0] * D2R);
  ToolPose p;
  p.x = a * c - ARM_ROLL_Y * n;
  p.y = a * n + ARM_ROLL_Y * c;
  p.z = z;
  // Pitch is measured from "forward", which is away from the base: +a when
  // the grip point is in front of the yaw axis, -a when the arm reaches back.
  float phiDeg = q[1] + q[2] + q[3];
  p.pitch = wrap180(a >= 0.0f ? 90.0f - phiDeg : 90.0f + phiDeg);
  return p;
}

static bool within(const JointRange& lim, const float q[4]) {
  for (int j = 0; j < 4; j++)
    if (q[j] < lim.lo[j] - 0.01f || q[j] > lim.hi[j] + 0.01f) return false;
  return true;
}

IkStatus inverseKin(const ToolPose& t, const JointRange& lim,
                    const float near[NUM_JOINTS], float q[NUM_JOINTS]) {
  float r2 = t.x * t.x + t.y * t.y - ARM_ROLL_Y * ARM_ROLL_Y;
  if (r2 < 0.0f) return IkStatus::OutOfReach;  // inside the roll offset circle
  float r = sqrtf(r2);
  float heading = atan2f(t.y, t.x);

  bool anyShape = false, found = false;
  float best[4] = {0, 0, 0, 0}, bestCost = 0.0f;

  // Two ways to face the point (reach forward, or turn round and lean back)
  // times two elbow bends (elbow above or below the shoulder-wrist line).
  for (int facing = 0; facing < 2; facing++) {
    float a = facing == 0 ? r : -r;
    float yaw = wrap180((heading - atan2f(ARM_ROLL_Y, a)) * R2D);
    // Claw direction in the arm plane, from straight up toward +a.
    float phi = (facing == 0 ? 90.0f - t.pitch : t.pitch - 90.0f) * D2R;
    float wa = a - TOOL * sinf(phi);
    float wz = t.z - ARM_SHOULDER_Z - TOOL * cosf(phi);
    float d2 = wa * wa + wz * wz;
    float ce = (d2 - ARM_UPPER * ARM_UPPER - ARM_FORE * ARM_FORE) / (2.0f * ARM_UPPER * ARM_FORE);
    // Allow a hair past fully stretched or folded for float rounding.
    if (ce < -1.0001f || ce > 1.0001f) continue;
    ce = fminf(1.0f, fmaxf(-1.0f, ce));
    for (int bend = 0; bend < 2; bend++) {
      anyShape = true;
      float e = (bend == 0 ? 1.0f : -1.0f) * acosf(ce);
      float s = atan2f(wa, wz) - atan2f(ARM_FORE * sinf(e), ARM_UPPER + ARM_FORE * cosf(e));
      float c[4] = {yaw, wrap180(s * R2D), e * R2D, 0.0f};
      c[3] = wrap180(phi * R2D - c[1] - c[2]);
      if (!within(lim, c)) continue;
      float cost = 0.0f;
      for (int j = 0; j < 4; j++) cost += fabsf(c[j] - near[j]);
      if (!found || cost < bestCost) {
        found = true;
        bestCost = cost;
        for (int j = 0; j < 4; j++) best[j] = c[j];
      }
    }
  }
  if (!found) return anyShape ? IkStatus::OutOfLimits : IkStatus::OutOfReach;
  for (int j = 0; j < 4; j++) q[j] = best[j];
  return IkStatus::Ok;
}

IkStatus inverseKinAnyPitch(const ToolPose& t, const JointRange& lim,
                            const float near[NUM_JOINTS], float q[NUM_JOINTS],
                            float* pitchUsed) {
  float start = roundf(fminf(90.0f, fmaxf(-90.0f, t.pitch)));
  IkStatus worst = IkStatus::OutOfReach;
  for (int k = 0; k <= 360; k++) {
    // start, start+1, start-1, start+2, ...
    float p = start + ((k & 1) ? (k + 1) / 2 : -(k / 2));
    if (p < -90.0f || p > 90.0f) continue;
    ToolPose tp = t;
    tp.pitch = p;
    IkStatus s = inverseKin(tp, lim, near, q);
    if (s == IkStatus::Ok) {
      if (pitchUsed) *pitchUsed = p;
      return s;
    }
    if (s == IkStatus::OutOfLimits) worst = s;
  }
  return worst;
}

const char* ikStatusText(IkStatus s) {
  switch (s) {
    case IkStatus::Ok: return "ok";
    case IkStatus::OutOfReach: return "out of reach";
    case IkStatus::OutOfLimits: return "needs a joint past its limits";
  }
  return "?";
}
