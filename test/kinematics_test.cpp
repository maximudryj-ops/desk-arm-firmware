// Host test for src/kinematics.cpp. Build and run from the repo root:
//   g++ -std=gnu++17 -O2 -Wall -I src test/kinematics_test.cpp src/kinematics.cpp -o kin_test && ./kin_test
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "kinematics.h"

static int fails = 0;
static void check(bool ok, const char* what) {
  if (!ok) { fails++; printf("FAIL %s\n", what); }
}
static float rnd(float lo, float hi) { return lo + (hi - lo) * (rand() / (float)RAND_MAX); }
static float dist(const ToolPose& a, const ToolPose& b) {
  return sqrtf((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

int main() {
  float zero[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

  // Straight up: grip point above the base, offset sideways by the roll axis.
  ToolPose up = forwardKin(zero);
  float top = ARM_SHOULDER_Z + ARM_UPPER + ARM_FORE + ARM_ROLL_FACE + ARM_GRIP_FROM_FACE;
  check(fabsf(up.x) < 0.01f && fabsf(up.y - ARM_ROLL_Y) < 0.01f && fabsf(up.z - top) < 0.01f, "straight up");
  check(fabsf(up.pitch - 90.0f) < 0.01f, "straight up pitch = 90");

  // Upper arm level, rest straight: everything along +X, claw level.
  float flat[NUM_JOINTS] = {0, 90, 0, 0, 0, 0};
  ToolPose f = forwardKin(flat);
  check(fabsf(f.x - (ARM_UPPER + ARM_FORE + ARM_ROLL_FACE + ARM_GRIP_FROM_FACE)) < 0.01f &&
        fabsf(f.z - ARM_SHOULDER_Z) < 0.01f && fabsf(f.pitch) < 0.01f, "level arm");

  // Round trip with wide limits: any pose -> FK -> IK -> FK lands on the same point and pitch.
  JointRange wide = {{-180, -170, -170, -170}, {180, 170, 170, 170}};
  int n = 0, bad = 0;
  float worst = 0;
  for (int i = 0; i < 20000; i++) {
    float q[NUM_JOINTS] = {rnd(-90, 90), rnd(-120, 120), rnd(-150, 150), rnd(-150, 150), 0, 0};
    ToolPose p = forwardKin(q);
    float out[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};
    if (inverseKin(p, wide, q, out) != IkStatus::Ok) { bad++; continue; }
    ToolPose p2 = forwardKin(out);
    float e = dist(p, p2) + fabsf(remainderf(p.pitch - p2.pitch, 360.0f));
    if (e > worst) worst = e;
    n++;
  }
  printf("round trip: %d ok, %d failed, worst error %.4f\n", n, bad, worst);
  check(bad == 0 && worst < 0.05f, "round trip");

  // With the firmware's default +-45 limits, the IK answer stays inside them.
  JointRange def = {{-90, -45, -45, -45}, {90, 45, 45, 45}};
  int okCount = 0;
  for (int i = 0; i < 20000; i++) {
    float q[NUM_JOINTS] = {rnd(-90, 90), rnd(-45, 45), rnd(-45, 45), rnd(-45, 45), 0, 0};
    ToolPose p = forwardKin(q);
    float out[NUM_JOINTS];
    if (inverseKin(p, def, zero, out) != IkStatus::Ok) { check(false, "default-limit pose not found"); break; }
    for (int j = 0; j < 4; j++) check(out[j] >= -90.01f && (j == 0 || fabsf(out[j]) <= 45.01f), "inside limits");
    check(dist(p, forwardKin(out)) < 0.05f, "default-limit round trip");
    okCount++;
  }
  printf("default limits: %d ok\n", okCount);

  // Unreachable: far away, and the desk with default limits.
  float q[NUM_JOINTS];
  check(inverseKin({600, 0, 100, 0}, wide, zero, q) == IkStatus::OutOfReach, "far point out of reach");
  float used;
  check(inverseKinAnyPitch({200, 0, 20, -90}, def, zero, q, &used) != IkStatus::Ok, "desk out of +-45 limits");
  check(inverseKinAnyPitch({200, 0, 20, -90}, wide, zero, q, &used) == IkStatus::Ok, "desk reachable with wide limits");

  // Auto pitch picks the closest reachable pitch.
  check(inverseKinAnyPitch({250, 0, 300, 0}, def, zero, q, &used) == IkStatus::Ok, "auto pitch finds a pose");
  ToolPose got = forwardKin(q);
  printf("auto pitch for (250,0,300): pitch %.0f -> (%.1f %.1f %.1f)\n", used, got.x, got.y, got.z);
  check(fabsf(got.x - 250) < 0.1f && fabsf(got.z - 300) < 0.1f, "auto pitch lands on target");

  printf(fails ? "FAILED (%d)\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
