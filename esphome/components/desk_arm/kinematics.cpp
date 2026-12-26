#include "kinematics.h"
#include <math.h>
#include <initializer_list>

namespace deskarm {

static const float D2R = 0.017453293f, R2D = 57.29578f;

static float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

// ---------------------------------------------------------------------------
// Joint angles -> position
// ---------------------------------------------------------------------------
PlanePose planeKin(const float q[NUM_JOINTS]) {
  float s = q[SHOULDER] * D2R, e = s + q[ELBOW] * D2R, w = e + q[WPITCH] * D2R;
  return {UPPER_ARM * sinf(s) + FOREARM * sinf(e) + TOOL * sinf(w),
          SHOULDER_Z + UPPER_ARM * cosf(s) + FOREARM * cosf(e) + TOOL * cosf(w),
          q[SHOULDER] + q[ELBOW] + q[WPITCH]};
}

ToolPose forwardKin(const float q[NUM_JOINTS]) {
  PlanePose p = planeKin(q);
  float c = cosf(q[BASE] * D2R), s = sinf(q[BASE] * D2R);
  // "Level" points away from the turret, so it flips when the arm leans back.
  float pitch = p.a >= 0.0f ? 90.0f - p.phi : 90.0f + p.phi;
  return {p.a * c - SIDE_OFFSET * s, p.a * s + SIDE_OFFSET * c, p.z, wrap180(pitch)};
}

// ---------------------------------------------------------------------------
// Position -> joint angles
// ---------------------------------------------------------------------------
bool planeInverse(const PlanePose &p, float q[NUM_JOINTS]) {
  // Step back from the jaws to the wrist, then solve the triangle made by the
  // upper arm, the forearm and the shoulder-to-wrist line.
  float a = p.a - TOOL * sinf(p.phi * D2R);
  float z = p.z - SHOULDER_Z - TOOL * cosf(p.phi * D2R);
  float c = (a * a + z * z - UPPER_ARM * UPPER_ARM - FOREARM * FOREARM) / (2.0f * UPPER_ARM * FOREARM);
  if (!(c >= -1.0001f && c <= 1.0001f)) return false;  // the slack is for rounding
  float e = acosf(fminf(1.0f, fmaxf(-1.0f, c)));       // the elbow only bends forward
  float s = atan2f(a, z) - atan2f(FOREARM * sinf(e), UPPER_ARM + FOREARM * cosf(e));
  q[SHOULDER] = wrap180(s * R2D);
  q[ELBOW] = e * R2D;
  q[WPITCH] = wrap180(p.phi - q[SHOULDER] - q[ELBOW]);
  return true;
}

Problem inverseKin(const ToolPose &t, const Calibration &cal, const float near[NUM_JOINTS], float q[NUM_JOINTS]) {
  float r2 = t.x * t.x + t.y * t.y - SIDE_OFFSET * SIDE_OFFSET;
  if (!(r2 >= 0.0f)) return Problem::OutOfReach;
  float r = sqrtf(r2);
  Problem why = Problem::OutOfReach;
  float bestCost = -1.0f;
  // Two ways to face a point: turn to it, or turn away and lean back over.
  for (float side : {1.0f, -1.0f}) {
    float a = side * r, c[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; j++) c[j] = near[j];
    c[BASE] = wrap180((atan2f(t.y, t.x) - atan2f(SIDE_OFFSET, a)) * R2D);
    if (!planeInverse({a, t.z, side * (90.0f - t.pitch)}, c)) continue;
    Problem p = Problem::None;
    float cost = 0.0f;
    for (int j = BASE; j <= WPITCH; j++) {
      if (c[j] < cal.j[j].minDeg - 0.01f || c[j] > cal.j[j].maxDeg + 0.01f) p = Problem::JointLimit;
      cost += fabsf(c[j] - near[j]);
    }
    if (p == Problem::None) p = checkPose(c, near);
    if (p != Problem::None) {
      if (why == Problem::OutOfReach || p != Problem::JointLimit) why = p;
      continue;
    }
    if (bestCost >= 0.0f && cost >= bestCost) continue;
    bestCost = cost;
    for (int j = 0; j < NUM_JOINTS; j++) q[j] = c[j];
  }
  return bestCost >= 0.0f ? Problem::None : why;
}

Problem inverseKinAnyPitch(ToolPose &t, const Calibration &cal, const float near[NUM_JOINTS], float q[NUM_JOINTS]) {
  const float start = roundf(fminf(90.0f, fmaxf(-90.0f, t.pitch)));
  Problem why = Problem::OutOfReach;
  for (int k = 0; k <= 360; k++) {  // start, start+1, start-1, start+2, ...
    float pitch = start + ((k & 1) ? (k + 1) / 2 : -(k / 2));
    if (pitch < -90.0f || pitch > 90.0f) continue;
    Problem p = inverseKin({t.x, t.y, t.z, pitch}, cal, near, q);
    if (p == Problem::None) {
      t.pitch = pitch;
      return p;
    }
    if (p != Problem::OutOfReach) why = p;
  }
  return why;
}

// ---------------------------------------------------------------------------
// Safety checks
// ---------------------------------------------------------------------------
// Outline of the claw and fingers, slightly larger than the CAD (mm): across,
// thickness, and distance from the roll horn face.
struct Pt { float x, y, d; };
static const Pt CLAW[] = {{25, -7.5f, 3},  {25, 16.5f, 3},  {25, -7.5f, 43}, {25, 16.5f, 43}, {22, -6, 46}, {22, 12, 46}};
// Finger B when closed; finger A is its mirror image. Pivot at (11.25, 32).
static const Pt FINGER[] = {{23.7f, 0, 32}, {20.3f, 0, 53}, {8.5f, 0, 82}, {0.5f, 0, 82}};
static const float FINGER_Y[] = {-14.3f, -1.3f};

float lowestPoint(const float q[NUM_JOINTS]) {
  float s = q[SHOULDER] * D2R, e = s + q[ELBOW] * D2R, w = e + q[WPITCH] * D2R;
  float cw = cosf(w), sw = sinf(w), cr = cosf(q[WROLL] * D2R), sr = sinf(q[WROLL] * D2R);
  float elbow = SHOULDER_Z + UPPER_ARM * cosf(s);
  float wrist = elbow + FOREARM * cosf(e);
  float low = fminf(elbow - 31.0f, wrist - 20.0f);  // the round housings at the elbow and wrist
  // A point 'along' mm past the wrist axis and 'side' mm towards the front.
  auto link = [&](float side, float along) { low = fminf(low, wrist + along * cw - side * sw); };
  for (float sgn : {1.0f, -1.0f}) {
    link(sgn * 15.0f, 27.0f);  // wrist link
    link(sgn * 10.0f, 40.0f);
    link(sgn * 6.0f, 52.0f);
    for (const Pt &p : CLAW) link(sgn * p.x * cr - p.y * sr, WRIST_LINK + p.d);
    float g = q[GRIP] * D2R, cg = cosf(g), sg = sinf(g);
    for (const Pt &p : FINGER) {
      float dx = p.x - 11.25f, dd = p.d - 32.0f;
      float x = sgn * (11.25f + dx * cg + dd * sg), d = 32.0f + dd * cg - dx * sg;
      for (float y : FINGER_Y) link(x * cr - y * sr, WRIST_LINK + d);
    }
  }
  return low;
}

Problem checkPose(const float q[NUM_JOINTS], const float from[NUM_JOINTS]) {
  const float slack = 0.01f;  // rounding
  if (q[ELBOW] + q[WPITCH] > fmaxf(MAX_ELBOW_PLUS_WRIST + slack, from[ELBOW] + from[WPITCH]))
    return Problem::FoldElbowWrist;
  if (q[SHOULDER] + q[ELBOW] > fmaxf(MAX_SHOULDER_PLUS_ELBOW + slack, from[SHOULDER] + from[ELBOW]))
    return Problem::FoldShoulderElbow;
  float low = lowestPoint(q);
  if (low < TABLE_CLEARANCE - slack && low < lowestPoint(from)) return Problem::Table;
  return Problem::None;
}

const char *problemText(Problem p) {
  switch (p) {
    case Problem::None: return "ok";
    case Problem::OutOfReach: return "out of reach";
    case Problem::JointLimit: return "needs a joint past its limit";
    case Problem::FoldElbowWrist: return "elbow + wrist pitch would pass 140 deg";
    case Problem::FoldShoulderElbow: return "shoulder + elbow would pass 190 deg";
    case Problem::Table: return "the arm would touch the table";
    case Problem::TooClose: return "the straight line passes too close to the turret axis";
  }
  return "?";
}

}  // namespace deskarm
