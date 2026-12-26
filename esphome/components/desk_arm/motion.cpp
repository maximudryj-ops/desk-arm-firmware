#include "motion.h"
#include <cmath>
#include <algorithm>

namespace deskarm {

static bool isArm(int j) { return j != GRIP; }  // joints that a path can move

// The fastest speed that can still brake to a stop within 'left', in ticks of dt.
static float brakingSpeed(float left, float acc, float dt) {
  float h = 0.5f * acc * dt;
  return sqrtf(h * h + 2.0f * acc * left) - h;
}

void Motion::positions(float q[NUM_JOINTS]) const {
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = js[j].pos;
}
void Motion::targets(float q[NUM_JOINTS]) const {
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = js[j].target;
}
void Motion::setSpeed(float scale) { nextSpeed_ = std::clamp(scale, 0.05f, 1.0f); }

float Motion::clamp(int j, float deg) const {
  float d = std::clamp(deg, cal.j[j].minDeg, cal.j[j].maxDeg);
  if (j == BASE) return d;
  float a = degForPulse(j, PULSE_MIN_US), b = degForPulse(j, PULSE_MAX_US);
  return std::clamp(d, std::min(a, b), std::max(a, b));
}

bool Motion::armStill() const {
  if (mode_ != Mode::Ramp) return false;
  for (int j = 0; j < NUM_JOINTS; j++)
    if (isArm(j) && (js[j].vel != 0.0f || js[j].pos != js[j].target)) return false;
  return true;
}

bool Motion::moving() const {
  return !armStill() || queued_ != Queued::None || js[GRIP].vel != 0.0f || js[GRIP].pos != js[GRIP].target;
}

Problem Motion::takeProblem() {
  Problem p = problem_;
  problem_ = Problem::None;
  return p;
}

// ---------------------------------------------------------------------------
// One joint
// ---------------------------------------------------------------------------
float Motion::moveJoint(int j, float deg) {
  float want = clamp(j, deg), q[NUM_JOINTS], from[NUM_JOINTS];
  if (isArm(j) && mode_ != Mode::Ramp) {  // a slider takes over from a path
    stop();
    queued_ = Queued::Joint;
    queuedJoint_ = j;
    queuedTo_[j] = want;
    return want;
  }
  targets(q);
  positions(from);
  // Walk to the wanted angle and stop at the last safe one.
  float best = q[j] = js[j].pos;
  int n = std::max(1, (int) ceilf(fabsf(want - best)));
  for (int i = 1; j != BASE && i <= n; i++) {  // turning the base changes no height or fold
    q[j] = js[j].pos + (want - js[j].pos) * i / n;
    if (checkPose(q, from) != Problem::None) break;
    best = q[j];
  }
  if (j == BASE) best = want;
  if (j == GRIP) gripAfter_ = NAN;  // this replaces what the path had planned
  js[j].target = best;
  js[j].vCap = 0.0f;
  js[j].braking = js[j].jogging = false;
  return best;
}

void Motion::moveRaw(int j, float deg, float maxVel) {
  if (j != BASE) {
    float a = degForPulse(j, PULSE_MIN_US), b = degForPulse(j, PULSE_MAX_US);
    deg = std::clamp(deg, std::min(a, b), std::max(a, b));
  }
  js[j].target = deg;
  js[j].vCap = maxVel;
  js[j].braking = js[j].jogging = false;
  unguarded_ = true;
}

void Motion::setPosition(int j, float deg) {
  js[j].target += deg - js[j].pos;
  js[j].pos = deg;
}

// The target runs half a second ahead of the joint, so the ramp holds the
// stick's speed. On release it becomes the point where the joint can stop.
void Motion::jogJoint(int j, float amount) {
  JointState &s = js[j];
  float v = amount * maxVel(j), halt = s.pos + s.vel * fabsf(s.vel) / (2.0f * maxAcc(j));
  if (v != 0.0f) {
    if (drives(j)) {  // a path brakes first; a stick move ends by itself
      if (mode_ != Mode::Stick) stop();
      return;
    }
    float now[NUM_JOINTS], q[NUM_JOINTS];
    positions(now);
    positions(q);
    q[j] = halt + copysignf(0.5f, v);
    if (j == BASE || checkPose(q, now) == Problem::None) {
      s.target = clamp(j, v > 0.0f ? std::max(halt, s.pos + v * 0.5f) : std::min(halt, s.pos + v * 0.5f));
      s.vCap = fabsf(v);
      s.braking = false;
      s.jogging = true;
      return;
    }
  }
  if (!s.jogging) return;
  s.target = clamp(j, halt);
  s.jogging = false;
}

void Motion::stop() {
  queued_ = Queued::None;
  unguarded_ = false;
  stickA_ = stickZ_ = 0.0f;
  if (mode_ != Mode::Ramp && brake_ == 0.0f) {
    // Time for the busiest joint to brake; the whole path slows down in it.
    float t = TICK_MS / 1000.0f;
    for (int j = 0; j < NUM_JOINTS; j++)
      if (isArm(j)) t = std::max(t, fabsf(js[j].vel) / (JOINTS[j].maxAcc * STOP_ACC_FACTOR));
    brake_ = (mode_ == Mode::Stick ? hypotf(velA_, velZ_) : v_) / t + 1e-6f;
  }
  for (int j = 0; j < NUM_JOINTS; j++) {
    JointState &s = js[j];
    if (drives(j)) continue;
    s.target = s.pos + s.vel * fabsf(s.vel) / (2.0f * JOINTS[j].maxAcc * STOP_ACC_FACTOR);
    s.vCap = 0.0f;
    s.braking = true;
    s.jogging = false;
  }
}

// Is this joint moved by the current path or stick move?
bool Motion::drives(int j) const {
  if (mode_ == Mode::Stick) return j >= SHOULDER && j <= WPITCH;
  return mode_ != Mode::Ramp && isArm(j);
}

void Motion::stepRamp(int j, float dt) {
  JointState &s = js[j];
  float aMax = s.braking ? JOINTS[j].maxAcc * STOP_ACC_FACTOR : maxAcc(j);
  float vMax = maxVel(j);
  if (unguarded_ && s.vCap > 0.0f) {  // raw moves set their own speed
    vMax = s.vCap;
    aMax = JOINTS[j].maxAcc;
  } else if (s.vCap > 0.0f) {
    vMax = std::min(vMax, s.vCap);
  }
  if (j == GRIP && s.target < s.pos) vMax = std::min(vMax, GRIP_CLOSE_VEL);
  if (s.braking) vMax = std::max(vMax, fabsf(s.vel));

  float err = s.target - s.pos;
  if (fabsf(err) < 0.005f && fabsf(s.vel) <= aMax * dt) {
    s.pos = s.target;
    s.vel = 0.0f;
    s.braking = false;
    return;
  }
  float vWant = copysignf(std::min(vMax, brakingSpeed(fabsf(err), aMax, dt)), err);
  s.vel += std::clamp(vWant - s.vel, -aMax * dt, aMax * dt);
  s.pos += s.vel * dt;
  // Arrived? If it is still too fast (the target moved closer), it runs past
  // and comes back rather than jerking to a halt.
  bool passed = err > 0.0f ? s.pos >= s.target : s.pos <= s.target;
  if (passed && fabsf(s.vel) <= 2.0f * aMax * dt) {
    s.pos = s.target;
    s.vel = 0.0f;
    s.braking = false;
  }
}

// ---------------------------------------------------------------------------
// Paths
// ---------------------------------------------------------------------------
Problem Motion::moveAll(const float deg[NUM_JOINTS]) {
  float q[NUM_JOINTS];
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = clamp(j, deg[j]);
  return start(Mode::JointPath, q, {});
}

Problem Motion::goTo(ToolPose &t, bool keepPitch) {
  float near[NUM_JOINTS], q[NUM_JOINTS];
  targets(near);
  if (!keepPitch) t.pitch = forwardKin(near).pitch;
  Problem p = keepPitch ? inverseKin(t, cal, near, q) : inverseKinAnyPitch(t, cal, near, q);
  q[GRIP] = NAN;  // leave the gripper alone
  return p != Problem::None ? p : start(Mode::JointPath, q, {});
}

Problem Motion::lineTo(const ToolPose &t) {
  float near[NUM_JOINTS], q[NUM_JOINTS];
  targets(near);
  Problem p = inverseKin(t, cal, near, q);
  q[GRIP] = NAN;
  return p != Problem::None ? p : start(Mode::LinePath, q, t);
}

// Starts a path now, or brakes and queues it if the arm is moving.
Problem Motion::start(Mode mode, const float q[NUM_JOINTS], const ToolPose &line) {
  if (!armStill()) {
    stop();
    queued_ = mode == Mode::LinePath ? Queued::LinePath : Queued::JointPath;
    std::copy(q, q + NUM_JOINTS, queuedTo_);
    queuedLine_ = line;
    return Problem::None;
  }
  positions(from_);
  std::copy(q, q + NUM_JOINTS, to_);
  gripAfter_ = q[GRIP];
  from_[GRIP] = to_[GRIP] = js[GRIP].target;
  len_ = 1.0f;
  mode_ = mode;
  if (mode == Mode::LinePath) {
    lineFrom_ = forwardKin(from_);
    lineTo_ = line;
    len_ = sqrtf(powf(line.x - lineFrom_.x, 2) + powf(line.y - lineFrom_.y, 2) + powf(line.z - lineFrom_.z, 2));
    if (len_ < 1.0f) {  // only the pitch changes
      mode_ = Mode::JointPath;
      len_ = 1.0f;
    }
  }
  s_ = v_ = brake_ = 0.0f;
  Problem p = checkPath();
  if (p != Problem::None) {
    mode_ = Mode::Ramp;
    return p;
  }
  for (int j = 0; j < NUM_JOINTS; j++)
    if (isArm(j)) js[j].target = to_[j];
  return Problem::None;
}

// Joint angles at distance s along the path.
bool Motion::pathPoint(float s, const float near[NUM_JOINTS], float q[NUM_JOINTS]) const {
  float f = s / len_;
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = f >= 1.0f ? to_[j] : from_[j] + (to_[j] - from_[j]) * f;
  q[GRIP] = near[GRIP];
  if (mode_ == Mode::JointPath) return true;
  float n[NUM_JOINTS];
  std::copy(near, near + NUM_JOINTS, n);
  n[WROLL] = q[WROLL];
  const ToolPose &a = lineFrom_, &b = lineTo_;
  return inverseKin({a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f,
                     a.pitch + (b.pitch - a.pitch) * f}, cal, n, q) == Problem::None;
}

// Tries the whole path in small steps before anything moves.
Problem Motion::checkPath() {
  bool line = mode_ == Mode::LinePath;
  float span = 0.0f, prev[NUM_JOINTS], q[NUM_JOINTS];
  for (int j = SHOULDER; j <= WROLL; j++) span = std::max(span, fabsf(to_[j] - from_[j]));
  int n = line ? LINE_POINTS : std::max(1, (int) ceilf(span));
  if (line) {
    Problem p = planLineSpeed();
    if (p != Problem::None) return p;
  }
  std::copy(from_, from_ + NUM_JOINTS, prev);
  for (int i = 1; i <= n; i++) {
    if (!pathPoint(len_ * i / n, prev, q)) return Problem::OutOfReach;
    Problem p = checkPose(q, from_);
    if (p != Problem::None) return p;
    if (line) {
      float busiest = 0.0f;  // seconds the slowest joint needs for this piece
      for (int j = BASE; j <= WROLL; j++) {
        float d = fabsf(q[j] - prev[j]);
        if (d > 40.0f) return Problem::TooClose;
        busiest = std::max(busiest, d / maxVel(j));
      }
      float v = len_ / n / std::max(busiest, 1e-6f);
      lineSpeed_[i - 1] = std::min(lineSpeed_[i - 1], v);
      lineSpeed_[i] = std::min(lineSpeed_[i], v);
    }
    std::copy(q, q + NUM_JOINTS, prev);
  }
  // Backwards along the line: be slow enough at each point to brake for the next.
  for (int i = n; line && i > 0; i--)
    lineSpeed_[i - 1] = std::min(lineSpeed_[i - 1], sqrtf(lineSpeed_[i] * lineSpeed_[i] + 2.0f * lineAcc_ * len_ / n));
  return Problem::None;
}

// Speed and acceleration of a line. One that passes close to the turret axis
// makes the base swing round quickly, so it runs slower.
Problem Motion::planLineSpeed() {
  const ToolPose &a = lineFrom_, &b = lineTo_;
  float dx = b.x - a.x, dy = b.y - a.y, d2 = dx * dx + dy * dy;
  float turn = fabsf(atan2f(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y));  // rad, seen from the axis
  float v = LINE_VEL * speed_;
  lineAcc_ = LINE_ACC * speed_;
  if (turn > 0.03f) {
    float f = std::clamp(-(a.x * dx + a.y * dy) / d2, 0.0f, 1.0f);
    float gap = hypotf(a.x + f * dx, a.y + f * dy);  // closest point to the axis
    if (gap < 20.0f) return Problem::TooClose;
    v = std::min(v, 2.0f * gap);
    lineAcc_ = std::min(lineAcc_, 2.0f * gap);
  }
  for (float &x : lineSpeed_) x = v;
  return Problem::None;
}

// How many times too fast the busiest joint would have to turn to be at q
// after dt. The base may also not speed up harder than its stepper can.
float Motion::overspeed(const float q[NUM_JOINTS], float dt) const {
  float worst = 0.0f;
  for (int j = 0; j < NUM_JOINTS; j++) {
    if (!isArm(j)) continue;
    float vMax = maxVel(j);
    if (j == BASE) vMax = std::min(vMax, fabsf(js[j].vel) + JOINTS[j].maxAcc * STOP_ACC_FACTOR * dt);
    worst = std::max(worst, fabsf(q[j] - js[j].pos) / (vMax * dt));
  }
  return worst;
}

bool Motion::stepPath(float dt, float q[NUM_JOINTS]) {
  float vMax, aMax;
  if (mode_ == Mode::LinePath) {
    float at = std::min(s_ / len_, 0.9999f) * LINE_POINTS;
    int i = (int) at;
    vMax = lineSpeed_[i] + (lineSpeed_[i + 1] - lineSpeed_[i]) * (at - i);
    aMax = lineAcc_;
  } else {  // the slowest joint sets the pace
    vMax = aMax = 1e6f;
    for (int j = 0; j < NUM_JOINTS; j++) {
      float d = fabsf(to_[j] - from_[j]);
      if (!isArm(j) || d < 1e-4f) continue;
      vMax = std::min(vMax, maxVel(j) / d);
      aMax = std::min(aMax, maxAcc(j) / d);
    }
  }
  float left = len_ - s_, near[NUM_JOINTS];
  positions(near);
  if (brake_ > 0.0f) {
    v_ -= brake_ * dt;
    if (v_ <= 0.0f) {
      mode_ = Mode::Ramp;
      positions(q);
      return true;
    }
  } else {
    v_ = std::min({v_ + aMax * dt, vMax, brakingSpeed(left, aMax, dt) + 1e-3f * vMax});
  }
  for (int i = 0; i < 8; i++) {
    float s = v_ * dt >= left - 1e-5f * len_ ? len_ : s_ + v_ * dt;
    if (!pathPoint(s, near, q)) {
      problem_ = Problem::OutOfReach;  // checkPath() makes this all but impossible
      mode_ = Mode::Ramp;
      stop();
      return false;
    }
    float over = overspeed(q, dt);
    if (over <= 1.02f) {
      s_ = s;
      if (s_ >= len_) {
        mode_ = Mode::Ramp;
        if (!std::isnan(gripAfter_)) moveJoint(GRIP, gripAfter_);
      }
      return true;
    }
    v_ /= over;  // a joint would have to rush: slow the whole path down
  }
  positions(q);
  return true;
}

// ---------------------------------------------------------------------------
// Sticks
// ---------------------------------------------------------------------------
void Motion::stepStick(float dt, float q[NUM_JOINTS]) {
  float a = LINE_ACC * speed_, wantA = stickA_ * LINE_VEL * speed_, wantZ = stickZ_ * LINE_VEL * speed_, ahead[NUM_JOINTS], now[NUM_JOINTS];
  positions(now);
  // Is a point reachable and safe?
  auto ok = [&](const PlanePose &p, float out[NUM_JOINTS]) {
    std::copy(now, now + NUM_JOINTS, out);
    if (!planeInverse(p, out)) return false;
    for (int j = SHOULDER; j <= WPITCH; j++)
      if (out[j] < cal.j[j].minDeg - 0.01f || out[j] > cal.j[j].maxDeg + 0.01f) return false;
    // Going down stops a hair early, so rounding can't block the way sideways.
    if (p.z < plane_.z && lowestPoint(out) < TABLE_CLEARANCE + 0.05f) return false;
    return checkPose(out, now) == Problem::None;
  };
  // Look ahead to where the jaws could stop: slow down before an edge.
  float v = hypotf(velA_, velZ_), t = v / (2.0f * a) + 2.0f * dt;
  if (!ok({plane_.a + velA_ * t, plane_.z + velZ_ * t, plane_.phi}, ahead)) {
    // Pushing down onto the table while moving sideways: keep the sideways part.
    if (velZ_ >= 0.0f || !ok({plane_.a + velA_ * t, plane_.z, plane_.phi}, ahead)) wantA = 0.0f;
    wantZ = 0.0f;
  }
  float dA = wantA - velA_, dZ = wantZ - velZ_, d = hypotf(dA, dZ), k = d > a * dt ? a * dt / d : 1.0f;
  if (brake_ > 0.0f) {
    k = std::max(0.0f, 1.0f - brake_ * dt / std::max(v, 1e-6f));
    velA_ = v < 0.01f ? 0.0f : velA_ * k;
    velZ_ = v < 0.01f ? 0.0f : velZ_ * k;
  } else {
    velA_ += dA * k;
    velZ_ += dZ * k;
  }
  if (velA_ == 0.0f && velZ_ == 0.0f && stickA_ == 0.0f && stickZ_ == 0.0f) {
    mode_ = Mode::Ramp;
    return;
  }
  for (int i = 0; i < 8; i++) {
    PlanePose p{plane_.a + velA_ * dt, plane_.z + velZ_ * dt, plane_.phi};
    if (!ok(p, q)) break;
    float over = overspeed(q, dt);
    if (over <= 1.02f) {
      plane_ = p;
      return;
    }
    velA_ /= over;
    velZ_ /= over;
  }
  velA_ = velZ_ = 0.0f;  // at the edge of the reach
  std::copy(now, now + NUM_JOINTS, q);
}

// ---------------------------------------------------------------------------
// Every tick
// ---------------------------------------------------------------------------
void Motion::update(float dt) {
  if (armStill() && js[GRIP].vel == 0.0f) speed_ = nextSpeed_;
  if (queued_ != Queued::None && armStill()) {
    Queued what = queued_;
    queued_ = Queued::None;
    if (what == Queued::Joint) moveJoint(queuedJoint_, queuedTo_[queuedJoint_]);
    else problem_ = start(what == Queued::LinePath ? Mode::LinePath : Mode::JointPath, queuedTo_, queuedLine_);
  }
  if ((stickA_ != 0.0f || stickZ_ != 0.0f) && mode_ != Mode::Stick) {
    // Sticks take over once shoulder, elbow and wrist are at rest.
    if (mode_ == Mode::Ramp && js[SHOULDER].vel == 0.0f && js[ELBOW].vel == 0.0f && js[WPITCH].vel == 0.0f) {
      float q[NUM_JOINTS];
      positions(q);
      plane_ = planeKin(q);
      velA_ = velZ_ = brake_ = 0.0f;
      mode_ = Mode::Stick;
    } else {
      stop();
    }
  }

  float before[NUM_JOINTS], q[NUM_JOINTS], halt[NUM_JOINTS], midway[NUM_JOINTS], brakeTime = 0.0f;
  bool driven[NUM_JOINTS];
  positions(before);
  positions(q);
  for (int j = 0; j < NUM_JOINTS; j++) driven[j] = drives(j);
  if (mode_ == Mode::Stick) {
    stepStick(dt, q);
  } else if (mode_ != Mode::Ramp && !stepPath(dt, q)) {
    for (bool &d : driven) d = false;
  }
  for (int j = 0; j < NUM_JOINTS; j++) {
    JointState &s = js[j];
    if (driven[j]) {
      s.vel = (q[j] - s.pos) / dt;
      s.pos = q[j];
      if (mode_ == Mode::Stick) s.target = q[j];
      if (mode_ == Mode::Ramp) {  // the path or stick move just ended
        s.target = q[j];
        s.vel = 0.0f;
      }
      halt[j] = s.pos;
    } else {
      stepRamp(j, dt);
      float t = fabsf(s.vel) / (JOINTS[j].maxAcc * STOP_ACC_FACTOR);
      halt[j] = s.pos + 0.5f * s.vel * t;
      brakeTime = std::max(brakeTime, t);
    }
  }
  if (!moving()) unguarded_ = false;
  if (unguarded_) return;

  // Last safeguard, for joints that move separately: would the arm hit
  // something if it braked now?
  bool braking = mode_ == Mode::Ramp || brake_ > 0.0f;  // everything already?
  for (int j = 0; j < NUM_JOINTS; j++) braking = braking && (driven[j] || js[j].vel == 0.0f || js[j].braking);
  if (braking) return;
  for (int j = 0; j < NUM_JOINTS; j++) {  // where each joint is halfway through braking
    float t = fabsf(js[j].vel) / (JOINTS[j].maxAcc * STOP_ACC_FACTOR), at = std::min(t, 0.5f * brakeTime);
    midway[j] = driven[j] || t == 0.0f ? js[j].pos : js[j].pos + js[j].vel * (at - 0.5f * at * at / t);
  }
  const float *from = mode_ == Mode::Ramp || mode_ == Mode::Stick ? before : from_;
  Problem p = checkPose(halt, from);
  if (p == Problem::None) p = checkPose(midway, from);
  if (p != Problem::None) {
    stop();
    problem_ = p;
  }
}

}  // namespace deskarm
