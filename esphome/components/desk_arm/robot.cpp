#include "robot.h"
#include <cmath>
#include <stdarg.h>
#include <stdio.h>
#include <initializer_list>

namespace deskarm {

// Lightest load first, so the servos' inrush currents don't add up.
static const Joint WAKE_ORDER[] = {GRIP, WROLL, WPITCH, ELBOW, SHOULDER, BASE};

void Robot::say(const char *fmt, ...) {
  char line[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  hw_.log(line);
}

const char *Robot::stateText() const {
  if (stopLatched_) return "stopped by button";
  switch (state_) {
    case State::Asleep: return "asleep";
    case State::Waking: return "waking";
    case State::Homing: return "homing";
    case State::Active:
      if (!baseHomed_) return "active, base not homed";
      return padMode_ && padWrist_ ? "active, right stick moves the wrist" : "active";
    case State::Resting: return "resting";
  }
  return "?";
}

void Robot::begin() {
  load();
  hw_.basePower(false);
  writeOutputs();
  if (!hw_.servosOk()) say("ERR servo board (PCA9685) not found: check its wiring");
}

void Robot::tick(float dt) {
  now_ += (uint32_t) lroundf(dt * 1000.0f);
  if (padAge_ < 1000000) padAge_ += (uint32_t) lroundf(dt * 1000.0f);
  tickInputs();
  if (state_ == State::Waking) tickWake();
  if (state_ == State::Homing) tickHoming(switchTicks_ >= 2);
  tickPad();
  motion.update(dt);
  Problem p = motion.takeProblem();
  if (p != Problem::None && !(goHome_ == GoHome::Direct && raiseThenHome(p))) {
    say("Move stopped: %s", problemText(p));
    padBlocked_ = padMode_;
    goHome_ = GoHome::No;
  }

  bool moving = motion.moving();
  if (state_ == State::Resting && !moving) {
    if (motion.cal.restSet) {
      release();
      poseKnown_ = false;  // the next wake starts from the rest pose
      say("At rest, motors off");
    } else {
      state_ = State::Active;
      say("At rest, still powered: no rest pose saved yet ('setrest')");
    }
  } else if (state_ == State::Active && wasMoving_ && !moving) {
    bool upright = goHome_ == GoHome::Raise;  // halfway home
    goHome_ = GoHome::No;
    if (!upright) say("DONE");
    else if ((p = startHome()) != Problem::None) say("ERR refused: %s", problemText(p));
    else moving = true;
  }
  wasMoving_ = moving;
  writeOutputs();
}

void Robot::writeOutputs() {
  float us[NUM_JOINTS] = {0};
  for (int j = SHOULDER; j < NUM_JOINTS; j++)
    if (on_[j]) us[j] = fminf(PULSE_MAX_US, fmaxf(PULSE_MIN_US, motion.pulseUs(j, motion.js[j].pos)));
  hw_.writeServos(us);
  if (on_[BASE]) hw_.baseMoveTo((int32_t) lroundf(motion.js[BASE].pos * STEPS_PER_DEG * motion.cal.baseDir));
}

void Robot::baseIs(float deg) {
  motion.setPosition(BASE, deg);
  hw_.baseSetStep((int32_t) lroundf(deg * STEPS_PER_DEG * motion.cal.baseDir));
}

// ---------------------------------------------------------------------------
// Stop button and base switch
// ---------------------------------------------------------------------------
void Robot::tickInputs() {
  stopTicks_ = hw_.stopButton() ? stopTicks_ + 1 : 0;
  if (stopTicks_ == 2) {
    stop();
    stopLatched_ = true;
    say("STOP button: holding. Release it and send 'wake' to go on.");
  }
  switchTicks_ = hw_.baseSwitch() ? switchTicks_ + 1 : 0;
  // A click away from the back means lost steps or a broken wire.
  if (baseHomed_ && state_ != State::Homing && switchTicks_ == 2 &&
      fabsf(motion.js[BASE].pos) < SWITCH_EXPECTED_DEG) {
    stop();
    baseHomed_ = false;
    say("ERR base switch clicked at %.0f deg: lost steps or a loose wire. Check it, then 'homebase'.",
        motion.js[BASE].pos);
  }
}

// ---------------------------------------------------------------------------
// Waking and homing
// ---------------------------------------------------------------------------
bool Robot::wake() {
  if (stopLatched_) {
    if (hw_.stopButton()) {
      say("ERR the stop button is still pressed");
      return false;
    }
    stopLatched_ = false;
    say("OK stop button released");
    if (state_ != State::Asleep) return true;
  }
  if (!hw_.servosOk()) {
    say("ERR servo board (PCA9685) not found");
    return false;
  }
  if (state_ != State::Asleep) {
    say("ERR already %s", stateText());
    return false;
  }
  for (int j = 0; j < NUM_JOINTS; j++)
    if (!poseKnown_ && j != BASE) motion.setPosition(j, motion.cal.j[j].restDeg);
  wakeStep_ = 0;
  wakeNext_ = now_;
  state_ = State::Waking;
  setWristMode(false);
  say("OK waking from the %s pose", poseKnown_ ? "last" : "rest");
  return true;
}

// Servos can't report where they are, so each jumps to the rest pose when it
// gets power. One at a time keeps that small and the current low.
void Robot::tickWake() {
  if ((int32_t) (now_ - wakeNext_) < 0) return;
  if (wakeStep_ < NUM_JOINTS) {
    Joint j = WAKE_ORDER[wakeStep_++];
    on_[j] = true;
    if (j == BASE) {
      baseIs(motion.js[BASE].pos);
      hw_.basePower(true);
    }
    wakeNext_ = now_ + WAKE_STAGGER_MS;
    return;
  }
  poseKnown_ = true;
  state_ = State::Active;
  homeBase();
}

bool Robot::homeBase() {
  if (!ready("homebase")) return false;
  baseHomed_ = false;
  state_ = State::Homing;
  homing_ = Homing::Raise;
  // Upright first: the arm sweeps up to a full turn while it looks.
  float up[NUM_JOINTS] = {motion.js[BASE].pos, 0, 0, 0, 0, motion.cal.j[GRIP].homeDeg};
  Problem p = motion.moveAll(up);
  if (p != Problem::None) {
    homingFailed(problemText(p));
    return false;
  }
  say("OK raising the arm, then homing the base");
  return true;
}

void Robot::homingFailed(const char *why) {
  motion.stop();
  state_ = State::Active;
  say("ERR base not homed: %s. The other joints still work; 'homebase' tries again.", why);
}

void Robot::tickHoming(bool pressed) {
  JointState &b = motion.js[BASE];
  auto turn = [&](Homing next, float by, float vel) {
    homing_ = next;
    homingFrom_ = b.pos;
    motion.moveRaw(BASE, b.pos + by, vel);
  };
  bool still = b.vel == 0.0f && b.pos == b.target;
  switch (homing_) {
    case Homing::Raise:
      if (motion.moving()) return;
      if (fabsf(motion.js[SHOULDER].pos) + fabsf(motion.js[ELBOW].pos) > 1.0f) return homingFailed("the arm is not upright");
      // Already on the switch: step off it first.
      if (pressed) turn(Homing::Clear, -HOME_CLEAR_DEG, HOME_SEEK_VEL);
      else turn(Homing::Seek, HOME_MAX_TURN_DEG, HOME_SEEK_VEL);
      return;
    case Homing::Clear:
      if (!pressed && fabsf(b.pos - homingFrom_) > HOME_BACKOFF_DEG) turn(Homing::Seek, HOME_MAX_TURN_DEG, HOME_SEEK_VEL);
      else if (still) homingFailed("the switch stays pressed (stuck, unplugged or broken wire)");
      return;
    case Homing::Seek:
      if (pressed) turn(Homing::Retreat, -2.0f * HOME_BACKOFF_DEG, HOME_SEEK_VEL);
      else if (still) homingFailed("no click in a full turn");
      return;
    case Homing::Retreat:
      if (!still) return;
      if (pressed) homingFailed("the switch stays pressed");
      else turn(Homing::Touch, 4.0f * HOME_BACKOFF_DEG, HOME_TOUCH_VEL);
      return;
    case Homing::Touch:
      if (pressed) {
        baseIs(motion.cal.switchDeg);
        motion.stop();
        baseHomed_ = true;
        state_ = State::Active;
        say("OK base homed");
        home();
      } else if (still) {
        homingFailed("the second touch missed the switch");
      }
      return;
  }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
bool Robot::ready(const char *what) {
  goHome_ = GoHome::No;  // a new command replaces going home
  if (stopLatched_) say("ERR %s: stopped by the button, send 'wake' to go on", what);
  else if (state_ != State::Active) say("ERR %s: the arm is %s", what, stateText());
  else return true;
  return false;
}

bool Robot::moveAll(const float deg[NUM_JOINTS]) {
  float q[NUM_JOINTS];
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = deg[j];
  if (!baseHomed_) q[BASE] = motion.js[BASE].target;
  Problem p = motion.moveAll(q);
  if (p != Problem::None) say("ERR refused: %s", problemText(p));
  return p == Problem::None;
}

Problem Robot::startHome() {
  float q[NUM_JOINTS];
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = motion.cal.j[j].homeDeg;
  if (!baseHomed_) q[BASE] = motion.js[BASE].target;
  return motion.moveAll(q);
}

bool Robot::home() {
  if (!ready("home")) return false;
  goHome_ = GoHome::Direct;
  Problem p = startHome();
  if (p != Problem::None) return raiseThenHome(p);
  say("OK going home");
  return true;
}

// The straight way home is blocked by the table or a fold: go upright first.
bool Robot::raiseThenHome(Problem why) {
  float up[NUM_JOINTS] = {motion.js[BASE].target, 0, 0, 0, 0, motion.js[GRIP].target};
  goHome_ = GoHome::Raise;
  if (motion.moveAll(up) != Problem::None) {
    goHome_ = GoHome::No;
    say("ERR refused: %s", problemText(why));
    return false;
  }
  say("OK raising the arm, then going home");
  return true;
}

bool Robot::rest() {
  if (!ready("rest")) return false;
  float q[NUM_JOINTS];
  for (int j = 0; j < NUM_JOINTS; j++) q[j] = motion.cal.j[j].restDeg;
  if (!moveAll(q)) return false;
  state_ = State::Resting;
  say("OK going to rest");
  return true;
}

void Robot::stop() {
  goHome_ = GoHome::No;
  motion.stop();
  if (state_ == State::Homing) homingFailed("stopped");
  if (state_ == State::Resting) state_ = State::Active;
  if (state_ == State::Waking) release();
}

void Robot::release() {
  motion.stop();
  for (int j = 0; j < NUM_JOINTS; j++) {
    on_[j] = false;
    motion.js[j].vel = 0.0f;
    motion.js[j].target = motion.js[j].pos;
  }
  hw_.basePower(false);
  baseHomed_ = false;  // a limp base can be turned by hand
  state_ = State::Asleep;
}

bool Robot::moveJoint(int j, float deg) {
  if (!ready("move")) return false;
  if (j == BASE && !baseHomed_) {
    say("ERR the base is not homed: 'homebase'");
    return false;
  }
  float got = motion.moveJoint(j, deg);
  if (fabsf(got - deg) > 0.05f) say("OK %s -> %.1f (limited, asked %.1f)", JOINTS[j].name, got, deg);
  else say("OK %s -> %.1f", JOINTS[j].name, got);
  return true;
}

bool Robot::goTo(float x, float y, float z, float pitch, bool straight) {
  if (!ready("goto")) return false;
  if (!baseHomed_) {
    say("ERR the base is not homed: 'homebase'");
    return false;
  }
  ToolPose t{x, y, z, pitch};
  if (straight && std::isnan(pitch)) {
    float q[NUM_JOINTS];
    motion.targets(q);
    t.pitch = forwardKin(q).pitch;
  }
  Problem p = straight ? motion.lineTo(t) : motion.goTo(t, !std::isnan(pitch));
  if (p != Problem::None) say("ERR x %.0f y %.0f z %.0f: %s", x, y, z, problemText(p));
  else say("OK going to x %.1f y %.1f z %.1f pitch %.1f", x, y, z, t.pitch);
  return p == Problem::None;
}

// ---------------------------------------------------------------------------
// Handheld controller
// ---------------------------------------------------------------------------
void Robot::setControllerMode(bool on) {
  if (on == padMode_) return;
  padMode_ = on;
  padSeen_ = pad_;  // a button already held doesn't count as a press
  motion.stick(0, 0);
  for (Joint j : {BASE, WPITCH, WROLL, GRIP}) motion.jogJoint(j, 0);
  say("Control: %s", on ? "handheld controller" : "Home Assistant");
}

void Robot::onPad(const Pad &pad) {
  pad_ = pad;
  padAge_ = 0;
}

void Robot::setWristMode(bool on) {
  if (on == padWrist_) return;
  padWrist_ = on;
  motion.stick(0, 0);
  for (Joint j : {WPITCH, WROLL, GRIP}) motion.jogJoint(j, 0);
  say(on ? "Right stick: wrist tilt and roll" : "Right stick: claw and forward/back");
}

void Robot::tickPad() {
  if (!padMode_) return;
  bool fresh = padAge_ < PAD_TIMEOUT_MS;
  if (fresh) {  // buttons act once, when they go down
    if (pad_.wake && !padSeen_.wake) {
      if (state_ == State::Active && !stopLatched_) setWristMode(!padWrist_);
      else wake();
    }
    if (pad_.home && !padSeen_.home) home();
    if (pad_.rest && !padSeen_.rest) rest();
    padSeen_ = pad_;
  }
  if (pad_.leftX == 0 && pad_.leftY == 0 && pad_.rightX == 0 && pad_.rightY == 0) padBlocked_ = false;
  bool live = fresh && !padBlocked_ && state_ == State::Active && !stopLatched_;
  // Squared, so small stick movements are fine and full stick is fast.
  auto curve = [live](float v) { return live ? v * fabsf(v) : 0.0f; };
  motion.jogJoint(BASE, baseHomed_ ? -curve(pad_.leftX) : 0.0f);  // left = left
  float rightX = curve(pad_.rightX), rightY = curve(pad_.rightY), leftY = curve(pad_.leftY);
  if (live && (pad_.leftX != 0 || rightX != 0 || rightY != 0 || leftY != 0)) goHome_ = GoHome::No;
  if (padWrist_) {
    motion.stick(0, leftY);
    // Up/down needs the wrist to keep the claw's angle, so it goes first.
    motion.jogJoint(WPITCH, leftY == 0.0f ? -rightY : 0.0f);  // up = claw tips up
    motion.jogJoint(WROLL, rightX);                           // right = clockwise, seen from behind the claw
  } else {
    motion.jogJoint(GRIP, rightX);  // right = open
    motion.stick(rightY, leftY);
  }
}

// ---------------------------------------------------------------------------
// Calibration
// ---------------------------------------------------------------------------
bool Robot::save() {
  // Writing flash pauses the whole chip, which would jerk the stepper.
  if (motion.moving()) {
    say("ERR wait until the arm stands still");
    return false;
  }
  calSaved_ = hw_.save(motion.cal);
  say(calSaved_ ? "OK saved to flash" : "ERR saving failed");
  return calSaved_;
}

bool Robot::load() {
  if (state_ != State::Asleep) {  // live servos would jump
    say("ERR send 'release' first");
    return false;
  }
  Calibration c{};
  calSaved_ = hw_.load(c) && validCalibration(c);
  motion.cal = calSaved_ ? c : defaultCalibration();
  poseKnown_ = false;
  say(calSaved_ ? "OK calibration loaded from flash" : "OK no saved calibration: using defaults (UNCALIBRATED)");
  return true;
}

void Robot::defaults() {
  if (state_ != State::Asleep) {
    say("ERR send 'release' first");
    return;
  }
  motion.cal = defaultCalibration();
  calSaved_ = false;
  poseKnown_ = false;
  say("OK defaults loaded, not saved");
}

void Robot::flipBase() {
  motion.cal.baseDir = -motion.cal.baseDir;
  baseIs(motion.js[BASE].pos);  // so the new direction doesn't cause a jump
  homeBase();
}

bool Robot::zeroHere(int j) {
  if (j != BASE) {
    motion.cal.j[j].usAtZero = motion.pulseUs(j, motion.js[j].pos);
    motion.setPosition(j, 0.0f);
    return true;
  }
  if (!baseHomed_) {
    say("ERR the base is not homed: 'homebase'");
    return false;
  }
  motion.cal.switchDeg -= motion.js[BASE].pos;
  baseIs(0.0f);
  return true;
}

}  // namespace deskarm
