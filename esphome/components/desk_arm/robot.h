#pragma once
// The arm as a whole: powering up, finding the base position, going home and
// to rest, the stop button, and the handheld controller's sticks.
//
//   asleep -> waking -> homing -> active -> resting -> asleep
//
// Waking powers the servos one by one, then raises the arm straight up.
// Homing turns the base until the switch clicks, so the angle is known.
#include "hardware.h"
#include "motion.h"

namespace deskarm {

enum class State { Asleep, Waking, Homing, Active, Resting };

// Latest input from the handheld controller: sticks -1..1, right/up positive.
struct Pad {
  float leftX = 0, leftY = 0, rightX = 0, rightY = 0;
  bool wake = false, home = false, rest = false;
};

class Robot {
 public:
  explicit Robot(Hardware &hw) : hw_(hw) {}
  Motion motion;

  void begin();
  void tick(float dt);  // call every TICK_MS

  // --- Commands. Each returns false, and logs why, when it is refused.
  bool wake();     // power up and home; also releases the stop button's latch
  bool home();
  bool rest();     // go to the rest pose, then limp if the pose was set with 'setrest'
  void stop();     // brake and hold
  void release();  // everything limp now: the arm may fall
  bool homeBase();
  bool moveJoint(int j, float deg);
  bool moveAll(const float deg[NUM_JOINTS]);
  // Jaws to x, y, z (mm); pitch NAN = closest possible. straight = in a line.
  bool goTo(float x, float y, float z, float pitch, bool straight);
  bool ready(const char *what);  // awake and allowed to move?

  // --- Handheld controller. It is ignored unless controller mode is on.
  void setControllerMode(bool on);
  bool controllerMode() const { return padMode_; }
  // The right stick tilts and rolls the wrist instead of driving the claw.
  // The controller's wake button switches this while the arm is awake.
  bool wristMode() const { return padWrist_; }
  void onPad(const Pad &pad);
  bool padConnected() const { return padAge_ < 1000; }

  // --- State.
  State state() const { return state_; }
  const char *stateText() const;
  bool baseHomed() const { return baseHomed_; }
  bool servoOn(int j) const { return on_[j]; }
  bool usingSavedCalibration() const { return calSaved_; }

  // --- Calibration.
  bool save();
  bool load();
  void defaults();
  bool zeroHere(int j);        // the joint is physically at 0 now
  void flipBase();             // reverse the stepper, then home again
  void say(const char *fmt, ...) __attribute__((format(printf, 2, 3)));

 private:
  enum class Homing { Raise, Clear, Seek, Retreat, Touch };
  void tickWake();
  void tickHoming(bool pressed);
  void homingFailed(const char *why);
  void tickInputs();
  void tickPad();
  void setWristMode(bool on);
  Problem startHome();
  bool raiseThenHome(Problem why);
  void writeOutputs();
  void baseIs(float deg);  // renumber the base

  Hardware &hw_;
  State state_ = State::Asleep;
  uint32_t now_ = 0;  // ms, counted from the ticks
  bool on_[NUM_JOINTS]{};  // powered
  bool baseHomed_ = false;
  bool poseKnown_ = false;  // the commanded pose is a better guess than the rest pose
  bool stopLatched_ = false;
  bool calSaved_ = false;
  bool wasMoving_ = false;
  int switchTicks_ = 0, stopTicks_ = 0;  // debounce

  int wakeStep_ = 0;
  uint32_t wakeNext_ = 0;
  Homing homing_ = Homing::Raise;
  float homingFrom_ = 0.0f;

  // Going home: straight there, or upright first if something is in the way.
  enum class GoHome { No, Direct, Raise } goHome_ = GoHome::No;

  bool padMode_ = false, padWrist_ = false;
  bool padBlocked_ = false;  // a stick move was cut short: centre the sticks first
  Pad pad_, padSeen_;
  uint32_t padAge_ = 1000000;  // ms since the last packet
};

}  // namespace deskarm
