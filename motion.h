#pragma once
// Moves the joints. Holds the commanded angle of every joint and advances it
// a little on each tick, within the speed, joint, folding and table limits.
//
// Three kinds of motion:
//   ramp   one joint speeds up, cruises and slows down on its own (sliders)
//   path   base, shoulder, elbow and wrist move together, either straight in
//          joint angles ('goto', home, rest) or with the jaws on a straight
//          line. The whole path is checked before it starts.
//   stick  the jaws follow the controller's sticks until they are released
// Wrist roll can ramp or join a path. The gripper always ramps.
#include "config.h"
#include "kinematics.h"

namespace deskarm {

struct JointState {
  float pos = 0.0f;     // commanded angle now, deg
  float vel = 0.0f;     // deg/s
  float target = 0.0f;  // where it is going
  float vCap = 0.0f;    // extra speed cap for this move, 0 = none
  bool braking = false; // stopping hard after stop()
  bool jogging = false; // following a stick
};

class Motion {
 public:
  Calibration cal = defaultCalibration();
  JointState js[NUM_JOINTS];

  // --- Moves. Targets outside the joint limits are pulled back to the limit.
  // One joint. Stops short of a fold or the table; returns the target used.
  float moveJoint(int j, float deg);
  // Joints base..wrist roll together, then the gripper.
  Problem moveAll(const float deg[NUM_JOINTS]);
  // Jaws to a position: joints together, or along a straight line. Without
  // keepPitch the closest possible pitch is used and written to t.
  Problem goTo(ToolPose &t, bool keepPitch);
  Problem lineTo(const ToolPose &t);
  // Sticks: jaws forward and up, or one joint, each -1..1 of the full speed.
  // Call every tick; 0 slows to a stop.
  void stick(float forward, float up) { stickA_ = forward; stickZ_ = up; }
  void jogJoint(int j, float amount);
  // Brake to a halt: quick, but gentle enough that the stepper keeps its steps.
  // A path or stick move brakes along its own line, so the jaws don't dip.
  void stop();

  // --- Calibration and homing: these skip the joint, folding and table limits.
  void moveRaw(int j, float deg, float maxVel);
  // The joint is really at 'deg' now: renumber it without moving.
  void setPosition(int j, float deg);
  float pulseUs(int j, float deg) const { return cal.j[j].usAtZero + cal.j[j].usPerDeg * deg; }
  float degForPulse(int j, float us) const { return (us - cal.j[j].usAtZero) / cal.j[j].usPerDeg; }

  // --- State.
  void update(float dt);
  bool moving() const;
  void positions(float q[NUM_JOINTS]) const;
  void targets(float q[NUM_JOINTS]) const;
  // 0.05 to 1. Takes effect once the arm stands still, so a running move can
  // always brake as planned.
  void setSpeed(float scale);
  float speed() const { return nextSpeed_; }
  // Why the last motion was cut short, once. None if it wasn't.
  Problem takeProblem();

 private:
  enum class Mode { Ramp, JointPath, LinePath, Stick };
  float maxVel(int j) const { return JOINTS[j].maxVel * speed_; }
  float maxAcc(int j) const { return JOINTS[j].maxAcc * speed_; }
  float clamp(int j, float deg) const;
  bool drives(int j) const;
  bool armStill() const;                       // base..wrist roll at rest
  Problem start(Mode mode, const float q[NUM_JOINTS], const ToolPose &line);
  bool pathPoint(float s, const float near[NUM_JOINTS], float q[NUM_JOINTS]) const;
  Problem checkPath();
  Problem planLineSpeed();
  bool stepPath(float dt, float q[NUM_JOINTS]);  // false if it had to give up
  void stepStick(float dt, float q[NUM_JOINTS]);
  float overspeed(const float q[NUM_JOINTS], float dt) const;
  void stepRamp(int j, float dt);

  float speed_ = DEFAULT_SPEED, nextSpeed_ = DEFAULT_SPEED;
  Mode mode_ = Mode::Ramp;
  Problem problem_ = Problem::None;
  bool unguarded_ = false;  // a raw move is running

  // Path: s runs from 0 to len_ (1 for joint paths, mm for lines).
  float from_[NUM_JOINTS]{}, to_[NUM_JOINTS]{};
  ToolPose lineFrom_{}, lineTo_{};
  float s_ = 0.0f, v_ = 0.0f, len_ = 0.0f;
  // Lines: the fastest allowed speed at evenly spaced points, so the arm slows
  // down before a stretch where a joint has to turn quickly.
  static constexpr int LINE_POINTS = 128;
  float lineSpeed_[LINE_POINTS + 1]{}, lineAcc_ = 0.0f;
  float gripAfter_ = 0.0f;  // where the gripper goes once the path is done, NAN = stays
  float brake_ = 0.0f;  // while stopping: how fast v_ or the stick speed drops, per s

  // A move asked for while a path was running: that one brakes first.
  enum class Queued { None, Joint, JointPath, LinePath } queued_ = Queued::None;
  int queuedJoint_ = 0;
  float queuedTo_[NUM_JOINTS]{};
  ToolPose queuedLine_{};

  // Sticks: wanted (-1..1) and actual (mm/s) jaw speed, and where the jaws should be.
  float stickA_ = 0.0f, stickZ_ = 0.0f, velA_ = 0.0f, velZ_ = 0.0f;
  PlanePose plane_{};
};

}  // namespace deskarm
