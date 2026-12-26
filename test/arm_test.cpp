// Tests for the arm code, run on a PC against a pretend arm. From the repo root:
//   C=esphome/components/desk_arm
//   g++ -std=gnu++17 -O2 -Wall -I $C test/arm_test.cpp $C/{config,kinematics,motion,robot,console}.cpp -o arm_test && ./arm_test
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include "console.h"

using namespace deskarm;

static int fails = 0;
#define CHECK(ok, ...) do { if (!(ok)) { fails++; if (fails < 30) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); puts(""); } } } while (0)
static float rnd(float lo, float hi) { return lo + (hi - lo) * (rand() / (float) RAND_MAX); }

// The pretend arm: remembers pulses, turns a base motor, clicks a switch.
struct FakeArm : Hardware {
  float us[NUM_JOINTS]{};
  bool power = false, board = true, unplugged = false, button = false, stored = false;
  int32_t step = 0;
  double turret = 20;  // real angle at power-up, unknown to the code
  Calibration flash{};
  std::vector<std::string> lines;
  void writeServos(const float p[NUM_JOINTS]) override { memcpy(us, p, sizeof us); }
  bool servosOk() override { return board; }
  void basePower(bool on) override { power = on; }
  void baseMoveTo(int32_t s) override { if (power) turret += (s - step) / STEPS_PER_DEG; step = s; }
  void baseSetStep(int32_t s) override { step = s; }
  bool baseSwitch() override { double a = fmod(turret + 720, 360); return unplugged || (a > 176 && a < 184); }
  bool stopButton() override { return button; }
  bool load(Calibration &c) override { if (stored) c = flash; return stored; }
  bool save(const Calibration &c) override { flash = c; return stored = true; }
  void log(const char *l) override { lines.push_back(l); }
  bool said(const char *t) const { for (auto &l : lines) if (l.find(t) != std::string::npos) return true; return false; }
};

struct Rig {
  FakeArm hw;
  Robot r{hw};
  float last[NUM_JOINTS]{}, lastV[NUM_JOINTS]{};
  double turretMin = 1e9, turretMax = -1e9;
  bool watch = false;
  static inline float lowest = 1e9f, jerk = 0;
  Rig() { r.begin(); }
  // One tick, checking that every rule holds.
  void tick() {
    float before[NUM_JOINTS], q[NUM_JOINTS];
    r.motion.positions(before);
    r.tick(TICK_MS / 1000.0f);
    r.motion.positions(q);
    turretMin = fmin(turretMin, hw.turret);
    turretMax = fmax(turretMax, hw.turret);
    if (!watch) return;
    for (int j = 0; j < NUM_JOINTS; j++) {
      const JointCal &c = r.motion.cal.j[j];
      CHECK(q[j] > c.minDeg - 0.05f && q[j] < c.maxDeg + 0.05f, "%s at %.2f is past its limit", JOINTS[j].name, q[j]);
      float v = (q[j] - before[j]) * 1000 / TICK_MS, a = (v - lastV[j]) * 1000 / TICK_MS;
      CHECK(fabsf(v) < JOINTS[j].maxVel * 1.05f, "%s at %.1f deg/s", JOINTS[j].name, v);
      if (j == BASE) CHECK(fabsf(a) < 1.4f * JOINTS[j].maxAcc * STOP_ACC_FACTOR, "base jerked, %.0f deg/s2", a);
      if (j == GRIP) CHECK(v > -GRIP_CLOSE_VEL - 0.5f, "jaws closing at %.1f deg/s", v);
      if (j == BASE) jerk = fmaxf(jerk, fabsf(a));
      lastV[j] = v;
    }
    CHECK(q[ELBOW] + q[WPITCH] < MAX_ELBOW_PLUS_WRIST + 0.05f, "elbow + wrist %.2f", q[ELBOW] + q[WPITCH]);
    CHECK(q[SHOULDER] + q[ELBOW] < MAX_SHOULDER_PLUS_ELBOW + 0.05f, "shoulder + elbow %.2f", q[SHOULDER] + q[ELBOW]);
    lowest = fminf(lowest, lowestPoint(q));
    CHECK(lowestPoint(q) > TABLE_CLEARANCE - 1.0f, "lowest part at %.2f mm", lowestPoint(q));
    CHECK(fabs(hw.turret - q[BASE]) < 0.3, "turret really at %.2f, code says %.2f", hw.turret, q[BASE]);
  }
  void run(float seconds) { for (int i = 0; i < seconds * 1000 / TICK_MS; i++) tick(); }
  void settle() { for (int i = 0; i < 6000 && (r.motion.moving() || r.state() != State::Active); i++) tick(); }
  std::string lastCmd;
  void cmd(const char *c) { lastCmd = c; hw.lines.clear(); runCommand(r, c); }
  void up() { cmd("wake"); settle(); watch = true; cmd("speed 100"); }
  bool atHome() {
    for (int j = SHOULDER; j <= WROLL; j++) if (fabsf(r.motion.js[j].pos - r.motion.cal.j[j].homeDeg) > .01f) return false;
    return true;
  }
  ToolPose at() { float q[NUM_JOINTS]; r.motion.positions(q); return forwardKin(q); }
};

static float dist(const ToolPose &a, const ToolPose &b) { return sqrtf(powf(a.x - b.x, 2) + powf(a.y - b.y, 2) + powf(a.z - b.z, 2)); }

static void testKinematics() {
  float zero[NUM_JOINTS] = {0}, q[NUM_JOINTS];
  ToolPose up = forwardKin(zero);
  CHECK(fabsf(up.x) < .01f && fabsf(up.y - 4.5f) < .01f && fabsf(up.z - 549) < .01f && fabsf(up.pitch - 90) < .01f, "straight up");
  float out[NUM_JOINTS] = {0, 90, 0, 0, 0, 0};
  CHECK(fabsf(forwardKin(out).x - 384) < .01f && fabsf(forwardKin(out).z - 165) < .01f, "straight out");  // 392 to the tips

  // Worked example: 200 mm out, 30 mm up, claw straight down.
  Calibration cal = defaultCalibration();
  CHECK(inverseKin({200, 0, 30, -90}, cal, zero, q) == Problem::None, "table pick");
  CHECK(fabsf(q[1] - 57.6f) < .1f && fabsf(q[2] - 77.1f) < .1f && fabsf(q[3] - 45.3f) < .1f, "got %.1f %.1f %.1f", q[1], q[2], q[3]);

  // Any safe pose -> position -> joints -> same position, inside every limit.
  int n = 0;
  float worst = 0;
  while (n < 20000) {
    float p[NUM_JOINTS];
    for (int j = 0; j < NUM_JOINTS; j++) p[j] = rnd(JOINTS[j].minDeg, JOINTS[j].maxDeg);
    if (checkPose(p, zero) != Problem::None) continue;
    n++;
    ToolPose t = forwardKin(p);
    Problem pr = inverseKin(t, cal, p, q);
    CHECK(pr == Problem::None, "pose not found: %s", problemText(pr));
    if (pr != Problem::None) continue;
    worst = fmaxf(worst, dist(t, forwardKin(q)));
    for (int j = 0; j < 4; j++) CHECK(q[j] > JOINTS[j].minDeg - .02f && q[j] < JOINTS[j].maxDeg + .02f, "limit");
  }
  CHECK(worst < 0.05f, "round trip error %.3f mm", worst);
  // The design's pick range: claw down, 130 to 250 mm from the turret axis.
  for (int r = 130; r <= 250; r += 10)
    CHECK(inverseKin({(float) r, 0, 15, -90}, cal, zero, q) == Problem::None, "pick at %d mm", r);
  CHECK(inverseKin({200, 0, 5, -90}, cal, zero, q) == Problem::Table, "table");
  CHECK(inverseKin({500, 0, 100, 0}, cal, zero, q) == Problem::OutOfReach, "far");
  float fold[NUM_JOINTS] = {0, 0, 120, 90, 0, 0}, fold2[NUM_JOINTS] = {0, 95, 120, -60, 0, 0};
  CHECK(checkPose(fold, zero) == Problem::FoldElbowWrist, "fold 1");
  CHECK(checkPose(fold2, zero) == Problem::FoldShoulderElbow, "fold 2");
  CHECK(fabsf(gripGapMm(0) - 1) < .01f && fabsf(gripGapMm(35) - 62.2f) < .1f && fabsf(gripGapMm(gripDegForGap(30)) - 30) < .01f, "grip");
}

static void testHoming() {
  for (double start : {-169.0, -90.0, 0.0, 20.0, 169.0, 178.0}) {
    Rig t;
    t.hw.turret = start;
    t.cmd("wake");
    t.settle();
    CHECK(t.r.baseHomed(), "not homed from %.0f", start);
    CHECK(fabs(t.hw.turret) < 0.5, "from %.0f: front is at %.2f", start, t.hw.turret);
    CHECK(t.turretMin > -185 && t.turretMax < 190, "wires wound up: %.0f to %.0f", t.turretMin, t.turretMax);
  }
  Rig u;  // switch not connected: servos still work, the base does not
  u.hw.unplugged = true;
  u.cmd("wake");
  u.settle();
  CHECK(!u.r.baseHomed() && u.r.state() == State::Active && fabs(u.hw.turret - 20) < 26, "unplugged switch");
  u.cmd("move base 10"); CHECK(u.hw.said("not homed"), "unhomed base moved");
  u.cmd("move shoulder 20"); u.settle(); CHECK(fabsf(u.r.motion.js[1].pos - 20) < .01f, "servo without base");
  u.hw.unplugged = false; u.cmd("homebase"); u.settle(); CHECK(u.r.baseHomed(), "retry");
  u.cmd("move base 60"); u.run(0.5); u.hw.unplugged = true; u.run(0.5);
  CHECK(!u.r.baseHomed() && !u.r.motion.moving(), "wire broke while turning");
}

static void testMoves() {
  Rig t;
  t.up();
  CHECK(t.atHome() && dist(t.at(), {200, 4.5f, 100, 0}) < 2 && fabsf(t.at().pitch + 90) < .5f, "home should point down");
  t.cmd("goto 200 0 60 -90"); t.settle();
  CHECK(dist(t.at(), {200, 0, 60, 0}) < .1f && fabsf(t.at().pitch + 90) < .1f, "goto");
  // A line really is straight.
  t.cmd("line 180 120 90 -90");
  float worst = 0;
  while (t.r.motion.moving()) {
    t.tick();
    ToolPose p = t.at();
    float f = ((p.x - 200) * -20 + p.y * 120 + (p.z - 60) * 30) / (400 + 14400 + 900);
    worst = fmaxf(worst, dist(p, {200 - 20 * f, 120 * f, 60 + 30 * f, 0}));
  }
  CHECK(dist(t.at(), {180, 120, 90, 0}) < .1f && worst < .1f, "line: off by %.2f mm", worst);
  t.cmd("goto 220 0 90 -90"); t.run(.2); t.cmd("grip open"); t.settle();
  CHECK(t.r.motion.js[5].pos == 35 && fabsf(t.at().x - 220) < .1f, "gripper during a move");
  t.cmd("goto 200 0 2 -90"); CHECK(t.hw.said("table"), "into the table");
  t.cmd("move elbow 120"); t.settle();
  t.cmd("move wpitch 90"); t.settle();  // too far a fold: tick() checks that it stops
  t.cmd("moveall 0 0 0 0 0 10"); t.settle();
  t.cmd("move shoulder 95"); t.settle();
  t.cmd("move elbow 40"); t.settle();
  t.cmd("move wpitch 90"); t.settle();
  float low[NUM_JOINTS];
  t.r.motion.positions(low);
  CHECK(low[3] < 89 && lowestPoint(low) > 2.9f, "wrist should stop just above the table, is at %.1f", low[3]);
  t.cmd("home"); t.settle();
  CHECK(t.atHome(), "home");
  // From here the straight way home goes through the table: upright first.
  t.cmd("moveall 0 0 0 0 0 0"); t.settle(); t.cmd("moveall 0 75 110 -65 90 0"); t.settle();
  t.cmd("home"); CHECK(t.hw.said("raising"), "no detour"); t.settle(); CHECK(t.atHome(), "home after a detour");
  // Stop button: brakes, holds, and stays latched until 'wake'.
  t.cmd("move base 150"); t.run(1);
  t.hw.button = true; t.run(.5);
  CHECK(!t.r.motion.moving(), "still moving after the stop button");
  t.cmd("wake"); CHECK(t.hw.said("still pressed"), "latch");
  t.hw.button = false; t.run(.1);
  t.cmd("move base 0"); CHECK(t.hw.said("ERR"), "moved while latched");
  t.cmd("wake"); t.cmd("move base 0"); t.settle();
  CHECK(fabsf(t.r.motion.js[0].pos) < .01f && fabs(t.hw.turret) < .5, "steps lost");
  // Reversing the stepper must not make it jump.
  t.cmd("move base 40"); t.settle(); t.watch = false;
  double was = t.hw.turret;
  t.cmd("cal flip base"); t.run(.05); CHECK(fabs(t.hw.turret - was) < 1, "jumped to %.1f", t.hw.turret);
  t.run(1); t.cmd("stop"); t.settle(); t.cmd("cal flip base"); t.settle(); CHECK(t.r.baseHomed(), "homed after flipping back");
  // Rest keeps power until a rest pose is saved.
  t.cmd("rest"); t.run(3); CHECK(t.hw.us[1] > 0, "dropped the arm");
  t.cmd("setrest"); t.cmd("rest"); t.run(3); CHECK(t.hw.us[1] == 0 && !t.hw.power, "should be limp");
}

static void testController() {
  Rig t;
  t.up();
  t.cmd("goto 200 0 80 -90"); t.settle();
  Pad p;
  auto hold = [&](float s) { for (int i = 0; i < s * 100; i++) { t.r.onPad(p); t.tick(); } };
  p.leftY = -1; hold(1); CHECK(fabsf(t.at().z - 80) < .1f, "controller mode is off");
  t.r.setControllerMode(true);
  p.leftY = -.7f; hold(4);
  CHECK(fabsf(t.at().x - 200) < .3f && fabsf(t.at().pitch + 90) < .3f, "down is not straight: x %.2f", t.at().x);
  float q[NUM_JOINTS]; t.r.motion.positions(q);
  CHECK(lowestPoint(q) < 6, "stopped %.1f mm above the table", lowestPoint(q));
  p.leftY = 0; p.rightY = 1; hold(3);
  CHECK(t.at().x > 235, "forward to %.1f", t.at().x);
  float z = t.at().z;
  p.rightY = -1; hold(1); CHECK(fabsf(t.at().z - z) < .3f, "back is not level");
  p.rightY = 0; p.leftX = -1; hold(1); CHECK(t.r.motion.js[0].pos > 20, "left stick left");
  t.run(1);  // packets stop
  CHECK(!t.r.motion.moving() && t.r.padConnected() == false, "lost controller");
  p.leftX = 0; p.rightX = 1; hold(1); CHECK(t.r.motion.js[5].pos > 30, "open");
  p.rightX = 0; p.home = true; hold(8); CHECK(t.atHome(), "home button");
  p.home = false; hold(.1);
  // The wake button gives the right stick to the wrist, and back.
  const JointState *js = t.r.motion.js;
  auto press = [&] { p.wake = true; hold(.1); p.wake = false; hold(.1); };
  press(); CHECK(t.r.wristMode() && t.hw.said("wrist"), "wrist mode");
  float grip = js[GRIP].pos, tilt = js[WPITCH].pos, x = t.at().x;
  p.rightY = 1; hold(1); p.rightY = 0; hold(1);
  CHECK(js[WPITCH].pos < tilt - 20 && js[SHOULDER].pos == 41 && js[ELBOW].pos == 70, "tilt up to %.1f", js[WPITCH].pos);
  p.rightX = 1; hold(3); p.rightX = 0; hold(1);
  CHECK(fabsf(js[WROLL].pos - 90) < .1f && js[GRIP].pos == grip, "roll to %.1f", js[WROLL].pos);
  p.rightY = -1; hold(4); p.rightY = 0; hold(1);
  CHECK(js[ELBOW].pos + js[WPITCH].pos > 139 && !t.r.motion.moving(), "tilt down to the fold limit, is at %.1f", js[WPITCH].pos);
  p.rightY = 1; hold(.8); p.leftY = 1; hold(.8);  // up/down wins over tilting
  float phi = t.at().pitch, up = t.at().z; hold(.3);
  CHECK(t.at().z > up + 5 && fabsf(t.at().pitch - phi) < .1f, "up while tilting");
  p.leftY = p.rightY = 0; hold(1); press(); CHECK(!t.r.wristMode(), "wrist mode off");
  x = t.at().x; p.rightY = -1; hold(.5); CHECK(t.at().x < x - 5, "stick drives the claw again");
  p.rightY = 0; hold(1);
}

static void testCalibration() {
  Rig t;
  t.up();
  t.watch = false;
  t.cmd("jogus shoulder 1600"); t.settle();
  t.cmd("cal zero shoulder"); CHECK(fabsf(t.hw.us[1] - 1600) < 1 && t.r.motion.js[1].pos == 0, "zero");
  t.cmd("jogus shoulder 1300"); t.settle();
  t.cmd("cal span shoulder 45"); t.tick(); CHECK(fabsf(t.hw.us[1] - 1300) < 1, "span moved the servo");
  CHECK(fabsf(t.r.motion.cal.j[1].usPerDeg + 6.667f) < .01f, "span");
  t.cmd("limit elbow 0 130"); CHECK(t.hw.said("design allows"), "limit widened");
  t.cmd("limit elbow 0 90"); t.cmd("moveall 0 0 0 0 0 10"); t.settle(); t.cmd("move elbow 110"); t.settle(); CHECK(fabsf(t.r.motion.js[2].pos - 90) < .01f, "narrow limit");
  t.cmd("move base 5"); t.settle(); t.cmd("cal zero base"); CHECK(fabsf(t.r.motion.cal.switchDeg - 171) < .01f, "base zero");
  t.cmd("save");
  Robot again(t.hw);
  again.begin();
  CHECK(again.usingSavedCalibration() && again.motion.cal.j[2].maxDeg == 90, "load");
  t.hw.flash.version = 1; Robot old(t.hw); old.begin(); CHECK(!old.usingSavedCalibration(), "old calibration");
}

// Thousands of random commands, interrupting each other. tick() checks that
// nothing breaks a limit, folds too far, touches the table or loses steps.
static void testRandom() {
  int asked = 0, homeBlocked = 0, stuck = 0;
  for (int seed = 0; seed < 40; seed++) {
    srand(seed);
    Rig t;
    t.up();
    char c[96];
    for (int i = 0; i < 150; i++) {
      Pad p;
      int k = rand() % 9, j = rand() % NUM_JOINTS;
      t.r.setControllerMode(false);
      if (k < 3) snprintf(c, sizeof c, "move %d %.1f", j, rnd(JOINTS[j].minDeg - 10, JOINTS[j].maxDeg + 10));
      else if (k == 3) snprintf(c, sizeof c, "moveall %.0f %.0f %.0f %.0f %.0f %.0f", rnd(-170, 170), rnd(-45, 95), rnd(0, 120), rnd(-90, 90), rnd(-90, 90), rnd(0, 35));
      else if (k == 4) snprintf(c, sizeof c, "goto %.0f %.0f %.0f", rnd(-300, 300), rnd(-300, 300), rnd(0, 400));
      else if (k == 5) snprintf(c, sizeof c, "line %.0f %.0f %.0f", rnd(-300, 300), rnd(-300, 300), rnd(0, 400));
      else if (k == 6) snprintf(c, sizeof c, "stop");
      else snprintf(c, sizeof c, "speed %.0f", rnd(20, 100));
      t.cmd(c);
      if (k == 8) { t.r.setControllerMode(true); p.leftX = rnd(-1, 1); p.leftY = rnd(-1, 1); p.rightX = rnd(-1, 1); p.rightY = rnd(-1, 1); }
      if (k == 8 && rand() % 2) { t.r.onPad(p); t.tick(); p.wake = true; if (rand() % 3 == 0) p.leftY = 0; }
      int ticks = (int) rnd(10, 300);
      for (int n = 0; n < ticks; n++) { if (k == 8) t.r.onPad(p); t.tick(); }
      if (i % 10 == 9) {  // home must work from anywhere
        t.r.setControllerMode(false);
        t.cmd("stop"); t.settle(); t.cmd("speed 100"); t.cmd("home");
        asked++;
        if (t.hw.said("raising")) homeBlocked++;
        t.settle();
        if (!t.atHome()) {
          stuck++;
          printf("home not reached: %s\n", t.hw.lines.back().c_str());
        }
      }
    }
  }
  printf("random: home asked %d times, went up first %d, not reached %d\n", asked, homeBlocked, stuck);
  printf("random: lowest part %.2f mm above the table, base at most %.0f deg/s2\n", Rig::lowest, Rig::jerk);
  CHECK(stuck == 0, "home not reached");
}

int main() {
  testKinematics();
  testHoming();
  testMoves();
  testController();
  testCalibration();
  testRandom();
  printf(fails ? "FAILED: %d checks\n" : "all passed\n", fails);
  return fails != 0;
}
