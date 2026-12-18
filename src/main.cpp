// Desk robot arm firmware: ESP32 + PCA9685, 6 servos.
// Serial command interface at 115200 baud. Type 'help'.
#include <Arduino.h>
#include "config.h"
#include "arm.h"
#include "storage.h"
#include "kinematics.h"

static Arm arm;

enum class Mode { Asleep, Waking, Active, Resting };
static Mode mode = Mode::Asleep;

static bool pcaOk = false;
static bool estopLatched = false;
static bool poseKnown = false;  // RAM pose is a better guess than the rest pose
static bool calDirty = false;
static bool calFromFlash = false;  // false = compiled defaults
static bool wasMoving = false;

// Wake energizes joints one at a time, from the gripper down to the base, so
// the inrush current is spread out and each joint jumps (if at all) alone.
static const uint8_t WAKE_ORDER[NUM_JOINTS] = {5, 4, 3, 2, 1, 0};
static uint8_t wakeStep = 0;
static uint32_t wakeNextMs = 0;
static float wakeFrom[NUM_JOINTS];

static uint32_t lastTickMs = 0;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static const char* modeName() {
  switch (mode) {
    case Mode::Asleep: return "asleep";
    case Mode::Waking: return "waking";
    case Mode::Active: return "active";
    case Mode::Resting: return "resting";
  }
  return "?";
}

static int parseJoint(const char* t) {
  if (!t) return -1;
  if (t[0] >= '0' && t[0] <= '9' && t[1] == '\0') {
    int j = t[0] - '0';
    return j < NUM_JOINTS ? j : -1;
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++)
    if (strcmp(t, JOINT_DEFAULTS[j].name) == 0) return j;
  return -1;
}

static bool parseFloat(const char* t, float& out) {
  if (!t) return false;
  char* end = nullptr;
  out = strtof(t, &end);
  return end != t && *end == '\0' && isfinite(out);
}

static bool requireActive() {
  if (estopLatched) { Serial.println(F("ERR e-stop latched: send 'clear'")); return false; }
  if (!pcaOk) { Serial.println(F("ERR no PCA9685")); return false; }
  if (mode != Mode::Active) {
    Serial.printf("ERR arm is %s: send 'wake' first\n", modeName());
    return false;
  }
  return true;
}

static bool requireStill(int j) {
  if (!requireActive()) return false;
  if (arm.js[j].pos != arm.js[j].target) { Serial.println(F("ERR joint still moving")); return false; }
  return true;
}

static void markDirty() {
  calDirty = true;
  Serial.println(F("  (calibration changed, not saved: send 'save')"));
}

static void moveCoordinated(const float* deg) {
  bool use[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) use[j] = true;
  arm.setTargetsCoordinated(deg, use);
}

static void goHome() {
  float t[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) t[j] = arm.cfg.j[j].homeDeg;
  moveCoordinated(t);
}

static void triggerEstop(const char* why) {
  estopLatched = true;
  if (mode == Mode::Waking || ESTOP_RELEASES) {
    arm.releaseAll();
    mode = Mode::Asleep;
    poseKnown = true;
    Serial.printf("ESTOP (%s): servos released (limp). Send 'clear', then 'wake'.\n", why);
  } else {
    arm.holdAll();
    if (mode == Mode::Resting) mode = Mode::Active;
    Serial.printf("ESTOP (%s): holding position. Send 'clear' to allow motion.\n", why);
  }
}

// ---------------------------------------------------------------------------
// Printing
// ---------------------------------------------------------------------------
static void printHelp() {
  Serial.println(F(
      "Joints: 0-5 or yaw shoulder elbow wpitch wroll grip. Angles in degrees.\n"
      "Power and safety\n"
      "  wake               energize joints one by one at the rest pose, then go home\n"
      "  home               move to the home pose\n"
      "  rest               move to the rest pose, then release all servos\n"
      "  release            cut pulses now: all servos go limp (the arm may fall)\n"
      "  stop               freeze where it is (servos keep holding)\n"
      "  estop              latched stop (hold or release, see config.h)\n"
      "  clear              un-latch an e-stop\n"
      "Motion\n"
      "  move J deg         move one joint (clamped to its soft limits)\n"
      "  moveall a b c d e f  move all joints together, '*' keeps a joint\n"
      "  jog J delta        move one joint by delta degrees\n"
      "  speed pct          speed and acceleration scale, 5-100 %\n"
      "  status             angles, targets, pulses\n"
      "Position (mm from the desk under the base, +Z up; pitch: 0 level, -90 down)\n"
      "  where              where the middle of the jaws is, and the claw pitch\n"
      "  goto x y z [pitch] move the jaws there (no pitch: the closest one that fits)\n"
      "Gripper (closing moves are slow)\n"
      "  grip               gripper angle and jaw gap\n"
      "  grip open          open fully\n"
      "  grip close         close slowly to a 1 mm gap\n"
      "  grip width mm      move the jaws to this gap at the tips\n"
      "  grip hold mm       close slowly on an object this wide, with a light squeeze\n"
      "Calibration (send 'save' afterwards)\n"
      "  jogus J us         move one joint to a raw pulse (ignores soft limits)\n"
      "  cal zero J         the joint is physically at 0 deg now\n"
      "  cal span J deg     the joint is physically at deg now (sets scale and direction)\n"
      "  cal flip J         reverse a joint's direction\n"
      "  limit J min max    soft limits\n"
      "  sethome J deg      home angle for one joint\n"
      "  setrest [J deg]    rest angle for one joint, or all joints = current pose\n"
      "  cal                show calibration\n"
      "  save | load | defaults   flash: write, re-read, or reset to compiled defaults"));
}

static void printStatus() {
  Serial.printf("mode=%s speed=%d%% estop=%s cal=%s\n", modeName(),
                (int)lroundf(arm.speedScale() * 100), estopLatched ? "LATCHED" : "off",
                calDirty ? "unsaved changes" : (calFromFlash ? "from flash" : "defaults (uncalibrated)"));
  Serial.println(F("J name      on     pos   target  pulse_us"));
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    const JointState& s = arm.js[j];
    Serial.printf("%u %-9s %-3s %7.1f %7.1f %7.0f\n", j, JOINT_DEFAULTS[j].name,
                  s.enabled ? "yes" : "no", s.pos, s.target, s.enabled ? arm.pulseUs(j) : 0.0f);
  }
}

static void printCal() {
  Serial.println(F("J name      us@0   us/deg    min    max   home   rest"));
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    const JointCal& c = arm.cfg.j[j];
    Serial.printf("%u %-9s %6.0f %7.3f %6.1f %6.1f %6.1f %6.1f\n", j, JOINT_DEFAULTS[j].name,
                  c.usAtZero, c.usPerDeg, c.minDeg, c.maxDeg, c.homeDeg, c.restDeg);
  }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
static void handleCommand(char* line) {
  for (char* p = line; *p; p++) *p = tolower(*p);
  char* argv[10];
  int argc = 0;
  for (char* tok = strtok(line, " \t,"); tok && argc < 10; tok = strtok(nullptr, " \t,"))
    argv[argc++] = tok;
  if (argc == 0) return;
  const char* cmd = argv[0];

  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) { printHelp(); return; }
  if (!strcmp(cmd, "status")) { printStatus(); return; }
  if (!strcmp(cmd, "cal") && argc == 1) { printCal(); return; }

  if (!strcmp(cmd, "estop")) { triggerEstop("command"); return; }
  if (!strcmp(cmd, "clear")) {
    if (ESTOP_PIN >= 0 && digitalRead(ESTOP_PIN) == LOW) {
      Serial.println(F("ERR e-stop button still pressed"));
      return;
    }
    estopLatched = false;
    Serial.println(F("OK e-stop cleared"));
    return;
  }
  if (!strcmp(cmd, "stop")) {
    arm.holdAll();
    if (mode == Mode::Resting) mode = Mode::Active;
    Serial.println(F("OK holding"));
    return;
  }
  if (!strcmp(cmd, "release")) {
    if (mode == Mode::Active || mode == Mode::Resting) poseKnown = true;
    arm.releaseAll();
    mode = Mode::Asleep;
    Serial.println(F("OK released: servos limp. Next 'wake' starts from the last commanded pose."));
    return;
  }

  if (!strcmp(cmd, "wake")) {
    if (estopLatched) { Serial.println(F("ERR e-stop latched: send 'clear'")); return; }
    if (!pcaOk) { Serial.println(F("ERR no PCA9685")); return; }
    if (mode != Mode::Asleep) { Serial.printf("ERR arm is %s\n", modeName()); return; }
    for (uint8_t j = 0; j < NUM_JOINTS; j++)
      wakeFrom[j] = poseKnown ? arm.js[j].pos : arm.cfg.j[j].restDeg;
    wakeStep = 0;
    wakeNextMs = millis();
    mode = Mode::Waking;
    Serial.println(poseKnown ? F("OK waking from last commanded pose")
                             : F("OK waking from rest pose"));
    return;
  }

  if (!strcmp(cmd, "home")) {
    if (!requireActive()) return;
    goHome();
    Serial.println(F("OK going home"));
    return;
  }
  if (!strcmp(cmd, "rest")) {
    if (!requireActive()) return;
    float t[NUM_JOINTS];
    for (uint8_t j = 0; j < NUM_JOINTS; j++) t[j] = arm.cfg.j[j].restDeg;
    moveCoordinated(t);
    mode = Mode::Resting;
    Serial.println(F("OK moving to rest, then releasing"));
    return;
  }

  if (!strcmp(cmd, "speed")) {
    float pct;
    if (argc != 2 || !parseFloat(argv[1], pct)) { Serial.println(F("ERR usage: speed pct")); return; }
    arm.setSpeedScale(pct / 100.0f);
    Serial.printf("OK speed %d%%\n", (int)lroundf(arm.speedScale() * 100));
    return;
  }

  if (!strcmp(cmd, "grip")) {
    const char* sub = argc >= 2 ? argv[1] : "";
    JointState& g = arm.js[GRIP_JOINT];
    if (argc == 1) {
      Serial.printf("OK grip %.1f deg, jaw gap %.1f mm (target %.1f deg, %.1f mm)\n", g.pos,
                    gripGapMm(g.pos), g.target, gripGapMm(g.target));
      return;
    }
    float want, mm = 0.0f;
    if (!strcmp(sub, "open") && argc == 2) {
      want = GRIP_OPEN_DEG;
    } else if (!strcmp(sub, "close") && argc == 2) {
      want = GRIP_CLOSED_DEG;
    } else if ((!strcmp(sub, "width") || !strcmp(sub, "hold")) && argc == 3 && parseFloat(argv[2], mm)) {
      if (!strcmp(sub, "hold")) mm -= GRIP_SQUEEZE_MM;
      want = gripDegForGap(mm);
    } else {
      Serial.println(F("ERR usage: grip [open | close | width mm | hold mm]"));
      return;
    }
    if (!requireActive()) return;
    float got = arm.setTarget(GRIP_JOINT, want);
    // Same "OK name -> deg" shape as 'move', so the simulator's slider follows.
    Serial.printf("OK grip -> %.1f (jaw gap %.1f mm%s)\n", got, gripGapMm(got),
                  got < g.pos ? ", closing slowly" : "");
    return;
  }

  if (!strcmp(cmd, "move") || !strcmp(cmd, "jog")) {
    float v;
    int j = argc == 3 ? parseJoint(argv[1]) : -1;
    if (j < 0 || !parseFloat(argv[2], v)) { Serial.printf("ERR usage: %s J deg\n", cmd); return; }
    if (!requireActive()) return;
    float want = !strcmp(cmd, "jog") ? arm.js[j].target + v : v;
    float got = arm.setTarget(j, want);
    if (fabsf(got - want) > 0.01f)
      Serial.printf("OK %s -> %.1f (clamped from %.1f)\n", JOINT_DEFAULTS[j].name, got, want);
    else
      Serial.printf("OK %s -> %.1f\n", JOINT_DEFAULTS[j].name, got);
    return;
  }

  if (!strcmp(cmd, "moveall")) {
    if (argc != 1 + NUM_JOINTS) { Serial.println(F("ERR usage: moveall a b c d e f ('*' = keep)")); return; }
    float t[NUM_JOINTS];
    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
      if (!strcmp(argv[1 + j], "*")) { t[j] = arm.js[j].target; continue; }
      if (!parseFloat(argv[1 + j], t[j])) { Serial.printf("ERR bad angle '%s'\n", argv[1 + j]); return; }
    }
    if (!requireActive()) return;
    moveCoordinated(t);
    Serial.print(F("OK moving to"));
    for (uint8_t j = 0; j < NUM_JOINTS; j++) Serial.printf(" %.1f", arm.js[j].target);
    Serial.println();
    return;
  }

  if (!strcmp(cmd, "where")) {
    float q[NUM_JOINTS], t[NUM_JOINTS];
    for (uint8_t j = 0; j < NUM_JOINTS; j++) { q[j] = arm.js[j].pos; t[j] = arm.js[j].target; }
    ToolPose p = forwardKin(q), pt = forwardKin(t);
    Serial.printf("OK at x %.1f y %.1f z %.1f pitch %.1f (target x %.1f y %.1f z %.1f pitch %.1f)\n",
                  p.x, p.y, p.z, p.pitch, pt.x, pt.y, pt.z, pt.pitch);
    return;
  }

  if (!strcmp(cmd, "goto")) {
    ToolPose want;
    bool pitchGiven = argc == 5;
    if ((argc != 4 && argc != 5) || !parseFloat(argv[1], want.x) || !parseFloat(argv[2], want.y) ||
        !parseFloat(argv[3], want.z) || (pitchGiven && !parseFloat(argv[4], want.pitch))) {
      Serial.println(F("ERR usage: goto x y z [pitch]"));
      return;
    }
    if (!requireActive()) return;
    JointRange lim;
    float near[NUM_JOINTS], q[NUM_JOINTS];
    for (uint8_t j = 0; j < NUM_JOINTS; j++) near[j] = q[j] = arm.js[j].target;
    for (uint8_t j = 0; j < 4; j++) { lim.lo[j] = arm.cfg.j[j].minDeg; lim.hi[j] = arm.cfg.j[j].maxDeg; }
    IkStatus st;
    if (pitchGiven) {
      st = inverseKin(want, lim, near, q);
    } else {
      want.pitch = forwardKin(near).pitch;  // keep the claw angle if it can
      st = inverseKinAnyPitch(want, lim, near, q, &want.pitch);
    }
    if (st != IkStatus::Ok) {
      Serial.printf("ERR x %.1f y %.1f z %.1f%s: %s\n", want.x, want.y, want.z,
                    pitchGiven ? " at that pitch" : "", ikStatusText(st));
      return;
    }
    bool use[NUM_JOINTS] = {true, true, true, true, false, false};  // roll and grip stay
    arm.setTargetsCoordinated(q, use);
    Serial.printf("OK going to x %.1f y %.1f z %.1f pitch %.1f: joints %.1f %.1f %.1f %.1f\n",
                  want.x, want.y, want.z, want.pitch, q[0], q[1], q[2], q[3]);
    return;
  }

  if (!strcmp(cmd, "jogus")) {
    float us;
    int j = argc == 3 ? parseJoint(argv[1]) : -1;
    if (j < 0 || !parseFloat(argv[2], us)) { Serial.println(F("ERR usage: jogus J us")); return; }
    if (!requireActive()) return;
    float got = arm.setTarget(j, arm.degForPulse(j, us), true);
    Serial.printf("OK %s -> %.0f us (%.1f deg with current cal)\n", JOINT_DEFAULTS[j].name,
                  arm.cfg.j[j].usAtZero + arm.cfg.j[j].usPerDeg * got, got);
    return;
  }

  if (!strcmp(cmd, "cal")) {
    const char* sub = argv[1];
    int j = argc >= 3 ? parseJoint(argv[2]) : -1;
    if (j < 0) { Serial.println(F("ERR usage: cal zero|span|flip J ...")); return; }
    JointCal& c = arm.cfg.j[j];
    JointState& s = arm.js[j];
    if (!strcmp(sub, "zero") && argc == 3) {
      if (!requireStill(j)) return;
      c.usAtZero = arm.pulseUs(j);  // same pulse, now called 0 deg
      s.pos = s.target = 0.0f;
      Serial.printf("OK %s zero = %.0f us\n", JOINT_DEFAULTS[j].name, c.usAtZero);
      markDirty();
      return;
    }
    if (!strcmp(sub, "span") && argc == 4) {
      float deg;
      if (!parseFloat(argv[3], deg) || fabsf(deg) < 20.0f) {
        Serial.println(F("ERR span angle must be at least 20 deg from zero"));
        return;
      }
      if (!requireStill(j)) return;
      float us = arm.pulseUs(j);
      float per = (us - c.usAtZero) / deg;
      if (fabsf(per) < 3.0f || fabsf(per) > 20.0f) {
        Serial.printf("ERR %.2f us/deg looks wrong (expect about 7-11). Run 'cal zero' first?\n", per);
        return;
      }
      c.usPerDeg = per;
      s.pos = s.target = deg;
      Serial.printf("OK %s %.3f us/deg\n", JOINT_DEFAULTS[j].name, per);
      markDirty();
      return;
    }
    if (!strcmp(sub, "flip") && argc == 3) {
      if (mode == Mode::Active && !requireStill(j)) return;
      c.usPerDeg = -c.usPerDeg;
      s.pos = -s.pos;  // keep the same physical pulse
      s.target = s.pos;
      Serial.printf("OK %s direction flipped\n", JOINT_DEFAULTS[j].name);
      markDirty();
      return;
    }
    Serial.println(F("ERR usage: cal zero J | cal span J deg | cal flip J"));
    return;
  }

  if (!strcmp(cmd, "limit")) {
    float lo, hi;
    int j = argc == 4 ? parseJoint(argv[1]) : -1;
    if (j < 0 || !parseFloat(argv[2], lo) || !parseFloat(argv[3], hi) || lo >= hi) {
      Serial.println(F("ERR usage: limit J min max"));
      return;
    }
    if (j == GRIP_JOINT && (lo < GRIP_CLOSED_DEG || hi > GRIP_OPEN_DEG)) {
      Serial.printf("ERR grip limits must stay within %.0f .. %.0f (closed .. open)\n",
                    GRIP_CLOSED_DEG, GRIP_OPEN_DEG);
      return;
    }
    arm.cfg.j[j].minDeg = lo;
    arm.cfg.j[j].maxDeg = hi;
    Serial.printf("OK %s limits %.1f .. %.1f\n", JOINT_DEFAULTS[j].name, lo, hi);
    markDirty();
    return;
  }

  if (!strcmp(cmd, "sethome") || !strcmp(cmd, "setrest")) {
    bool home = !strcmp(cmd, "sethome");
    if (!home && argc == 1) {
      if (!requireActive()) return;
      for (uint8_t j = 0; j < NUM_JOINTS; j++) arm.cfg.j[j].restDeg = arm.js[j].pos;
      Serial.println(F("OK rest pose = current pose"));
      markDirty();
      return;
    }
    float deg;
    int j = argc == 3 ? parseJoint(argv[1]) : -1;
    if (j < 0 || !parseFloat(argv[2], deg)) { Serial.printf("ERR usage: %s J deg\n", cmd); return; }
    (home ? arm.cfg.j[j].homeDeg : arm.cfg.j[j].restDeg) = deg;
    Serial.printf("OK %s %s = %.1f\n", JOINT_DEFAULTS[j].name, home ? "home" : "rest", deg);
    markDirty();
    return;
  }

  if (!strcmp(cmd, "save")) {
    if (saveStored(arm.cfg)) {
      calDirty = false;
      calFromFlash = true;
      Serial.println(F("OK saved to flash"));
    }
    else Serial.println(F("ERR save failed"));
    return;
  }
  if (!strcmp(cmd, "load") || !strcmp(cmd, "defaults")) {
    // Changing the pulse mapping under live servos would make them jump.
    if (mode != Mode::Asleep) { Serial.println(F("ERR send 'rest' or 'release' first")); return; }
    if (!strcmp(cmd, "load")) {
      calFromFlash = loadStored(arm.cfg);
      Serial.println(calFromFlash ? F("OK loaded from flash")
                                  : F("OK nothing saved: compiled defaults loaded"));
    } else {
      loadDefaults(arm.cfg);
      calFromFlash = false;
      Serial.println(F("OK compiled defaults loaded (not saved)"));
    }
    calDirty = false;
    poseKnown = false;
    return;
  }

  Serial.printf("ERR unknown command '%s' (try 'help')\n", cmd);
}

// ---------------------------------------------------------------------------
// Loop pieces
// ---------------------------------------------------------------------------
static void readSerial() {
  static char buf[128];
  static size_t len = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (len > 0) {
        buf[len] = '\0';
        handleCommand(buf);
        len = 0;
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

static void pollEstop() {
  if (ESTOP_PIN < 0) return;
  static uint32_t lowSince = 0;
  if (digitalRead(ESTOP_PIN) == LOW) {
    if (lowSince == 0) lowSince = millis() | 1;
    if (!estopLatched && millis() - lowSince >= 20) triggerEstop("button");
  } else {
    lowSince = 0;
  }
}

static void serviceModes(uint32_t now) {
  if (mode == Mode::Waking && (int32_t)(now - wakeNextMs) >= 0) {
    if (wakeStep < NUM_JOINTS) {
      uint8_t j = WAKE_ORDER[wakeStep++];
      arm.enable(j, wakeFrom[j]);
      Serial.printf("  %s on at %.1f\n", JOINT_DEFAULTS[j].name, arm.js[j].pos);
      wakeNextMs = now + WAKE_STAGGER_MS;
    } else {
      mode = Mode::Active;
      poseKnown = true;
      goHome();
      Serial.println(F("OK awake, going home"));
    }
  }

  bool moving = arm.moving();
  if (mode == Mode::Resting && !moving) {
    arm.releaseAll();
    mode = Mode::Asleep;
    poseKnown = false;  // next wake starts from the configured rest pose
    Serial.println(F("OK at rest, servos released"));
  } else if (mode == Mode::Active && wasMoving && !moving) {
    Serial.println(F("DONE"));
  }
  wasMoving = moving;
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  if (ESTOP_PIN >= 0) pinMode(ESTOP_PIN, INPUT_PULLUP);

  calFromFlash = loadStored(arm.cfg);
  Serial.println(F("\nDesk arm firmware 0.1"));
  Serial.println(calFromFlash ?F("Calibration loaded from flash.")
                        : F("No saved calibration: using compiled defaults (UNCALIBRATED)."));

  pcaOk = arm.begin();
  if (!pcaOk) {
    Serial.printf("ERR PCA9685 not found at 0x%02X. Check SDA=%d SCL=%d, VCC=3V3, GND. Then reset.\n",
                  PCA9685_ADDR, I2C_SDA, I2C_SCL);
  }
  Serial.println(F("Servos are limp. Send 'wake' to energize, 'help' for commands."));
  lastTickMs = millis();
}

void loop() {
  readSerial();
  pollEstop();
  uint32_t now = millis();
  if (now - lastTickMs >= CONTROL_PERIOD_MS) {
    float dt = (now - lastTickMs) / 1000.0f;
    if (dt > 0.05f) dt = 0.05f;
    lastTickMs = now;
    if (pcaOk) arm.update(dt);
    serviceModes(now);
  }
}
