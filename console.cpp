#include "console.h"
#include <ctype.h>
#include <cmath>
#include <stdlib.h>
#include <string.h>

namespace deskarm {

static const char *const HELP[] = {
    "Joints: base shoulder elbow wpitch wroll grip, or 0-5. Angles in deg, positions in mm.",
    "wake | home | rest | stop      power up and home, go home, go to rest, brake and hold",
    "release                        everything limp now (the arm may fall)",
    "homebase                       find the base position again",
    "move J deg | jog J delta       one joint",
    "moveall a b c d e f            all joints together, * keeps one",
    "goto x y z [pitch]             jaws to a point (pitch: 0 level, -90 down)",
    "line x y z [pitch]             same, in a straight line",
    "where | status | cal           jaw position, joints, calibration",
    "speed pct                      5-100",
    "grip open | close              or: grip width mm, grip hold mm",
    "jogus J us                     raw servo pulse, skips the limits (calibration)",
    "cal zero J                     the joint is physically at 0 now",
    "cal span J deg                 the joint is physically at deg now",
    "cal flip J                     reverse a joint",
    "limit J min max                narrow a joint's range",
    "sethome | setrest              store the current pose",
    "save | load | defaults         calibration in flash",
};

static int parseJoint(const char *t) {
  if (isdigit((unsigned char) t[0]) && t[1] == '\0') return t[0] - '0' < NUM_JOINTS ? t[0] - '0' : -1;
  for (int j = 0; j < NUM_JOINTS; j++)
    if (strcmp(t, JOINTS[j].name) == 0) return j;
  return -1;
}

static bool parseNumber(const char *t, float &out) {
  char *end;
  out = strtof(t, &end);
  return end != t && *end == '\0' && std::isfinite(out);
}

static void changed(Robot &r) { r.say("   changed, not saved yet: send 'save'"); }

static void printStatus(Robot &r) {
  r.say("%s, speed %d%%, %s calibration, %s control", r.stateText(), (int) lroundf(r.motion.speed() * 100),
        r.usingSavedCalibration() ? "saved" : "default", r.controllerMode() ? "controller" : "Home Assistant");
  for (int j = 0; j < NUM_JOINTS; j++) {
    const JointState &s = r.motion.js[j];
    r.say("%d %-9s %-3s at %7.1f  target %7.1f  %4.0f us", j, JOINTS[j].name, r.servoOn(j) ? "on" : "off", s.pos,
          s.target, j == BASE ? 0.0f : r.motion.pulseUs(j, s.pos));
  }
}

static void printCal(Robot &r) {
  const Calibration &c = r.motion.cal;
  for (int j = 0; j < NUM_JOINTS; j++)
    r.say("%d %-9s zero %5.0f us  %7.3f us/deg  limits %6.1f %6.1f  home %6.1f  rest %6.1f", j, JOINTS[j].name,
          c.j[j].usAtZero, c.j[j].usPerDeg, c.j[j].minDeg, c.j[j].maxDeg, c.j[j].homeDeg, c.j[j].restDeg);
  r.say("base switch at %.1f deg, stepper direction %+.0f, rest pose %s", c.switchDeg, c.baseDir,
        c.restSet ? "saved" : "not set");
}

static void grip(Robot &r, int argc, char **argv) {
  float mm, deg;
  const JointState &g = r.motion.js[GRIP];
  if (argc == 1) return r.say("OK grip %.1f deg, jaw gap %.1f mm", g.pos, gripGapMm(g.pos));
  if (argc == 2 && !strcmp(argv[1], "open")) deg = JOINTS[GRIP].maxDeg;
  else if (argc == 2 && !strcmp(argv[1], "close")) deg = JOINTS[GRIP].minDeg;
  else if (argc == 3 && !strcmp(argv[1], "width") && parseNumber(argv[2], mm)) deg = gripDegForGap(mm);
  else if (argc == 3 && !strcmp(argv[1], "hold") && parseNumber(argv[2], mm)) deg = gripDegForGap(mm - GRIP_SQUEEZE_MM);
  else return r.say("ERR usage: grip [open | close | width mm | hold mm]");
  r.moveJoint(GRIP, deg);
}

static void calibrate(Robot &r, int argc, char **argv) {
  int j = argc >= 3 ? parseJoint(argv[2]) : -1;
  if (j < 0) return r.say("ERR usage: cal [zero J | span J deg | flip J]");
  JointCal &c = r.motion.cal.j[j];
  float deg;
  if (!r.ready("cal")) return;
  if (r.motion.moving()) return r.say("ERR wait until the arm stands still");
  if (!strcmp(argv[1], "zero") && argc == 3) {
    if (!r.zeroHere(j)) return;
    if (j == BASE) {
      r.say("OK base: this is the front now, switch at %.1f deg", r.motion.cal.switchDeg);
      return changed(r);
    }
  } else if (!strcmp(argv[1], "span") && argc == 4 && j != BASE && parseNumber(argv[3], deg)) {
    if (fabsf(deg) < 20.0f) return r.say("ERR use an angle at least 20 deg from zero");
    float per = (r.motion.pulseUs(j, r.motion.js[j].pos) - c.usAtZero) / deg;
    if (fabsf(per) < 3.0f || fabsf(per) > 20.0f)
      return r.say("ERR %.2f us/deg can't be right (expect 7 to 11). 'cal zero' first?", per);
    c.usPerDeg = per;
    r.motion.setPosition(j, deg);
  } else if (!strcmp(argv[1], "flip") && argc == 3) {
    if (j == BASE) {
      r.say("OK base reversed: homing again");
      changed(r);
      return r.flipBase();
    }
    c.usPerDeg = -c.usPerDeg;
    r.motion.setPosition(j, -r.motion.js[j].pos);  // same pulse, other sign
  } else {
    return r.say("ERR usage: cal [zero J | span J deg | flip J]");
  }
  r.say("OK %s: zero %.0f us, %.3f us/deg", JOINTS[j].name, c.usAtZero, c.usPerDeg);
  changed(r);
}

void runCommand(Robot &r, const char *line) {
  char buf[128], *argv[10];
  int argc = 0;
  strncpy(buf, line, sizeof buf - 1);
  buf[sizeof buf - 1] = '\0';
  for (char *p = buf; *p; p++) *p = tolower((unsigned char) *p);
  char *save = nullptr;
  for (char *t = strtok_r(buf, " \t,\r\n", &save); t && argc < 10; t = strtok_r(nullptr, " \t,\r\n", &save)) argv[argc++] = t;
  if (argc == 0) return;
  auto is = [&](const char *name) { return !strcmp(argv[0], name); };
  Motion &m = r.motion;
  int j = argc >= 2 ? parseJoint(argv[1]) : -1;
  float v[NUM_JOINTS];

  if (is("help")) {
    for (const char *h : HELP) r.say("%s", h);
  } else if (is("wake")) {
    r.wake();
  } else if (is("home")) {
    r.home();
  } else if (is("rest")) {
    r.rest();
  } else if (is("stop")) {
    r.stop();
    r.say("OK stopping");
  } else if (is("release")) {
    r.release();
    r.say("OK everything is limp");
  } else if (is("homebase")) {
    r.homeBase();
  } else if (is("status")) {
    printStatus(r);
  } else if (is("where")) {
    float q[NUM_JOINTS];
    m.positions(q);
    ToolPose p = forwardKin(q);
    r.say("OK at x %.1f y %.1f z %.1f pitch %.1f, lowest part %.0f mm above the table", p.x, p.y, p.z, p.pitch,
          lowestPoint(q));
  } else if (is("speed")) {
    if (argc != 2 || !parseNumber(argv[1], v[0])) return r.say("ERR usage: speed pct");
    m.setSpeed(v[0] / 100.0f);
    r.say("OK speed %d%%", (int) lroundf(m.speed() * 100));
  } else if (is("grip")) {
    grip(r, argc, argv);
  } else if (is("move") || is("jog")) {
    if (argc != 3 || j < 0 || !parseNumber(argv[2], v[0])) return r.say("ERR usage: %s J deg", argv[0]);
    r.moveJoint(j, is("jog") ? m.js[j].target + v[0] : v[0]);
  } else if (is("moveall")) {
    if (argc != 1 + NUM_JOINTS) return r.say("ERR usage: moveall a b c d e f (* keeps a joint)");
    for (int i = 0; i < NUM_JOINTS; i++) {
      if (!strcmp(argv[1 + i], "*")) v[i] = m.js[i].target;
      else if (!parseNumber(argv[1 + i], v[i])) return r.say("ERR bad angle '%s'", argv[1 + i]);
    }
    if (r.ready("moveall") && r.moveAll(v)) r.say("OK moving");
  } else if (is("goto") || is("line")) {
    v[3] = NAN;
    bool good = argc == 4 || argc == 5;
    for (int i = 1; good && i < argc; i++) good = parseNumber(argv[i], v[i - 1]);
    if (!good) return r.say("ERR usage: %s x y z [pitch]", argv[0]);
    r.goTo(v[0], v[1], v[2], v[3], is("line"));
  } else if (is("jogus")) {
    if (argc != 3 || j <= BASE || !parseNumber(argv[2], v[0])) return r.say("ERR usage: jogus J us (servos only)");
    if (!r.ready("jogus")) return;
    if (m.moving()) return r.say("ERR wait until the arm stands still");
    m.moveRaw(j, m.degForPulse(j, v[0]), JOINTS[j].maxVel * m.speed());
    r.say("OK %s -> %.0f us", JOINTS[j].name, m.pulseUs(j, m.js[j].target));
  } else if (is("cal")) {
    if (argc == 1) printCal(r);
    else calibrate(r, argc, argv);
  } else if (is("limit")) {
    if (argc != 4 || j < 0 || !parseNumber(argv[2], v[0]) || !parseNumber(argv[3], v[1]) || v[0] >= v[1])
      return r.say("ERR usage: limit J min max");
    if (v[0] < JOINTS[j].minDeg || v[1] > JOINTS[j].maxDeg)
      return r.say("ERR the design allows %s only %.0f to %.0f", JOINTS[j].name, JOINTS[j].minDeg, JOINTS[j].maxDeg);
    m.cal.j[j].minDeg = v[0];
    m.cal.j[j].maxDeg = v[1];
    r.say("OK %s limits %.1f to %.1f", JOINTS[j].name, v[0], v[1]);
    changed(r);
  } else if (is("sethome") || is("setrest")) {
    if (!r.ready(argv[0])) return;
    if (m.moving()) return r.say("ERR wait until the arm stands still");
    for (int i = 0; i < NUM_JOINTS; i++) (is("sethome") ? m.cal.j[i].homeDeg : m.cal.j[i].restDeg) = m.js[i].pos;
    if (is("setrest")) m.cal.restSet = 1;
    r.say("OK %s pose = current pose", is("sethome") ? "home" : "rest");
    changed(r);
  } else if (is("save")) {
    r.save();
  } else if (is("load")) {
    r.load();
  } else if (is("defaults")) {
    r.defaults();
  } else {
    r.say("ERR unknown command '%s' (try 'help')", argv[0]);
  }
}

}  // namespace deskarm
