// Runs the real arm code on a PC with pretend hardware.
//
//   stdin   commands, one per line (see console.cpp), and lines starting with #
//           that act on the pretend hardware:
//             #pad lx ly rx ry buttons   controller packet, sticks -100..100
//             #controller 0|1            the "Controller mode" switch
//             #button 0|1                the stop button
//             #switch 0|1                1 = base switch unplugged
//             #wait ms                   pause before the next line (scripts)
//   stdout  the arm's log, and 50 times a second
//             @P ms turret_deg motor_on switch us1 us2 us3 us4 us5
//
// Flag: --no-telemetry leaves the @P lines out.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <chrono>
#include <fstream>
#include <string>
#include "console.h"

// No std::thread here: some Windows g++ builds don't have it.
#ifdef _WIN32
#include <windows.h>  // after console.h: it redefines words such as "near"
#include <mmsystem.h>
#else
#include <poll.h>
#include <unistd.h>
#endif

using namespace deskarm;

static const float SWITCH_FROM = 176.0f, SWITCH_TO = 184.0f;  // where the turret's bump presses the switch

struct SimHardware : Hardware {
  float us[NUM_JOINTS]{};
  bool power = false, button = false, unplugged = false;
  int32_t step = 0;
  double turret = 20.0;  // where someone left it; the code has to find out

  void writeServos(const float p[NUM_JOINTS]) override { memcpy(us, p, sizeof us); }
  bool servosOk() override { return true; }
  void basePower(bool on) override { power = on; }
  void baseMoveTo(int32_t s) override {
    if (power) turret += (s - step) / STEPS_PER_DEG;
    step = s;
  }
  void baseSetStep(int32_t s) override { step = s; }
  bool baseSwitch() override {
    double a = fmod(turret + 720.0, 360.0);
    return unplugged || (a > SWITCH_FROM && a < SWITCH_TO);
  }
  bool stopButton() override { return button; }
  static std::string file() {
    const char *dir = getenv("SIM_FLASH_DIR");
    return std::string(dir ? dir : ".") + "/flash.bin";
  }
  bool load(Calibration &c) override {
    std::ifstream f(file(), std::ios::binary);
    return f.read((char *) &c, sizeof c) && f.gcount() == sizeof c;
  }
  bool save(const Calibration &c) override {
    std::ofstream f(file(), std::ios::binary | std::ios::trunc);
    return bool(f.write((const char *) &c, sizeof c));
  }
  void log(const char *line) override { puts(line); }
};

static void sleepMs(int ms) {
#ifdef _WIN32
  Sleep(ms);
#else
  usleep(ms * 1000);
#endif
}

// Adds whatever has arrived on stdin to 'text', without waiting for more.
// False once stdin is closed.
static bool readInput(std::string &text) {
  char buf[4096];
#ifdef _WIN32
  HANDLE in = GetStdHandle(STD_INPUT_HANDLE);
  DWORD ready = 0, got = 0;
  if (GetFileType(in) == FILE_TYPE_PIPE) {
    if (!PeekNamedPipe(in, nullptr, 0, nullptr, &ready, nullptr)) return false;
    if (ready == 0) return true;
  }
  if (!ReadFile(in, buf, sizeof buf, &got, nullptr) || got == 0) return false;
#else
  pollfd in{0, POLLIN, 0};
  if (poll(&in, 1, 0) <= 0) return true;
  ssize_t got = read(0, buf, sizeof buf);
  if (got <= 0) return false;
#endif
  text.append(buf, got);
  return true;
}

static void handle(Robot &robot, SimHardware &hw, const std::string &line) {
  int a = 0, b = 0, c = 0, d = 0, e = 0;
  if (line[0] != '#') return runCommand(robot, line.c_str());
  if (sscanf(line.c_str(), "#pad %d %d %d %d %d", &a, &b, &c, &d, &e) == 5) {
    Pad p;
    p.leftX = a / 100.0f, p.leftY = b / 100.0f, p.rightX = c / 100.0f, p.rightY = d / 100.0f;
    p.wake = e & 1, p.home = e & 2, p.rest = e & 4;
    robot.onPad(p);
  } else if (sscanf(line.c_str(), "#controller %d", &a) == 1) {
    robot.setControllerMode(a);
  } else if (sscanf(line.c_str(), "#button %d", &a) == 1) {
    hw.button = a;
  } else if (sscanf(line.c_str(), "#switch %d", &a) == 1) {
    hw.unplugged = a;
  }
}

int main(int argc, char **argv) {
  bool telemetry = !(argc > 1 && !strcmp(argv[1], "--no-telemetry"));
#ifdef _WIN32
  timeBeginPeriod(1);  // otherwise sleeps are 15 ms long
#endif
  setvbuf(stdout, nullptr, _IOFBF, 1 << 16);
  SimHardware hw;
  Robot robot(hw);
  robot.begin();

  std::string input;
  bool open = true;
  uint32_t now = 0, waitUntil = 0, idle = 0;  // ms
  auto start = std::chrono::steady_clock::now();
  while (idle < 500) {  // stops half a second after the last command
    now += TICK_MS;
    using std::chrono::milliseconds;
    auto early = std::chrono::duration_cast<milliseconds>(start + milliseconds(now) - std::chrono::steady_clock::now());
    if (early.count() > 0) sleepMs((int) early.count());

    if (open && !readInput(input)) {
      open = false;
      input += '\n';  // the last line may not have one
    }
    for (size_t end; now >= waitUntil && (end = input.find('\n')) != std::string::npos;) {
      std::string line = input.substr(0, end);
      input.erase(0, end + 1);
      if (!line.empty() && line.back() == '\r') line.pop_back();
      if (line.compare(0, 5, "#wait") == 0) waitUntil = now + atol(line.c_str() + 5);
      else if (!line.empty()) handle(robot, hw, line);
    }

    robot.tick(TICK_MS / 1000.0f);
    if (telemetry && now % 20 == 0)
      printf("@P %u %.2f %d %d %.1f %.1f %.1f %.1f %.1f\n", (unsigned) now, hw.turret, hw.power, hw.baseSwitch(),
             hw.us[1], hw.us[2], hw.us[3], hw.us[4], hw.us[5]);
    fflush(stdout);
    idle = !open && input.empty() && now >= waitUntil ? idle + TICK_MS : 0;
  }
  return 0;
}
