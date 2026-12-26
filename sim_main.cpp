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
#include <atomic>
#include <chrono>
#include <deque>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include "console.h"

#ifdef _WIN32
extern "C" __declspec(dllimport) unsigned int __stdcall timeBeginPeriod(unsigned int);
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

static std::mutex gLock;
static std::deque<std::string> gLines;
static std::atomic<bool> gDone{false};

static void readInput() {
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.rfind("#wait", 0) == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(atol(line.c_str() + 5)));
      continue;
    }
    std::lock_guard<std::mutex> guard(gLock);
    gLines.push_back(line);
  }
  gDone = true;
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
  std::thread(readInput).detach();

  auto start = std::chrono::steady_clock::now(), next = start;
  for (uint32_t tick = 1, idle = 0; idle < 50; tick++) {  // half a second after the input ends
    next += std::chrono::milliseconds(TICK_MS);
    std::this_thread::sleep_until(next);
    {
      std::lock_guard<std::mutex> guard(gLock);
      for (; !gLines.empty(); gLines.pop_front())
        if (!gLines.front().empty()) handle(robot, hw, gLines.front());
    }
    robot.tick(TICK_MS / 1000.0f);
    if (telemetry && tick % 2 == 0)
      printf("@P %u %.2f %d %d %.1f %.1f %.1f %.1f %.1f\n", tick * TICK_MS, hw.turret, hw.power, hw.baseSwitch(),
             hw.us[1], hw.us[2], hw.us[3], hw.us[4], hw.us[5]);
    fflush(stdout);
    idle = gDone ? idle + 1 : 0;
  }
  return 0;
}
