#pragma once
// What the arm code needs from the outside world. The ESP32 version is
// hardware_esp32.cpp, the PC simulator's is sim/sim_main.cpp and the tests
// have their own, so everything else runs unchanged in all three.
#include "config.h"

namespace deskarm {

class Hardware {
 public:
  virtual ~Hardware() = default;
  // Servos: pulse length for each joint in microseconds, 0 = off (limp).
  virtual void writeServos(const float us[NUM_JOINTS]) = 0;
  virtual bool servosOk() = 0;                   // the PCA9685 answers
  // Base stepper, in microsteps, positive = counter-clockwise.
  virtual void basePower(bool on) = 0;
  virtual void baseMoveTo(int32_t step) = 0;     // be there by the next tick
  virtual void baseSetStep(int32_t step) = 0;    // renumber the position, no motion
  // Inputs.
  virtual bool baseSwitch() = 0;                 // true = pressed, unplugged or broken wire
  virtual bool stopButton() = 0;                 // true = pressed
  // Calibration in flash.
  virtual bool load(Calibration &c) = 0;
  virtual bool save(const Calibration &c) = 0;
  // A line of text for the log.
  virtual void log(const char *line) = 0;
};

}  // namespace deskarm
