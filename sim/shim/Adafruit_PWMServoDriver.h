// PC stand-in for the Adafruit PCA9685 library. Records what the firmware
// writes to each channel so the simulator can turn it into servo pulses.
#pragma once
#include <stdint.h>
#include "Wire.h"

class Adafruit_PWMServoDriver {
 public:
  explicit Adafruit_PWMServoDriver(uint8_t addr = 0x40, TwoWire& i2c = Wire) { (void)addr; (void)i2c; }
  bool begin(uint8_t prescale = 0);
  void setOscillatorFrequency(uint32_t freq);
  void setPWMFreq(float freq);
  uint8_t readPrescale();
  uint8_t setPWM(uint8_t num, uint16_t on, uint16_t off);
};

// Simulator access to the fake chip.
extern uint16_t simPwmOff[16];  // 4096 = full off (no pulses)
extern uint8_t simPrescale;
