// PC stand-in for the ESP32 I2C bus: every device answers.
#pragma once
#include <stdint.h>

class TwoWire {
 public:
  bool begin(int = -1, int = -1) { return true; }
  void beginTransmission(uint8_t) {}
  uint8_t endTransmission() { return 0; }
  void setClock(uint32_t) {}
};

extern TwoWire Wire;
