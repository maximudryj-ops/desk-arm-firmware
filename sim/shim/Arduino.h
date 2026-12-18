// PC stand-in for the parts of Arduino.h the firmware uses.
// Lets src/*.cpp compile unchanged for the simulator.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <algorithm>

using std::max;
using std::min;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper*>(s))

uint32_t millis();
void delay(uint32_t ms);
void pinMode(int pin, int mode);
int digitalRead(int pin);

class SimSerial {
 public:
  void begin(unsigned long) {}
  int available();
  int read();
  size_t print(const char* s);
  size_t print(const __FlashStringHelper* s) { return print(reinterpret_cast<const char*>(s)); }
  size_t println(const char* s);
  size_t println(const __FlashStringHelper* s) { return println(reinterpret_cast<const char*>(s)); }
  size_t println();
  size_t printf(const char* fmt, ...);
};

extern SimSerial Serial;
