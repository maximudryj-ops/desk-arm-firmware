#pragma once
#include <stdint.h>
#include "config.h"

// Per-joint calibration, kept in ESP32 flash (NVS) by 'save'.
struct JointCal {
  float usAtZero;
  float usPerDeg;
  float minDeg;
  float maxDeg;
  float homeDeg;
  float restDeg;
};

struct Stored {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;
  JointCal j[NUM_JOINTS];
};

void loadDefaults(Stored& s);
// Returns true if a valid calibration was read; otherwise fills defaults.
bool loadStored(Stored& s);
bool saveStored(const Stored& s);
