#include "storage.h"
#include <Preferences.h>

static const char* NS = "deskarm";
static const char* KEY = "cal";
static const uint32_t MAGIC = 0x41524D31;  // "ARM1"
static const uint16_t VERSION = 1;

void loadDefaults(Stored& s) {
  s.magic = MAGIC;
  s.version = VERSION;
  s.reserved = 0;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    const JointDefaults& d = JOINT_DEFAULTS[i];
    s.j[i] = {d.usAtZero, d.usPerDeg, d.minDeg, d.maxDeg, d.homeDeg, d.restDeg};
  }
}

bool loadStored(Stored& s) {
  Preferences p;
  bool ok = false;
  if (p.begin(NS, true)) {
    if (p.getBytesLength(KEY) == sizeof(Stored)) {
      p.getBytes(KEY, &s, sizeof(Stored));
      ok = (s.magic == MAGIC && s.version == VERSION);
    }
    p.end();
  }
  if (!ok) loadDefaults(s);
  return ok;
}

bool saveStored(const Stored& s) {
  Preferences p;
  if (!p.begin(NS, false)) return false;
  size_t n = p.putBytes(KEY, &s, sizeof(Stored));
  p.end();
  return n == sizeof(Stored);
}
