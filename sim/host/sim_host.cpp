// Runs the real firmware (src/*.cpp) on a PC.
//
//  stdin  -> the firmware's Serial input (one command per line)
//  stdout <- the firmware's Serial output, plus telemetry lines:
//            "@P <ms> us0 us1 us2 us3 us4 us5"   pulse per channel, 0 = off
//
// Lines starting with '#' are for the simulator, not the firmware:
//   #wait <ms>   pause before reading the next line (for scripted tests)
//   anything else after '#' is a comment
//
// Flags: --no-telemetry   don't print @P lines (for typing by hand)
#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include <Wire.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <deque>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#ifdef _WIN32
// Declared by hand: windows.h clashes with Arduino names such as INPUT.
extern "C" __declspec(dllimport) unsigned int __stdcall timeBeginPeriod(unsigned int);
#endif

void setup();
void loop();

// ---------------------------------------------------------------------------
// Time and pins
// ---------------------------------------------------------------------------
static const auto kStart = std::chrono::steady_clock::now();

uint32_t millis() {
  return (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - kStart).count();
}
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void pinMode(int, int) {}
int digitalRead(int) { return HIGH; }  // e-stop button never pressed

// ---------------------------------------------------------------------------
// Serial
// ---------------------------------------------------------------------------
SimSerial Serial;
static std::mutex gInMutex;
static std::deque<char> gIn;
static std::atomic<bool> gStdinClosed{false};

int SimSerial::available() {
  std::lock_guard<std::mutex> lock(gInMutex);
  return (int)gIn.size();
}
int SimSerial::read() {
  std::lock_guard<std::mutex> lock(gInMutex);
  if (gIn.empty()) return -1;
  char c = gIn.front();
  gIn.pop_front();
  return (unsigned char)c;
}
size_t SimSerial::print(const char* s) { return fputs(s, stdout) >= 0 ? strlen(s) : 0; }
size_t SimSerial::println(const char* s) { return print(s) + println(); }
size_t SimSerial::println() { fputc('\n', stdout); return 1; }
size_t SimSerial::printf(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = vfprintf(stdout, fmt, ap);
  va_end(ap);
  return n > 0 ? (size_t)n : 0;
}

static void stdinThread() {
  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (!line.empty() && line[0] == '#') {
      if (line.rfind("#wait", 0) == 0) delay((uint32_t)atol(line.c_str() + 5));
      continue;
    }
    std::lock_guard<std::mutex> lock(gInMutex);
    for (char c : line) gIn.push_back(c);
    gIn.push_back('\n');
  }
  gStdinClosed = true;
}

// ---------------------------------------------------------------------------
// I2C and PCA9685
// ---------------------------------------------------------------------------
TwoWire Wire;
uint16_t simPwmOff[16];
uint8_t simPrescale = 30;
static uint32_t gConfiguredOsc = 25000000;
// The chip's real oscillator. Matches PCA9685_OSC_HZ in config.h, so pulses
// come out exactly as the firmware intends.
static const double kTrueOscHz = 27000000.0;

bool Adafruit_PWMServoDriver::begin(uint8_t) {
  for (auto& v : simPwmOff) v = 4096;  // power-on state: all outputs off
  return true;
}
void Adafruit_PWMServoDriver::setOscillatorFrequency(uint32_t f) { gConfiguredOsc = f; }
void Adafruit_PWMServoDriver::setPWMFreq(float freq) {
  // Same arithmetic as the Adafruit library.
  float p = ((gConfiguredOsc / (freq * 4096.0f)) + 0.5f) - 1.0f;
  if (p < 3) p = 3;
  if (p > 255) p = 255;
  simPrescale = (uint8_t)p;
}
uint8_t Adafruit_PWMServoDriver::readPrescale() { return simPrescale; }
uint8_t Adafruit_PWMServoDriver::setPWM(uint8_t num, uint16_t, uint16_t off) {
  if (num < 16) simPwmOff[num] = off;
  return 0;
}

static double pulseUs(int ch) {
  uint16_t off = simPwmOff[ch];
  if (off >= 4096) return 0.0;
  return off * (simPrescale + 1) * 1e6 / kTrueOscHz;
}

// ---------------------------------------------------------------------------
// Flash
// ---------------------------------------------------------------------------
std::string Preferences::path(const char* key) const {
  const char* dir = getenv("SIM_NVS_DIR");
  return std::string(dir ? dir : ".") + "/nvs_" + ns_ + "_" + key + ".bin";
}
bool Preferences::begin(const char* name, bool readOnly) {
  ns_ = name;
  readOnly_ = readOnly;
  return true;
}
size_t Preferences::getBytesLength(const char* key) {
  std::ifstream f(path(key), std::ios::binary | std::ios::ate);
  return f ? (size_t)f.tellg() : 0;
}
size_t Preferences::getBytes(const char* key, void* buf, size_t maxLen) {
  std::ifstream f(path(key), std::ios::binary);
  if (!f) return 0;
  f.read((char*)buf, (std::streamsize)maxLen);
  return (size_t)f.gcount();
}
size_t Preferences::putBytes(const char* key, const void* value, size_t len) {
  if (readOnly_) return 0;
  std::ofstream f(path(key), std::ios::binary | std::ios::trunc);
  if (!f) return 0;
  f.write((const char*)value, (std::streamsize)len);
  return f ? len : 0;
}

// ---------------------------------------------------------------------------
int main(int argc, char** argv) {
  bool telemetry = true;
  for (int i = 1; i < argc; i++)
    if (!strcmp(argv[i], "--no-telemetry")) telemetry = false;

#ifdef _WIN32
  timeBeginPeriod(1);  // 1 ms sleep resolution instead of ~15 ms
#endif
  setvbuf(stdout, nullptr, _IOFBF, 1 << 16);
  std::thread(stdinThread).detach();

  setup();
  fflush(stdout);

  uint32_t lastTelemetry = 0;
  for (;;) {
    loop();
    uint32_t now = millis();
    if (telemetry && now - lastTelemetry >= 20) {
      lastTelemetry = now;
      fprintf(stdout, "@P %u", (unsigned)now);
      for (int ch = 0; ch < 6; ch++) fprintf(stdout, " %.1f", pulseUs(ch));
      fputc('\n', stdout);
    }
    fflush(stdout);
    if (gStdinClosed && Serial.available() == 0) {
      // Input finished: let moves in progress finish, then stop.
      static uint32_t closedAt = now;
      if (now - closedAt > 500) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return 0;
}
