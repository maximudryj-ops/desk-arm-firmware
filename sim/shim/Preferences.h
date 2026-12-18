// PC stand-in for ESP32 flash storage: each key is a small file, so 'save'
// survives a simulated reset just like on the real board.
#pragma once
#include <stddef.h>
#include <string>

class Preferences {
 public:
  bool begin(const char* name, bool readOnly = false);
  void end() {}
  size_t getBytesLength(const char* key);
  size_t getBytes(const char* key, void* buf, size_t maxLen);
  size_t putBytes(const char* key, const void* value, size_t len);

 private:
  std::string ns_;
  bool readOnly_ = false;
  std::string path(const char* key) const;
};
