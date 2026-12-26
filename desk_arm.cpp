#include "desk_arm.h"
#include "esphome/core/log.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <algorithm>
#include <cstdio>
#include "console.h"

namespace esphome {
namespace desk_arm {

using namespace deskarm;

static const char *const TAG = "desk_arm";

// ---------------------------------------------------------------------------
// Start-up and the arm's own task
// ---------------------------------------------------------------------------
void DeskArm::setup() {
  if (!hardware.setup()) {
    ESP_LOGE(TAG, "No hardware timer free for the stepper");
    this->mark_failed();
    return;
  }
  robot_.begin();
  // Above ESPHome's own loop (priority 1), on the same core; Wi-Fi has the other.
  if (xTaskCreatePinnedToCore(DeskArm::task_, "desk_arm", 8192, this, 5, nullptr, 1) != pdPASS) this->mark_failed();
}

void DeskArm::task_(void *arg) {
  auto *self = static_cast<DeskArm *>(arg);
  TickType_t next = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&next, pdMS_TO_TICKS(TICK_MS));
    LockGuard guard(self->lock_);
    self->robot_.tick(TICK_MS / 1000.0f);
  }
}

void DeskArm::dump_config() {
  ESP_LOGCONFIG(TAG, "Desk arm:");
  LOG_PIN("  Step pin: ", hardware.step_pin);
  LOG_PIN("  Direction pin: ", hardware.dir_pin);
  LOG_PIN("  Enable pin: ", hardware.enable_pin);
  LOG_PIN("  Base switch pin: ", hardware.switch_pin);
  LOG_PIN("  Stop button pin: ", hardware.stop_pin);
  ESP_LOGCONFIG(TAG, "  Servo board: %s\n  Calibration: %s", hardware.servosOk() ? "ok" : "NOT FOUND",
                robot_.usingSavedCalibration() ? "saved" : "defaults (UNCALIBRATED)");
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
bool DeskArm::refused_(const char *what) {
  if (!robot_.controllerMode()) return false;
  robot_.say("ERR %s ignored: the handheld controller is in charge", what);
  return true;
}

void DeskArm::wake() {
  LockGuard guard(lock_);
  if (!refused_("wake")) robot_.wake();
}
void DeskArm::home() {
  LockGuard guard(lock_);
  if (!refused_("home")) robot_.home();
}
void DeskArm::rest() {
  LockGuard guard(lock_);
  if (!refused_("rest")) robot_.rest();
}
void DeskArm::stop() {
  LockGuard guard(lock_);
  robot_.stop();
  robot_.say("OK stopping");
}
void DeskArm::move_joint(int joint, float deg) {
  LockGuard guard(lock_);
  if (!refused_("move")) robot_.moveJoint(joint, deg);
}
void DeskArm::set_speed(float pct) {
  LockGuard guard(lock_);
  robot_.motion.setSpeed(pct / 100.0f);
}
void DeskArm::go_to(float x, float y, float z, float pitch, bool straight) {
  LockGuard guard(lock_);
  if (!refused_("goto")) robot_.goTo(x, y, z, pitch, straight);
}
void DeskArm::command(const std::string &line) {
  LockGuard guard(lock_);
  bool harmless = false;  // allowed while the controller is in charge
  for (const char *c : {"stop", "status", "where", "help"}) harmless = harmless || str_equals_case_insensitive(line, c);
  if (harmless || !refused_("command")) runCommand(robot_, line.c_str());
}

// ---------------------------------------------------------------------------
// Handheld controller
// ---------------------------------------------------------------------------
void DeskArm::set_controller_mode(bool on) {
  LockGuard guard(lock_);
  robot_.setControllerMode(on);
}

void DeskArm::on_controller_packet(const uint8_t *data, uint16_t size) {
  if (size != 8 || data[0] != 'D' || data[1] != 'A' || data[2] != 1) {
    ESP_LOGW(TAG, "Ignored a controller packet of %u bytes in an unknown format", size);
    return;
  }
  auto axis = [&](int i) { return std::clamp((int8_t) data[i] / 100.0f, -1.0f, 1.0f); };
  Pad pad;
  pad.leftX = axis(3);
  pad.leftY = axis(4);
  pad.rightX = axis(5);
  pad.rightY = axis(6);
  pad.wake = data[7] & 1;
  pad.home = data[7] & 2;
  pad.rest = data[7] & 4;
  LockGuard guard(lock_);
  robot_.onPad(pad);
}

// ---------------------------------------------------------------------------
// What Home Assistant shows
// ---------------------------------------------------------------------------
float DeskArm::joint_target(int joint) {
  LockGuard guard(lock_);
  return robot_.motion.js[joint].target;
}
float DeskArm::speed_pct() {
  LockGuard guard(lock_);
  return robot_.motion.speed() * 100.0f;
}
std::string DeskArm::state_text() {
  LockGuard guard(lock_);
  return robot_.stateText();
}
std::string DeskArm::position_text() {
  LockGuard guard(lock_);
  if (!robot_.baseHomed()) return "unknown until the base is homed";
  float q[NUM_JOINTS];
  robot_.motion.positions(q);
  ToolPose p = forwardKin(q);
  char text[64];
  snprintf(text, sizeof text, "x %.0f, y %.0f, z %.0f mm, pitch %.0f°", p.x, p.y, p.z, p.pitch);
  return text;
}
std::string DeskArm::last_message() {
  LockGuard guard(lock_);
  return hardware.last_line;
}
bool DeskArm::controller_connected() {
  LockGuard guard(lock_);
  return robot_.padConnected();
}

}  // namespace desk_arm
}  // namespace esphome
