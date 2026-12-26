#pragma once
// The real hardware: PCA9685 servo board on I2C, TMC2209 stepper driver, base
// switch, stop button, and flash. Pins come from esphome/desk-arm.yaml.
#include "esphome/components/i2c/i2c.h"
#include "esphome/core/gpio.h"
#include "esphome/core/preferences.h"
#include <driver/gptimer.h>
#include <string>
#include "hardware.h"

namespace esphome {
namespace desk_arm {

class Esp32Hardware : public deskarm::Hardware, public i2c::I2CDevice {
 public:
  InternalGPIOPin *step_pin{nullptr}, *dir_pin{nullptr}, *enable_pin{nullptr};
  InternalGPIOPin *switch_pin{nullptr}, *stop_pin{nullptr};
  std::string last_line;  // newest log line, shown in Home Assistant

  bool setup();

  void writeServos(const float us[deskarm::NUM_JOINTS]) override;
  bool servosOk() override { return board_ok_; }
  void basePower(bool on) override;
  void baseMoveTo(int32_t step) override;
  void baseSetStep(int32_t step) override;
  bool baseSwitch() override { return switch_pin->digital_read(); }
  bool stopButton() override { return stop_pin->digital_read(); }
  bool load(deskarm::Calibration &c) override;
  bool save(const deskarm::Calibration &c) override;
  void log(const char *line) override;

 protected:
  bool setup_board_();
  bool setup_timer_();
  bool write_(uint8_t reg, const uint8_t *data, size_t len) { return this->write_register(reg, data, len) == i2c::ERROR_OK; }
  static bool on_timer_(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *self);

  bool board_ok_{false};
  uint32_t next_try_{0};
  uint16_t sent_[deskarm::NUM_JOINTS]{};  // PCA9685 counts last written, 0 = off

  // Shared with the timer interrupt, protected by lock_.
  portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  ISRInternalGPIOPin step_isr_;
  gptimer_handle_t timer_{nullptr};
  bool powered_{false};
  int32_t at_{0}, goal_{0};  // microsteps done and wanted
  int32_t todo_{0}, rate_{0}, phase_{0};
  int8_t direction_{1};
  bool high_{false};

  ESPPreferenceObject flash_;
};

}  // namespace desk_arm
}  // namespace esphome
