#include "hardware_esp32.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace esphome {
namespace desk_arm {

using namespace deskarm;

static const char *const TAG = "desk_arm";

bool Esp32Hardware::setup() {
  for (auto *pin : {step_pin, dir_pin, enable_pin, switch_pin, stop_pin}) pin->setup();
  enable_pin->digital_write(false);  // motor off until the arm wakes
  step_pin->digital_write(false);
  step_isr_ = step_pin->to_isr();
  flash_ = global_preferences->make_preference<Calibration>(fnv1_hash("desk_arm_calibration"), true);
  setup_board_();
  return setup_timer_();
}

// ---------------------------------------------------------------------------
// Servos: PCA9685. Each output is on from count 0 to N out of 4096 per cycle.
// ---------------------------------------------------------------------------
static const uint8_t REG_MODE1 = 0x00, REG_OUTPUT0 = 0x06, REG_ALL_OFF_H = 0xFD, REG_PRESCALE = 0xFE;
static const uint8_t FULL_OFF = 0x10;
static const float PRESCALE = std::round(PCA9685_OSC_HZ / (4096.0f * SERVO_HZ));
static const float US_PER_COUNT = PRESCALE * 1e6f / PCA9685_OSC_HZ;

bool Esp32Hardware::setup_board_() {
  const uint8_t sleep = 0x10, awake = 0x20 /* auto-increment */, restart = 0xA0;
  const uint8_t prescale = (uint8_t) PRESCALE - 1;
  board_ok_ = write_(REG_ALL_OFF_H, &FULL_OFF, 1) && write_(REG_MODE1, &sleep, 1) &&
              write_(REG_PRESCALE, &prescale, 1) && write_(REG_MODE1, &awake, 1);
  if (board_ok_) {
    delay(1);  // the oscillator needs 0.5 ms
    board_ok_ = write_(REG_MODE1, &restart, 1);
  }
  std::fill(std::begin(sent_), std::end(sent_), 0);
  return board_ok_;
}

void Esp32Hardware::writeServos(const float us[NUM_JOINTS]) {
  if (!board_ok_) {  // try again every second: it may have been plugged in late
    if ((int32_t) (millis() - next_try_) < 0) return;
    next_try_ = millis() + 1000;
    if (!setup_board_()) return;
    ESP_LOGI(TAG, "Servo board (PCA9685) found");
  }
  uint16_t counts[NUM_JOINTS]{};
  uint8_t data[4 * (NUM_JOINTS - 1)];
  for (int j = 1; j < NUM_JOINTS; j++) {
    counts[j] = us[j] > 0.0f ? (uint16_t) std::lround(us[j] / US_PER_COUNT) : 0;
    uint8_t *d = data + 4 * (j - 1);
    d[0] = d[1] = 0;  // on at count 0
    d[2] = counts[j] & 0xFF;
    d[3] = counts[j] ? counts[j] >> 8 : FULL_OFF;
  }
  if (!memcmp(counts, sent_, sizeof counts)) return;
  if (write_(REG_OUTPUT0 + 4, data, sizeof data)) {  // outputs 1 to 5 in one go
    memcpy(sent_, counts, sizeof counts);
  } else {
    board_ok_ = false;
    ESP_LOGE(TAG, "Servo board (PCA9685) stopped answering");
  }
}

// ---------------------------------------------------------------------------
// Base stepper. Every tick baseMoveTo() hands over a few microsteps, and a
// 20 kHz timer interrupt spreads them evenly over the time to the next tick.
// Wi-Fi and Home Assistant traffic can't disturb the pulses that way.
// ---------------------------------------------------------------------------
static const uint32_t SLOT_US = 50;
// Slightly longer than a tick, so a late tick doesn't leave a gap.
static const int32_t SLOTS = TICK_MS * 1000 / SLOT_US * 11 / 10;

bool Esp32Hardware::setup_timer_() {
  gptimer_config_t config{};
  config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  config.direction = GPTIMER_COUNT_UP;
  config.resolution_hz = 1000000;
  gptimer_event_callbacks_t callbacks{};
  callbacks.on_alarm = Esp32Hardware::on_timer_;
  gptimer_alarm_config_t alarm{};
  alarm.alarm_count = SLOT_US;
  alarm.flags.auto_reload_on_alarm = true;
  return gptimer_new_timer(&config, &timer_) == ESP_OK &&
         gptimer_register_event_callbacks(timer_, &callbacks, this) == ESP_OK &&
         gptimer_set_alarm_action(timer_, &alarm) == ESP_OK && gptimer_enable(timer_) == ESP_OK;
}

bool IRAM_ATTR Esp32Hardware::on_timer_(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *arg) {
  auto *self = static_cast<Esp32Hardware *>(arg);
  portENTER_CRITICAL_ISR(&self->lock_);
  self->phase_ += self->rate_;
  if (self->high_) {  // a pulse lasts one slot
    self->step_isr_.digital_write(false);
    self->high_ = false;
  } else if (self->todo_ > 0 && self->phase_ >= SLOTS) {
    self->phase_ -= SLOTS;
    self->step_isr_.digital_write(true);
    self->high_ = true;
    self->todo_--;
    self->at_ += self->direction_;
  }
  portEXIT_CRITICAL_ISR(&self->lock_);
  return false;
}

void Esp32Hardware::baseMoveTo(int32_t step) {
  portENTER_CRITICAL(&lock_);
  goal_ = step;
  int32_t left = goal_ - at_;
  int8_t direction = left < 0 ? -1 : 1;
  if (left != 0 && direction != direction_) {
    direction_ = direction;
    dir_pin->digital_write(direction > 0);
    phase_ = 0;  // gives the driver time to see the new direction
  }
  todo_ = rate_ = std::min<int32_t>(std::abs(left), SLOTS / 2);
  if (todo_ == 0) phase_ = 0;
  portEXIT_CRITICAL(&lock_);
}

void Esp32Hardware::baseSetStep(int32_t step) {
  portENTER_CRITICAL(&lock_);
  at_ += step - goal_;
  goal_ = step;
  portEXIT_CRITICAL(&lock_);
}

void Esp32Hardware::basePower(bool on) {
  if (on == powered_) return;
  powered_ = on;
  if (on) {
    portENTER_CRITICAL(&lock_);
    at_ = goal_;
    todo_ = rate_ = phase_ = 0;
    dir_pin->digital_write(direction_ > 0);
    portEXIT_CRITICAL(&lock_);
    enable_pin->digital_write(true);
    gptimer_start(timer_);
  } else {
    gptimer_stop(timer_);
    enable_pin->digital_write(false);
    step_pin->digital_write(false);
    high_ = false;
  }
}

// ---------------------------------------------------------------------------
// Flash and log
// ---------------------------------------------------------------------------
bool Esp32Hardware::load(Calibration &c) { return flash_.load(&c); }
bool Esp32Hardware::save(const Calibration &c) { return flash_.save(&c) && global_preferences->sync(); }

void Esp32Hardware::log(const char *line) {
  last_line = line;
  if (!strncmp(line, "ERR", 3)) ESP_LOGW(TAG, "%s", line);
  else ESP_LOGI(TAG, "%s", line);
}

}  // namespace desk_arm
}  // namespace esphome
