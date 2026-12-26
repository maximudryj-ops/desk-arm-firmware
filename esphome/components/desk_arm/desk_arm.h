#pragma once
// ESPHome component: runs the arm code on the ESP32 and gives desk-arm.yaml
// the functions behind its Home Assistant buttons, sliders and boxes.
//
// The arm runs in its own task, 100 times a second, so it stays smooth while
// ESPHome deals with Wi-Fi. A lock keeps the two apart: every function here
// takes it before touching the robot.
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include <string>
#include "hardware_esp32.h"
#include "robot.h"

namespace esphome {
namespace desk_arm {

class DeskArm : public Component {
 public:
  Esp32Hardware hardware;

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // --- Commands from Home Assistant. Refused in controller mode, except stop().
  void wake();
  void home();
  void rest();
  void stop();
  void move_joint(int joint, float deg);
  void set_speed(float pct);
  void go_to(float x, float y, float z, float pitch, bool straight);
  void command(const std::string &line);  // typed commands, see console.h

  // --- Handheld controller.
  void set_controller_mode(bool on);
  // One packet (see handheld-controller.yaml): 'D' 'A' 1 lx ly rx ry buttons.
  // Sticks are signed bytes -100..100; buttons: bit 0 wake, 1 home, 2 rest.
  void on_controller_packet(const uint8_t *data, uint16_t size);

  // --- What Home Assistant shows.
  float joint_target(int joint);
  float speed_pct();
  std::string state_text();
  std::string position_text();
  std::string last_message();
  bool controller_connected();

 protected:
  static void task_(void *self);
  bool refused_(const char *what);  // controller mode is on

  deskarm::Robot robot_{hardware};
  Mutex lock_;
};

}  // namespace desk_arm
}  // namespace esphome
