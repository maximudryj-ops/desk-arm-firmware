#pragma once
// ESPHome component for the desk arm.
//
// It runs the same motion code as the USB firmware in src/ (arm.cpp,
// kinematics.cpp, ...) and adds two ways to drive it:
//   Home Assistant  the buttons and sliders in esphome/desk-arm.yaml call the
//                   ha_*() methods below
//   Controller      the handheld controller (esphome/handheld-controller.yaml)
//                   sends its sticks and buttons over ESP-NOW; desk-arm.yaml
//                   hands each packet to on_controller_packet()
// The "Controller mode" switch in Home Assistant picks which one is in charge.
// The other one is ignored, except Stop, which always works.
#include "esphome/core/component.h"
#include <string>
#include "arm.h"

namespace esphome {
namespace desk_arm {

// ---------------------------------------------------------------------------
// Controller settings. Change them here, then reflash the arm.
// ---------------------------------------------------------------------------
// Straight-line speed of the jaws at full stick, at 100 % speed (mm/s).
static const float PAD_LINEAR_SPEED = 80.0f;
// Under stick control the jaws never go lower than this above the desk (mm).
static const float PAD_MIN_Z = 15.0f;
// No packet from the controller for this long = sticks treated as centered,
// so the arm stops if the controller is switched off or out of range.
static const uint32_t PAD_TIMEOUT_MS = 300;
// Flip a direction here (+1 / -1) if a stick works backwards on your arm.
static const float PAD_TURRET_SIGN = 1.0f;   // left stick left = turret turns left
static const float PAD_UPDOWN_SIGN = 1.0f;   // left stick up   = jaws go up
static const float PAD_CLAW_SIGN = 1.0f;     // right stick right = claw opens
static const float PAD_REACH_SIGN = 1.0f;    // right stick up  = jaws go forward

// Packet the controller sends, 8 bytes (see handheld-controller.yaml):
//   'D' 'A' version lx ly rx ry buttons
// Axes are signed bytes, -100..100, dead zone already applied, right/up
// positive. Buttons: bit 0 wake, bit 1 home, bit 2 rest (1 = held down).
static const uint8_t PAD_PACKET_VERSION = 1;
static const uint8_t PAD_PACKET_SIZE = 8;

enum class ArmMode { ASLEEP, WAKING, ACTIVE, RESTING };

class DeskArm : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  // After the I2C pins are free to use, before Wi-Fi.
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  // --- Home Assistant side. Each returns false (and logs why) when it was
  // ignored: controller mode is on, the arm is asleep, and so on.
  bool ha_wake() { return !refuse_ha_("wake") && wake_(); }
  bool ha_home() { return !refuse_ha_("home") && home_(); }
  bool ha_rest() { return !refuse_ha_("rest") && rest_(); }
  bool ha_move(uint8_t joint, float deg);
  bool ha_speed(float pct);
  // Freeze where it is. Works in both modes.
  void stop();

  // --- Controller side.
  void on_controller_packet(const uint8_t *data, uint16_t size);

  // --- Mode switch.
  void set_controller_mode(bool on);
  bool controller_mode() const { return controller_mode_; }

  // --- State for Home Assistant to show.
  float joint_target(uint8_t joint) const;
  float speed_pct() const { return arm_.speedScale() * 100.0f; }
  std::string state_text() const;
  bool controller_connected() const;

 protected:
  bool refuse_ha_(const char *what) const;
  bool require_active_(const char *what) const;
  bool wake_();
  bool home_();
  bool rest_();
  void move_all_(const float *deg);
  void service_modes_(uint32_t now);
  void service_controller_(uint32_t now, float dt);
  void jog_joint_(uint8_t j, float v);
  void step_line_(float forward, float up, float dt);

  Arm arm_;
  bool pca_ok_{false};
  ArmMode mode_{ArmMode::ASLEEP};
  bool pose_known_{false};
  bool controller_mode_{false};

  uint8_t wake_step_{0};
  uint32_t wake_next_ms_{0};
  float wake_from_[NUM_JOINTS];
  uint32_t last_tick_ms_{0};

  // Latest controller packet.
  float pad_axis_[4]{0, 0, 0, 0};  // lx ly rx ry, -1..1
  uint8_t pad_buttons_{0};
  uint8_t pad_buttons_seen_{0};    // what the buttons were last time we acted
  uint32_t pad_last_ms_{0};
  bool pad_ever_{false};
  bool pad_jogging_[NUM_JOINTS]{};
};

}  // namespace desk_arm
}  // namespace esphome
