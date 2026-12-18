#include "desk_arm.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"
#include "kinematics.h"
#include "storage.h"
#include <math.h>

namespace esphome {
namespace desk_arm {

static const char *const TAG = "desk_arm";

// Wake energizes joints one at a time, gripper first, base last, so the
// inrush current is spread out (same as the USB firmware).
static const uint8_t WAKE_ORDER[NUM_JOINTS] = {5, 4, 3, 2, 1, 0};
static const float DEG2RAD = 0.017453293f;

static const char *mode_name(ArmMode m) {
  switch (m) {
    case ArmMode::ASLEEP: return "asleep";
    case ArmMode::WAKING: return "waking";
    case ArmMode::ACTIVE: return "active";
    case ArmMode::RESTING: return "resting";
  }
  return "?";
}

// ---------------------------------------------------------------------------
// Setup and main loop
// ---------------------------------------------------------------------------
void DeskArm::setup() {
  // Calibration saved by the USB firmware's 'save' command is used if found.
  bool fromFlash = loadStored(arm_.cfg);
  ESP_LOGI(TAG, "Calibration: %s", fromFlash ? "loaded from flash" : "compiled defaults (UNCALIBRATED)");
  pca_ok_ = arm_.begin();
  if (!pca_ok_) {
    ESP_LOGE(TAG, "PCA9685 not found at 0x%02X (SDA=%d SCL=%d)", PCA9685_ADDR, I2C_SDA, I2C_SCL);
    this->status_set_error("PCA9685 not found");
  }
  last_tick_ms_ = millis();
}

void DeskArm::dump_config() {
  ESP_LOGCONFIG(TAG, "Desk arm:");
  ESP_LOGCONFIG(TAG, "  PCA9685 at 0x%02X: %s", PCA9685_ADDR, pca_ok_ ? "ok" : "NOT FOUND");
  ESP_LOGCONFIG(TAG, "  Control: %s", controller_mode_ ? "controller" : "Home Assistant");
}

void DeskArm::loop() {
  uint32_t now = millis();
  if (now - last_tick_ms_ < CONTROL_PERIOD_MS) return;
  float dt = (now - last_tick_ms_) / 1000.0f;
  if (dt > 0.05f) dt = 0.05f;
  last_tick_ms_ = now;
  service_controller_(now, dt);
  if (pca_ok_) arm_.update(dt);
  service_modes_(now);
}

// Wake sequence, and releasing the servos once the rest pose is reached.
void DeskArm::service_modes_(uint32_t now) {
  if (mode_ == ArmMode::WAKING && (int32_t) (now - wake_next_ms_) >= 0) {
    if (wake_step_ < NUM_JOINTS) {
      uint8_t j = WAKE_ORDER[wake_step_++];
      arm_.enable(j, wake_from_[j]);
      ESP_LOGD(TAG, "%s on at %.1f", JOINT_DEFAULTS[j].name, arm_.js[j].pos);
      wake_next_ms_ = now + WAKE_STAGGER_MS;
    } else {
      mode_ = ArmMode::ACTIVE;
      pose_known_ = true;
      home_();
      ESP_LOGI(TAG, "Awake, going home");
    }
  }
  if (mode_ == ArmMode::RESTING && !arm_.moving()) {
    arm_.releaseAll();
    mode_ = ArmMode::ASLEEP;
    pose_known_ = false;  // next wake starts from the configured rest pose
    ESP_LOGI(TAG, "At rest, servos released");
  }
}

// ---------------------------------------------------------------------------
// Commands shared by both modes
// ---------------------------------------------------------------------------
bool DeskArm::refuse_ha_(const char *what) const {
  if (!controller_mode_) return false;
  ESP_LOGW(TAG, "Ignored '%s' from Home Assistant: controller mode is on", what);
  return true;
}

bool DeskArm::require_active_(const char *what) const {
  if (!pca_ok_) { ESP_LOGW(TAG, "Ignored '%s': no PCA9685", what); return false; }
  if (mode_ != ArmMode::ACTIVE) {
    ESP_LOGW(TAG, "Ignored '%s': arm is %s (wake it first)", what, mode_name(mode_));
    return false;
  }
  return true;
}

void DeskArm::move_all_(const float *deg) {
  bool use[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) use[j] = true;
  arm_.setTargetsCoordinated(deg, use);
}

bool DeskArm::wake_() {
  if (!pca_ok_) { ESP_LOGW(TAG, "Ignored 'wake': no PCA9685"); return false; }
  if (mode_ != ArmMode::ASLEEP) { ESP_LOGW(TAG, "Ignored 'wake': arm is %s", mode_name(mode_)); return false; }
  for (uint8_t j = 0; j < NUM_JOINTS; j++)
    wake_from_[j] = pose_known_ ? arm_.js[j].pos : arm_.cfg.j[j].restDeg;
  wake_step_ = 0;
  wake_next_ms_ = millis();
  mode_ = ArmMode::WAKING;
  ESP_LOGI(TAG, "Waking");
  return true;
}

bool DeskArm::home_() {
  if (!require_active_("home")) return false;
  float t[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) t[j] = arm_.cfg.j[j].homeDeg;
  move_all_(t);
  return true;
}

bool DeskArm::rest_() {
  if (!require_active_("rest")) return false;
  float t[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) t[j] = arm_.cfg.j[j].restDeg;
  move_all_(t);
  mode_ = ArmMode::RESTING;
  ESP_LOGI(TAG, "Moving to rest, then releasing");
  return true;
}

void DeskArm::stop() {
  arm_.holdAll();
  for (auto &jog : pad_jogging_) jog = false;
  if (mode_ == ArmMode::RESTING) mode_ = ArmMode::ACTIVE;
  ESP_LOGI(TAG, "Stopped, holding position");
}

bool DeskArm::ha_move(uint8_t joint, float deg) {
  if (joint >= NUM_JOINTS || refuse_ha_("move") || !require_active_("move")) return false;
  float got = arm_.setTarget(joint, deg);
  ESP_LOGI(TAG, "%s -> %.1f", JOINT_DEFAULTS[joint].name, got);
  return true;
}

bool DeskArm::ha_speed(float pct) {
  if (refuse_ha_("speed")) return false;
  arm_.setSpeedScale(pct / 100.0f);
  return true;
}

void DeskArm::set_controller_mode(bool on) {
  if (on == controller_mode_) return;
  controller_mode_ = on;
  pad_buttons_seen_ = pad_buttons_;  // a button already held doesn't count as a press
  ESP_LOGI(TAG, "Control: %s", on ? "handheld controller" : "Home Assistant");
}

// ---------------------------------------------------------------------------
// State for Home Assistant
// ---------------------------------------------------------------------------
float DeskArm::joint_target(uint8_t joint) const {
  return joint < NUM_JOINTS ? arm_.js[joint].target : NAN;
}

std::string DeskArm::state_text() const { return mode_name(mode_); }

bool DeskArm::controller_connected() const {
  return pad_ever_ && millis() - pad_last_ms_ < 1000;
}

// ---------------------------------------------------------------------------
// Handheld controller
// ---------------------------------------------------------------------------
void DeskArm::on_controller_packet(const uint8_t *data, uint16_t size) {
  if (size != PAD_PACKET_SIZE || data[0] != 'D' || data[1] != 'A' || data[2] != PAD_PACKET_VERSION) {
    ESP_LOGW(TAG, "Ignored a controller packet of %u bytes: wrong format", size);
    return;
  }
  for (uint8_t a = 0; a < 4; a++) {
    float v = (int8_t) data[3 + a] / 100.0f;
    pad_axis_[a] = v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v);
  }
  pad_buttons_ = data[7];
  pad_last_ms_ = millis();
  pad_ever_ = true;
}

void DeskArm::service_controller_(uint32_t now, float dt) {
  bool fresh = pad_ever_ && now - pad_last_ms_ < PAD_TIMEOUT_MS;
  bool inCharge = controller_mode_ && fresh;

  // Buttons act once, when they go down.
  if (inCharge) {
    uint8_t pressed = pad_buttons_ & ~pad_buttons_seen_;
    if (pressed & 0x01) wake_();
    if (pressed & 0x02) home_();
    if (pressed & 0x04) rest_();
  }
  pad_buttons_seen_ = pad_buttons_;

  float lx = 0, ly = 0, rx = 0, ry = 0;
  if (inCharge && mode_ == ArmMode::ACTIVE && pca_ok_) {
    lx = pad_axis_[0]; ly = pad_axis_[1]; rx = pad_axis_[2]; ry = pad_axis_[3];
  }
  // Squaring the deflection (keeping its sign) gives fine control near the
  // center and full speed at the end of travel.
  lx *= fabsf(lx); ly *= fabsf(ly); rx *= fabsf(rx); ry *= fabsf(ry);
  float sc = arm_.speedScale();

  if (mode_ != ArmMode::ACTIVE) {
    for (auto &jog : pad_jogging_) jog = false;
    return;
  }
  // Turret: stick left = turn left = counter-clockwise seen from above =
  // positive yaw.
  jog_joint_(0, -lx * PAD_TURRET_SIGN * JOINT_DEFAULTS[0].maxVel * sc);
  // Claw: stick right = open (closing is slowed down in Arm::update).
  jog_joint_(GRIP_JOINT, rx * PAD_CLAW_SIGN * JOINT_DEFAULTS[GRIP_JOINT].maxVel * sc);
  // Up/down and forward/back: straight lines.
  if (ly != 0.0f || ry != 0.0f) {
    float step = PAD_LINEAR_SPEED * sc * dt;
    step_line_(ry * PAD_REACH_SIGN * step, ly * PAD_UPDOWN_SIGN * step, dt);
  }
}

// One joint follows a stick: v is the wanted speed in deg/s, signed. The
// target is kept half a second ahead of the joint and the speed capped at v,
// so the ramp in Arm::update runs at that speed. When the stick lets go the
// target becomes the point where the joint can stop smoothly.
void DeskArm::jog_joint_(uint8_t j, float v) {
  JointState &s = arm_.js[j];
  if (v != 0.0f) {
    arm_.setTarget(j, s.pos + v * 0.5f);
    s.vCap = fabsf(v);
    pad_jogging_[j] = true;
  } else if (pad_jogging_[j]) {
    float a = JOINT_DEFAULTS[j].maxAcc * arm_.speedScale();
    arm_.setTarget(j, s.pos + s.vel * fabsf(s.vel) / (2.0f * a));
    pad_jogging_[j] = false;
  }
}

// Moves the jaws 'forward' mm along the way the turret faces and 'up' mm
// vertically, keeping the claw's angle. Shoulder, elbow and wrist pitch get
// new targets from the inverse kinematics. A step that would leave the
// reach, pass a joint limit or go below PAD_MIN_Z is skipped, so the arm just
// stops at the edge.
void DeskArm::step_line_(float forward, float up, float dt) {
  float t[NUM_JOINTS], q[NUM_JOINTS];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) t[j] = q[j] = arm_.js[j].target;
  ToolPose p = forwardKin(t);
  float yaw = t[0] * DEG2RAD;
  p.x += forward * cosf(yaw);
  p.y += forward * sinf(yaw);
  p.z += up;
  if (up < 0.0f && p.z < PAD_MIN_Z) return;
  JointRange lim;
  for (uint8_t j = 0; j < 4; j++) {
    lim.lo[j] = arm_.cfg.j[j].minDeg;
    lim.hi[j] = arm_.cfg.j[j].maxDeg;
  }
  if (inverseKin(p, lim, t, q) != IkStatus::Ok) return;
  // Near a stretched-out or folded arm a tiny step can need a big joint
  // swing. Skip it rather than whip the arm round.
  for (uint8_t j = 1; j <= 3; j++) {
    float vMax = JOINT_DEFAULTS[j].maxVel * arm_.speedScale();
    if (fabsf(q[j] - t[j]) > vMax * dt * 1.5f) return;
  }
  for (uint8_t j = 1; j <= 3; j++) arm_.setTarget(j, q[j]);
}

}  // namespace desk_arm
}  // namespace esphome
