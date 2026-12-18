"""ESPHome external component for the desk arm (see esphome/README.md).

YAML:
    desk_arm:
      id: arm

Everything else (Home Assistant buttons, sliders, the controller link) is
wired up in desk-arm.yaml with lambdas that call the C++ class in desk_arm.h.
"""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = []

desk_arm_ns = cg.esphome_ns.namespace("desk_arm")
DeskArm = desk_arm_ns.class_("DeskArm", cg.Component)

CONFIG_SCHEMA = cv.All(
    cv.Schema({cv.GenerateID(): cv.declare_id(DeskArm)}).extend(cv.COMPONENT_SCHEMA),
    cv.only_with_arduino,  # the shared arm code uses Arduino's Wire and Preferences
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    # ESPHome turns PlatformIO's library finder off, so every library the
    # arm code includes is listed here.
    cg.add_library("Wire", None)
    cg.add_library("SPI", None)
    cg.add_library("Preferences", None)
    cg.add_library("adafruit/Adafruit BusIO", None)
    cg.add_library("adafruit/Adafruit PWM Servo Driver Library", "3.0.2")
