"""ESPHome component for the desk arm: reads the desk_arm: block in desk-arm.yaml.

Only the wiring is set here. Sizes, limits and speeds are in config.h.
"""

import esphome.codegen as cg
from esphome import pins
from esphome.components import i2c
from esphome.components.esp32 import include_builtin_idf_component
import esphome.config_validation as cv
from esphome.const import CONF_ADDRESS, CONF_DIR_PIN, CONF_ID, CONF_STEP_PIN

CODEOWNERS = []
DEPENDENCIES = ["i2c", "esp32"]

CONF_ENABLE_PIN = "enable_pin"
CONF_SWITCH_PIN = "switch_pin"
CONF_STOP_PIN = "stop_pin"

desk_arm_ns = cg.esphome_ns.namespace("desk_arm")
DeskArm = desk_arm_ns.class_("DeskArm", cg.Component)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(DeskArm),
            cv.Required(CONF_STEP_PIN): pins.internal_gpio_output_pin_schema,
            cv.Required(CONF_DIR_PIN): pins.internal_gpio_output_pin_schema,
            cv.Required(CONF_ENABLE_PIN): pins.internal_gpio_output_pin_schema,
            cv.Required(CONF_SWITCH_PIN): pins.internal_gpio_input_pin_schema,
            cv.Required(CONF_STOP_PIN): pins.internal_gpio_input_pin_schema,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(i2c.i2c_device_schema(0x40)),
    cv.only_on_esp32,
)


async def to_code(config):
    include_builtin_idf_component("esp_driver_gptimer")  # times the step pulses
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    bus = await cg.get_variable(config[i2c.CONF_I2C_ID])
    cg.add(var.hardware.set_i2c_bus(bus))
    cg.add(var.hardware.set_i2c_address(config[CONF_ADDRESS]))
    for key in (CONF_STEP_PIN, CONF_DIR_PIN, CONF_ENABLE_PIN, CONF_SWITCH_PIN, CONF_STOP_PIN):
        pin = await cg.gpio_pin_expression(config[key])
        cg.add(cg.RawExpression(f"{var}->hardware.{key} = {pin}"))
