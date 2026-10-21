import math

import esphome.codegen as cg
from esphome.components.binary_sensor import (
    BinarySensor,
    binary_sensor_schema,
    new_binary_sensor,
)
from esphome.components.pulse_meter.sensor import (
    validate_internal_filter,
    validate_pulse_meter_pin,
    validate_timeout,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEBUG,
    CONF_INTERNAL_FILTER,
    CONF_PIN,
    CONF_TIMEOUT,
    PLATFORM_ESP8266,
)
from esphome.types import ConfigType

CODEOWNERS = ["@ABrocksdorff"]
DOMAIN = "rowing_machine"

CONF_MAGNETS = "magnets"
CONF_SPEED_MAGIC = "speed_magic"
CONF_POWER_MAGIC = "power_magic"
CONF_MAX_DECELERATION = "max_deceleration"
CONF_HIGH_FREQ_LOOP = "high_freq_loop"
CONF_ROWING_MACHINE_ID = "rowing_machine_id"

# Paddle wheel travel per flywheel revolution, metres: 0.55 m diameter * pi.
DEFAULT_SPEED_MAGIC = round(math.pi * 0.55, 6)
DEFAULT_POWER_MAGIC = 2.8
DEFAULT_MAX_DECELERATION = 0.995

rowing_machine_ns = cg.esphome_ns.namespace("rowing_machine")
RowingMachine = rowing_machine_ns.class_("RowingMachine", BinarySensor, cg.Component)

CONFIG_SCHEMA = cv.All(
    binary_sensor_schema(RowingMachine)
    .extend(cv.COMPONENT_SCHEMA)
    .extend(
        cv.Schema(
            {
                cv.Required(CONF_PIN): validate_pulse_meter_pin,
                cv.Required(CONF_MAGNETS): cv.int_range(min=1, max=64),
                cv.Optional(
                    CONF_INTERNAL_FILTER, default="2ms"
                ): validate_internal_filter,
                cv.Optional(CONF_TIMEOUT, default="5s"): validate_timeout,
                cv.Optional(
                    CONF_SPEED_MAGIC, default=DEFAULT_SPEED_MAGIC
                ): cv.float_range(min=1.0, max=3.0),
                cv.Optional(
                    CONF_POWER_MAGIC, default=DEFAULT_POWER_MAGIC
                ): cv.float_range(min=1.0, max=5.0),
                cv.Optional(
                    CONF_MAX_DECELERATION, default=DEFAULT_MAX_DECELERATION
                ): cv.float_range(min=0.0, max=1.0),
                cv.Optional(CONF_HIGH_FREQ_LOOP, default=False): cv.boolean,
                cv.Optional(CONF_DEBUG, default=False): cv.boolean,
            }
        )
    ),
    cv.only_on(PLATFORM_ESP8266),
)


async def to_code(config: ConfigType) -> None:
    var = await new_binary_sensor(
        config,
        config[CONF_INTERNAL_FILTER],
        config[CONF_TIMEOUT],
        config[CONF_MAGNETS],
        config[CONF_SPEED_MAGIC],
        config[CONF_POWER_MAGIC],
        config[CONF_MAX_DECELERATION],
    )
    await cg.register_component(var, config)
    await cg.add_pin(var.set_pin, config[CONF_PIN])
    cg.add(var.set_high_freq_loop(config[CONF_HIGH_FREQ_LOOP]))
    cg.add(var.set_verbose(config[CONF_DEBUG]))
