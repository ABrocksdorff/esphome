import math
from typing import Any

import esphome.codegen as cg
from esphome.components.binary_sensor import (
    BinarySensor,
    binary_sensor_schema,
    new_binary_sensor,
)
from esphome.components.pulse_meter.sensor import validate_pulse_meter_pin
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEBUG,
    CONF_INTERNAL_FILTER,
    CONF_PIN,
    CONF_TIMEOUT,
    PLATFORM_ESP32,
    PLATFORM_ESP8266,
)
from esphome.core import TimePeriodMicroseconds
from esphome.types import ConfigType

CODEOWNERS = ["@ABrocksdorff"]
DOMAIN = "rowing_machine"

CONF_MAGNETS = "magnets"
CONF_SPEED_MAGIC = "speed_magic"
CONF_MAX_DECELERATION = "max_deceleration"
CONF_INERTIA = "inertia"
CONF_PARASITIC_TORQUE = "parasitic_torque"
CONF_DRUM_RADIUS = "drum_radius"
CONF_DRAG_SCALE = "drag_scale"
CONF_HIGH_FREQ_LOOP = "high_freq_loop"
CONF_ROWING_MACHINE_ID = "rowing_machine_id"

# Paddle wheel travel per flywheel revolution, metres: 0.55 m diameter * pi.
DEFAULT_SPEED_MAGIC = round(math.pi * 0.55, 6)
DEFAULT_MAX_DECELERATION = 0.995
# Drive force model, measured on the machine (model.md §15): flywheel inertia including the
# water it drags along, the band and cord path torque, the drum groove radius the cord rides in.
# The inertia is the 5.1 kg pulley-rig figure, absolute to about +-0.05.
DEFAULT_INERTIA = 1.30
DEFAULT_PARASITIC_TORQUE = 1.00
DEFAULT_DRUM_RADIUS = 0.0575
DEFAULT_DRAG_SCALE = 1.0

# Both periods are floored at a millisecond by the firmware, which times the flywheel edges
# in microseconds, so the schema rejects what it would otherwise quietly change.
MIN_FILTER_MS = 1
MIN_TIMEOUT_MS = 1
MAX_TIMEOUT_MINUTES = 15
# The handler debounces every flywheel edge against this, so it has to stay under the shortest gap
# the machine makes: 7.5 ms between edges at 16 magnets and the 250 rpm top of model.md §12.
MAX_FILTER_MS = 5


def validate_internal_filter(value: Any) -> TimePeriodMicroseconds:
    """Reject a pulse debounce the firmware floors, or one no flywheel edge can get past."""
    period = cv.positive_time_period_microseconds(value)
    if period.total_milliseconds < MIN_FILTER_MS:
        raise cv.Invalid(f"Internal filter must be at least {MIN_FILTER_MS}ms")
    if period.total_milliseconds > MAX_FILTER_MS:
        raise cv.Invalid(
            f"Internal filter must be at most {MAX_FILTER_MS}ms: wider than the gap between "
            "flywheel edges and no pulse is ever counted"
        )
    return period


def validate_timeout(value: Any) -> TimePeriodMicroseconds:
    """Reject a stopped-flywheel period the firmware cannot count or that no erg reaches."""
    period = cv.positive_time_period_microseconds(value)
    if period.total_milliseconds < MIN_TIMEOUT_MS:
        raise cv.Invalid(f"Timeout must be at least {MIN_TIMEOUT_MS}ms")
    if period.total_minutes > MAX_TIMEOUT_MINUTES:
        raise cv.Invalid(f"Timeout must be at most {MAX_TIMEOUT_MINUTES} minutes")
    return period


def validate_periods(config: ConfigType) -> ConfigType:
    """Reject a filter the silence gate can never get past: nothing is ever reported."""
    if (internal_filter := config[CONF_INTERNAL_FILTER]) >= (
        timeout := config[CONF_TIMEOUT]
    ):
        raise cv.Invalid(
            f"'{CONF_INTERNAL_FILTER}' ({internal_filter.total_milliseconds}ms) must stay shorter "
            f"than '{CONF_TIMEOUT}' ({timeout.total_milliseconds}ms): the flywheel counts as "
            "stopped after that much silence, so no edge is ever counted before it resets. "
            f"Lower '{CONF_INTERNAL_FILTER}' or raise '{CONF_TIMEOUT}'"
        )
    return config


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
                    CONF_MAX_DECELERATION, default=DEFAULT_MAX_DECELERATION
                ): cv.float_range(min=0.0, max=1.0),
                cv.Optional(CONF_INERTIA, default=DEFAULT_INERTIA): cv.float_range(
                    min=0.1, max=5.0
                ),
                cv.Optional(
                    CONF_PARASITIC_TORQUE, default=DEFAULT_PARASITIC_TORQUE
                ): cv.float_range(min=0.0, max=5.0),
                cv.Optional(
                    CONF_DRUM_RADIUS, default=DEFAULT_DRUM_RADIUS
                ): cv.float_range(min=0.01, max=0.2),
                cv.Optional(
                    CONF_DRAG_SCALE, default=DEFAULT_DRAG_SCALE
                ): cv.float_range(min=0.0, max=3.0),
                cv.Optional(CONF_HIGH_FREQ_LOOP, default=False): cv.boolean,
                cv.Optional(CONF_DEBUG, default=False): cv.boolean,
            }
        )
    ),
    validate_periods,
    cv.only_on([PLATFORM_ESP32, PLATFORM_ESP8266]),
)


async def to_code(config: ConfigType) -> None:
    var = await new_binary_sensor(
        config,
        config[CONF_INTERNAL_FILTER],
        config[CONF_TIMEOUT],
        config[CONF_MAGNETS],
        config[CONF_SPEED_MAGIC],
        config[CONF_MAX_DECELERATION],
    )
    await cg.register_component(var, config)
    # loop() drains this many flywheel edge stamps per pass. Two wheel revolutions deep, so a pass
    # blocked for a whole revolution (a stalled MQTT flush plus a panel frame write) still finds its
    # own edges waiting instead of losing the oldest. Keep it in step with the magnets the
    # constructor is built with.
    cg.add_define("ROWING_MACHINE_EDGE_RING_SIZE", 2 * config[CONF_MAGNETS])
    pin = await cg.gpio_pin_expression(config[CONF_PIN])
    cg.add(var.set_pin(pin))
    cg.add(var.set_high_freq_loop(config[CONF_HIGH_FREQ_LOOP]))
    cg.add(var.set_verbose(config[CONF_DEBUG]))
    cg.add(var.set_inertia(config[CONF_INERTIA]))
    cg.add(var.set_parasitic_torque(config[CONF_PARASITIC_TORQUE]))
    cg.add(var.set_drum_radius(config[CONF_DRUM_RADIUS]))
    cg.add(var.set_drag_scale(config[CONF_DRAG_SCALE]))
