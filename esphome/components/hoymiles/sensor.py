from functools import partial

import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    STATE_CLASS_MEASUREMENT,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_HERTZ,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)
from esphome.types import ConfigType

from . import CONF_HOYMILES_ID, MAX_DC_CHANNELS, HoymilesStats

DEPENDENCIES = ["hoymiles"]

CONF_AC_VOLTAGE = "ac_voltage"
CONF_AC_CURRENT = "ac_current"
CONF_AC_POWER = "ac_power"
CONF_AC_MAX_DAILY_POWER = "ac_max_daily_power"
CONF_AC_FREQUENCY = "ac_frequency"
CONF_AC_POWER_FACTOR = "ac_power_factor"
CONF_AC_REACTIVE_POWER = "ac_reactive_power"
CONF_INV_TEMPERATURE = "inv_temperature"
CONF_INV_MAX_TEMPERATURE = "inv_max_temperature"
CONF_INV_EFFICIENCY = "inv_efficiency"

DC_GROUPS = (
    ("dc_voltage", UNIT_VOLT, 1),
    ("dc_current", UNIT_AMPERE, 2),
    ("dc_power", UNIT_WATT, 1),
    ("dc_yield_day", UNIT_WATT_HOURS, 1),
    ("dc_yield_total", UNIT_WATT_HOURS, 2),
)


def _sensor_schema(unit: str, accuracy_decimals: int) -> cv.Schema:
    return sensor.sensor_schema(
        unit_of_measurement=unit,
        accuracy_decimals=accuracy_decimals,
        state_class=STATE_CLASS_MEASUREMENT,
    )


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_HOYMILES_ID): cv.use_id(HoymilesStats),
        cv.Optional(CONF_AC_VOLTAGE): _sensor_schema(UNIT_VOLT, 1),
        cv.Optional(CONF_AC_CURRENT): _sensor_schema(UNIT_AMPERE, 2),
        cv.Optional(CONF_AC_POWER): _sensor_schema(UNIT_WATT, 1),
        cv.Optional(CONF_AC_MAX_DAILY_POWER): _sensor_schema(UNIT_WATT, 1),
        cv.Optional(CONF_AC_FREQUENCY): _sensor_schema(UNIT_HERTZ, 2),
        cv.Optional(CONF_AC_POWER_FACTOR): _sensor_schema(UNIT_PERCENT, 3),
        cv.Optional(CONF_AC_REACTIVE_POWER): _sensor_schema(UNIT_WATT, 1),
        cv.Optional(CONF_INV_TEMPERATURE): _sensor_schema(UNIT_CELSIUS, 1),
        cv.Optional(CONF_INV_MAX_TEMPERATURE): _sensor_schema(UNIT_CELSIUS, 1),
        cv.Optional(CONF_INV_EFFICIENCY): _sensor_schema(UNIT_PERCENT, 2),
        **{
            cv.Optional(f"{prefix}{channel}"): _sensor_schema(unit, decimals)
            for prefix, unit, decimals in DC_GROUPS
            for channel in range(MAX_DC_CHANNELS)
        },
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_HOYMILES_ID])

    sensors = sensor.sub_sensors(config)
    await sensors(CONF_AC_VOLTAGE, hub.set_ac_voltage)
    await sensors(CONF_AC_CURRENT, hub.set_ac_current)
    await sensors(CONF_AC_POWER, hub.set_ac_power)
    await sensors(CONF_AC_MAX_DAILY_POWER, hub.set_ac_max_daily_power)
    await sensors(CONF_AC_FREQUENCY, hub.set_ac_frequency)
    await sensors(CONF_AC_POWER_FACTOR, hub.set_ac_power_factor)
    await sensors(CONF_AC_REACTIVE_POWER, hub.set_ac_reactive_power)
    await sensors(CONF_INV_TEMPERATURE, hub.set_inv_temperature)
    await sensors(CONF_INV_MAX_TEMPERATURE, hub.set_inv_max_temperature)
    await sensors(CONF_INV_EFFICIENCY, hub.set_inv_efficiency)

    dc_setters = (
        hub.set_dc_voltage,
        hub.set_dc_current,
        hub.set_dc_power,
        hub.set_dc_yield_day,
        hub.set_dc_yield_total,
    )
    for (prefix, _, _), set_dc in zip(DC_GROUPS, dc_setters, strict=True):
        for channel in range(MAX_DC_CHANNELS):
            await sensors(f"{prefix}{channel}", partial(set_dc, channel))
