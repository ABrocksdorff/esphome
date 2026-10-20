import logging

import esphome.codegen as cg
from esphome.components import sensor, time
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_IRQ_PIN,
    CONF_MODEL,
    CONF_TIME_ID,
    STATE_CLASS_MEASUREMENT,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_HERTZ,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)
from esphome.core import CORE
from esphome.pins import (
    CONF_NUMBER,
    gpio_input_pin_schema,
    internal_gpio_input_pin_schema,
)
from esphome.types import ConfigType

AUTO_LOAD = [sensor.DOMAIN]
CODEOWNERS = ["@esphome/core"]
DOMAIN = "hoymiles"
MULTI_CONF = True

_LOGGER = logging.getLogger(__name__)

CONF_SERIAL = "serial"
CONF_DTU_SERIAL = "dtu_serial"
CONF_SPI_HOST = "spi_host"
CONF_CE_PIN = "ce_pin"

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

DAILY_MAXIMA_KEYS = (CONF_AC_MAX_DAILY_POWER, CONF_INV_MAX_TEMPERATURE)

hoymiles_ns = cg.esphome_ns.namespace("hoymiles")
HoymilesStats = hoymiles_ns.class_("HoymilesStats", cg.PollingComponent)


MODELS = {
    "HM_1CH": 0,
    "HM_2CH": 1,
    "HM_4CH": 2,
    "HMS_1CH": 3,
    "HMS_1CHv2": 4,
    "HMS_2CH": 5,
    "HMS_4CH": 6,
    "HERF_1CH": 7,
    "HERF_2CH": 8,
    "HERF_4CH": 9,
    "HMT_4CH": 10,
    "HMT_6CH": 11,
}


def _sensor_schema(unit: str, accuracy_decimals: int) -> cv.Schema:
    return sensor.sensor_schema(
        unit_of_measurement=unit,
        accuracy_decimals=accuracy_decimals,
        state_class=STATE_CLASS_MEASUREMENT,
    )


SCALAR_SCHEMA = {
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
}

DC_SENSOR_SCHEMA = {
    cv.Optional(f"dc_voltage{channel}"): _sensor_schema(UNIT_VOLT, 1)
    for channel in range(6)
}
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_current{channel}"): _sensor_schema(UNIT_AMPERE, 2)
        for channel in range(6)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_power{channel}"): _sensor_schema(UNIT_WATT, 1)
        for channel in range(6)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_yield_day{channel}"): _sensor_schema(UNIT_WATT_HOURS, 1)
        for channel in range(6)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_yield_total{channel}"): _sensor_schema(UNIT_WATT_HOURS, 2)
        for channel in range(6)
    }
)


def _warn_without_time_source(config: ConfigType) -> ConfigType:
    """Tell the user that the daily maxima cannot roll over at midnight without a time source."""
    if CONF_TIME_ID in config:
        return config
    if maxima := [key for key in DAILY_MAXIMA_KEYS if key in config]:
        _LOGGER.warning(
            "In 'hoymiles': %s need a 'time_id' pointing at a 'time:' component to reset at "
            "midnight; without one they keep rising until the device reboots",
            ", ".join(f"'{key}'" for key in maxima),
        )
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HoymilesStats),
            cv.Required(CONF_SERIAL): cv.hex_uint64_t,
            cv.Required(CONF_DTU_SERIAL): cv.hex_uint64_t,
            cv.Required(CONF_MODEL): cv.enum(MODELS, upper=True, space="_"),
            cv.Optional(CONF_SPI_HOST, default="spi2"): cv.enum(
                {
                    "spi2": 0,
                    "spi3": 1,
                },
                lower=True,
            ),
            cv.Required(CONF_CE_PIN): gpio_input_pin_schema,
            cv.Optional(CONF_IRQ_PIN): internal_gpio_input_pin_schema,
            cv.Optional(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            **SCALAR_SCHEMA,
            **DC_SENSOR_SCHEMA,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(cv.polling_component_schema("60s")),
    cv.only_on_esp32,
    cv.only_with_arduino,
    _warn_without_time_source,
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(
        config[CONF_ID],
        config[CONF_SERIAL],
        config[CONF_MODEL],
        config[CONF_SPI_HOST],
    )
    cg.add(var.set_dtu_serial(config[CONF_DTU_SERIAL]))
    cg.add(var.set_ce_pin(config[CONF_CE_PIN][CONF_NUMBER]))
    await cg.add_pin(var.set_irq_pin, config.get(CONF_IRQ_PIN))
    await cg.add_variable(var.set_time, config.get(CONF_TIME_ID))

    sensors = sensor.sub_sensors(config)
    await sensors(CONF_AC_VOLTAGE, var.set_ac_voltage)
    await sensors(CONF_AC_CURRENT, var.set_ac_current)
    await sensors(CONF_AC_POWER, var.set_ac_power)
    await sensors(CONF_AC_MAX_DAILY_POWER, var.set_ac_max_daily_power)
    await sensors(CONF_AC_FREQUENCY, var.set_ac_frequency)
    await sensors(CONF_AC_POWER_FACTOR, var.set_ac_power_factor)
    await sensors(CONF_AC_REACTIVE_POWER, var.set_ac_reactive_power)
    await sensors(CONF_INV_TEMPERATURE, var.set_inv_temperature)
    await sensors(CONF_INV_MAX_TEMPERATURE, var.set_inv_max_temperature)
    await sensors(CONF_INV_EFFICIENCY, var.set_inv_efficiency)

    await sensors("dc_voltage0", var.set_dc_voltage0)
    await sensors("dc_voltage1", var.set_dc_voltage1)
    await sensors("dc_voltage2", var.set_dc_voltage2)
    await sensors("dc_voltage3", var.set_dc_voltage3)
    await sensors("dc_voltage4", var.set_dc_voltage4)
    await sensors("dc_voltage5", var.set_dc_voltage5)
    await sensors("dc_current0", var.set_dc_current0)
    await sensors("dc_current1", var.set_dc_current1)
    await sensors("dc_current2", var.set_dc_current2)
    await sensors("dc_current3", var.set_dc_current3)
    await sensors("dc_current4", var.set_dc_current4)
    await sensors("dc_current5", var.set_dc_current5)
    await sensors("dc_power0", var.set_dc_power0)
    await sensors("dc_power1", var.set_dc_power1)
    await sensors("dc_power2", var.set_dc_power2)
    await sensors("dc_power3", var.set_dc_power3)
    await sensors("dc_power4", var.set_dc_power4)
    await sensors("dc_power5", var.set_dc_power5)
    await sensors("dc_yield_day0", var.set_dc_yield_day0)
    await sensors("dc_yield_day1", var.set_dc_yield_day1)
    await sensors("dc_yield_day2", var.set_dc_yield_day2)
    await sensors("dc_yield_day3", var.set_dc_yield_day3)
    await sensors("dc_yield_day4", var.set_dc_yield_day4)
    await sensors("dc_yield_day5", var.set_dc_yield_day5)
    await sensors("dc_yield_total0", var.set_dc_yield_total0)
    await sensors("dc_yield_total1", var.set_dc_yield_total1)
    await sensors("dc_yield_total2", var.set_dc_yield_total2)
    await sensors("dc_yield_total3", var.set_dc_yield_total3)
    await sensors("dc_yield_total4", var.set_dc_yield_total4)
    await sensors("dc_yield_total5", var.set_dc_yield_total5)

    await cg.register_component(var, config)

    if CORE.using_arduino:
        cg.add_library("SPI", None)

    cg.add_define("USE_HOYMILES_RF24")
    cg.add_library("nrf24/RF24", "1.6.2")
