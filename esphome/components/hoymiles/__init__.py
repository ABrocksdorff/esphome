from functools import partial

import esphome.codegen as cg
from esphome.components import sensor, time
import esphome.config_validation as cv
from esphome.const import (
    CONF_CLK_PIN,
    CONF_CS_PIN,
    CONF_ID,
    CONF_IRQ_PIN,
    CONF_MISO_PIN,
    CONF_MODEL,
    CONF_MOSI_PIN,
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
    gpio_output_pin_schema,
    internal_gpio_input_pin_schema,
)
from esphome.types import ConfigType

AUTO_LOAD = [sensor.DOMAIN]
CODEOWNERS = ["@esphome/core"]
DOMAIN = "hoymiles"

# Must match MAX_DC_CHANNELS in hoymiles.h: the largest supported inverter has four inputs.
MAX_DC_CHANNELS = 4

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

hoymiles_ns = cg.esphome_ns.namespace("hoymiles")
HoymilesStats = hoymiles_ns.class_("HoymilesStats", cg.PollingComponent)


# Only the inverters that answer on 2.4 GHz (HM and HERF) can be polled by an nRF24L01;
# HMS and HMT models use a CMT2300A instead and are not supported. The values must match
# the MODEL_ constants in hoymiles.h.
MODELS = {
    "HM_1CH": 0,
    "HM_2CH": 1,
    "HM_4CH": 2,
    "HERF_1CH": 3,
    "HERF_2CH": 4,
    "HERF_4CH": 5,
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
    for channel in range(MAX_DC_CHANNELS)
}
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_current{channel}"): _sensor_schema(UNIT_AMPERE, 2)
        for channel in range(MAX_DC_CHANNELS)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_power{channel}"): _sensor_schema(UNIT_WATT, 1)
        for channel in range(MAX_DC_CHANNELS)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_yield_day{channel}"): _sensor_schema(UNIT_WATT_HOURS, 1)
        for channel in range(MAX_DC_CHANNELS)
    }
)
DC_SENSOR_SCHEMA.update(
    {
        cv.Optional(f"dc_yield_total{channel}"): _sensor_schema(UNIT_WATT_HOURS, 2)
        for channel in range(MAX_DC_CHANNELS)
    }
)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(HoymilesStats),
            cv.Required(CONF_SERIAL): cv.hex_uint64_t,
            cv.Required(CONF_DTU_SERIAL): cv.hex_uint64_t,
            cv.Required(CONF_MODEL): cv.enum(MODELS, upper=True, space="_"),
            # The numbers are the Arduino core's SPI host constants.
            cv.Optional(CONF_SPI_HOST, default="hspi"): cv.enum(
                {
                    "vspi": 2,
                    "hspi": 3,
                },
                lower=True,
            ),
            cv.Optional(CONF_CLK_PIN): gpio_output_pin_schema,
            cv.Optional(CONF_MISO_PIN): gpio_input_pin_schema,
            cv.Optional(CONF_MOSI_PIN): gpio_output_pin_schema,
            cv.Optional(CONF_CS_PIN): gpio_output_pin_schema,
            cv.Required(CONF_CE_PIN): gpio_input_pin_schema,
            cv.Optional(CONF_IRQ_PIN): internal_gpio_input_pin_schema,
            cv.GenerateID(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
            **SCALAR_SCHEMA,
            **DC_SENSOR_SCHEMA,
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(cv.polling_component_schema("60s")),
    cv.only_on_esp32,
    cv.only_with_arduino,
    cv.has_none_or_all_keys(CONF_CLK_PIN, CONF_MISO_PIN, CONF_MOSI_PIN, CONF_CS_PIN),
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
    if CONF_CLK_PIN in config:
        cg.add(
            var.set_spi_pins(
                config[CONF_CLK_PIN][CONF_NUMBER],
                config[CONF_MISO_PIN][CONF_NUMBER],
                config[CONF_MOSI_PIN][CONF_NUMBER],
                config[CONF_CS_PIN][CONF_NUMBER],
            )
        )
    await cg.add_pin(var.set_irq_pin, config.get(CONF_IRQ_PIN))
    await cg.add_variable(var.set_time, config[CONF_TIME_ID])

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

    dc_setters = (
        ("dc_voltage", var.set_dc_voltage),
        ("dc_current", var.set_dc_current),
        ("dc_power", var.set_dc_power),
        ("dc_yield_day", var.set_dc_yield_day),
        ("dc_yield_total", var.set_dc_yield_total),
    )
    for prefix, set_dc in dc_setters:
        for channel in range(MAX_DC_CHANNELS):
            await sensors(f"{prefix}{channel}", partial(set_dc, channel))

    await cg.register_component(var, config)

    if CORE.using_arduino:
        cg.add_library("SPI", None)

    cg.add_define("USE_HOYMILES_RF24")
    cg.add_library("nrf24/RF24", "1.6.2")
