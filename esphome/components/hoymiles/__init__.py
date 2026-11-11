import esphome.codegen as cg
from esphome.components import time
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
)
from esphome.core import CORE
from esphome.pins import (
    CONF_NUMBER,
    gpio_input_pin_schema,
    gpio_output_pin_schema,
    internal_gpio_input_pin_schema,
)
from esphome.types import ConfigType

AUTO_LOAD = ["sensor"]
DEPENDENCIES = ["time"]
CODEOWNERS = ["@esphome/core"]
DOMAIN = "hoymiles"

CONF_HOYMILES_ID = "hoymiles_id"

CONF_SERIAL = "serial"
CONF_DTU_SERIAL = "dtu_serial"
CONF_SPI_HOST = "spi_host"
CONF_CE_PIN = "ce_pin"
CONF_PA_LEVEL = "pa_level"

# Must match MAX_DC_CHANNELS in hoymiles.h: the largest supported inverter has four inputs.
MAX_DC_CHANNELS = 4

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


# The two high bytes of an inverter serial name its model, matched as OpenDTU matches them:
# one rule covers the whole production range of a family (high bits shifted, then masked),
# the other the older single codes still in the field.
SERIAL_PREFIX = {
    "HM_1CH": (4, 0xFF, 0x12, (0x1022, 0x1121)),
    "HM_2CH": (4, 0xFF, 0x14, (0x1042, 0x1141)),
    "HM_4CH": (4, 0xFF, 0x16, (0x1062, 0x1161)),
    "HERF_1CH": (0, 0xFFFF, 0x2841, ()),
    "HERF_2CH": (0, 0xFFFF, 0x2821, ()),
    "HERF_4CH": (0, 0xFFFF, 0x2801, ()),
}


def _check_serial_model(config: ConfigType) -> ConfigType:
    """Reject a serial that cannot belong to the configured model."""
    shift, mask, value, legacy = SERIAL_PREFIX[config[CONF_MODEL]]
    high = (config[CONF_SERIAL] >> 32) & 0xFFFF
    if ((high >> shift) & mask) != value and high not in legacy:
        raise cv.Invalid(
            f"serial {config[CONF_SERIAL]:#x} does not match model {config[CONF_MODEL]};"
            " check the serial or the model"
        )
    return config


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
            cv.Optional(CONF_PA_LEVEL, default="min"): cv.enum(
                {
                    "min": 0,
                    "low": 1,
                    "mid": 2,
                    "max": 3,
                },
                lower=True,
            ),
            cv.Optional(CONF_IRQ_PIN): internal_gpio_input_pin_schema,
            cv.GenerateID(CONF_TIME_ID): cv.use_id(time.RealTimeClock),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(cv.polling_component_schema("60s")),
    cv.only_on_esp32,
    cv.only_with_arduino,
    cv.has_none_or_all_keys(CONF_CLK_PIN, CONF_MISO_PIN, CONF_MOSI_PIN, CONF_CS_PIN),
    _check_serial_model,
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
    cg.add(var.set_pa_level(config[CONF_PA_LEVEL]))
    if CONF_CLK_PIN in config:
        cg.add(
            var.set_spi_pins(
                config[CONF_CLK_PIN][CONF_NUMBER],
                config[CONF_MISO_PIN][CONF_NUMBER],
                config[CONF_MOSI_PIN][CONF_NUMBER],
                config[CONF_CS_PIN][CONF_NUMBER],
            )
        )
    if pin_config := config.get(CONF_IRQ_PIN):
        cg.add(var.set_irq_pin(await cg.gpio_pin_expression(pin_config)))
    clock = await cg.get_variable(config[CONF_TIME_ID])
    cg.add(var.set_time(clock))
    await cg.register_component(var, config)

    if CORE.using_arduino:
        cg.add_library("SPI", None)

    cg.add_define("USE_HOYMILES_RF24")
    cg.add_library("nrf24/RF24", "1.6.2")
