import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import CONF_TARGET
from esphome.types import ConfigType

from . import CONF_ROWING_MACHINE_ID, RowingMachine

DEPENDENCIES = ["rowing_machine"]

CONF_FORCE_CURVE = "force_curve"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ROWING_MACHINE_ID): cv.use_id(RowingMachine),
        cv.Optional(CONF_FORCE_CURVE): text_sensor.text_sensor_schema(
            icon="mdi:chart-line",
        ),
        cv.Optional(CONF_TARGET): text_sensor.text_sensor_schema(
            icon="mdi:flag-checkered",
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_ROWING_MACHINE_ID])
    text_sensors = text_sensor.sub_text_sensors(config)
    await text_sensors(CONF_FORCE_CURVE, hub.set_curve_sensor)
    await text_sensors(CONF_TARGET, hub.set_target_sensor)
