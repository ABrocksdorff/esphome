import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import ICON_WATER
from esphome.types import ConfigType

from . import CONF_ROWING_MACHINE_ID, RowingMachine

DEPENDENCIES = ["rowing_machine"]

CONF_DRIVE = "drive"
CONF_RELEASE = "release"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ROWING_MACHINE_ID): cv.use_id(RowingMachine),
        cv.Optional(CONF_DRIVE): binary_sensor.binary_sensor_schema(
            icon=ICON_WATER,
        ),
        cv.Optional(CONF_RELEASE): binary_sensor.binary_sensor_schema(
            icon="mdi:cloud-refresh",
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_ROWING_MACHINE_ID])
    binary_sensors = binary_sensor.sub_binary_sensors(config)
    await binary_sensors(CONF_DRIVE, hub.set_drive_sensor)
    await binary_sensors(CONF_RELEASE, hub.set_release_sensor)
