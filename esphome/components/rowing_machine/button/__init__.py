import esphome.codegen as cg
from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_RESET, ENTITY_CATEGORY_CONFIG, ICON_RESTART
from esphome.types import ConfigType

from .. import CONF_ROWING_MACHINE_ID, RowingMachine, rowing_machine_ns

DEPENDENCIES = ["rowing_machine"]

ResetStatsButton = rowing_machine_ns.class_("ResetStatsButton", button.Button)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ROWING_MACHINE_ID): cv.use_id(RowingMachine),
        cv.Optional(CONF_RESET): button.button_schema(
            ResetStatsButton,
            entity_category=ENTITY_CATEGORY_CONFIG,
            icon=ICON_RESTART,
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_ROWING_MACHINE_ID])
    if (reset_conf := config.get(CONF_RESET)) is not None:
        await button.new_button(reset_conf, hub)
