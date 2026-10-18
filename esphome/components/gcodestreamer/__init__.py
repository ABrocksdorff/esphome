import esphome.codegen as cg
from esphome.components import binary_sensor, uart
import esphome.config_validation as cv
from esphome.const import CONF_BUFFER_SIZE, CONF_PORT, PLATFORM_ESP8266

CODEOWNERS = ["@ABrocksdorff"]

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["async_tcp", "binary_sensor"]

gcodestreamer_ns = cg.esphome_ns.namespace("gcodestreamer")
GCodeStreamer = gcodestreamer_ns.class_(
    "GCodeStreamer",
    binary_sensor.BinarySensor,
    cg.Component,
    uart.UARTDevice,
)

CONFIG_SCHEMA = cv.All(
    binary_sensor.binary_sensor_schema(GCodeStreamer)
    .extend(uart.UART_DEVICE_SCHEMA)
    .extend(
        cv.Schema(
            {
                cv.Optional(CONF_PORT, default=1212): cv.port,
                cv.Optional(CONF_BUFFER_SIZE, default=16): cv.int_range(min=16, max=64),
            }
        )
    )
    .extend(cv.COMPONENT_SCHEMA),
    cv.only_on(PLATFORM_ESP8266),
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "gcodestreamer",
    require_rx=True,
    require_tx=True,
)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_buffer_size(config[CONF_BUFFER_SIZE]))
