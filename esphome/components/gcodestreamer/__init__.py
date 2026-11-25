import esphome.codegen as cg
from esphome.components import binary_sensor, socket, uart
import esphome.config_validation as cv
from esphome.const import CONF_BUFFER_SIZE, CONF_PORT
from esphome.types import ConfigType

CODEOWNERS = ["@ABrocksdorff"]

DEPENDENCIES = ["network", "uart"]
AUTO_LOAD = ["socket", "binary_sensor"]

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
    # The accepted peer and the listen socket.
    socket.consume_sockets(1, "gcodestreamer", socket.SocketType.TCP),
    socket.consume_sockets(1, "gcodestreamer", socket.SocketType.TCP_LISTEN),
)


FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    "gcodestreamer",
    require_rx=True,
    require_tx=True,
)


async def to_code(config: ConfigType) -> None:
    socket.require_tcp_listener()
    var = await binary_sensor.new_binary_sensor(
        config, config[CONF_PORT], config[CONF_BUFFER_SIZE]
    )
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
