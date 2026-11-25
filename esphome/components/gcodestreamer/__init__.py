import esphome.codegen as cg
from esphome.components import binary_sensor, socket, uart
from esphome.components.const import CONF_ROLE
import esphome.config_validation as cv
from esphome.const import CONF_BUFFER_SIZE, CONF_PORT
import esphome.final_validate as fv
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


def _final_validate(config: ConfigType) -> ConfigType:
    # Two listeners cannot both serve one port. Only uart_tcp, tcp_uart and
    # gcodestreamer are compared here, not other listeners such as api.
    port = config[CONF_PORT]
    full_config = fv.full_config.get()
    servers = [
        *full_config.get("uart_tcp", []),
        *full_config.get("tcp_uart", []),
    ]
    if any(conf[CONF_ROLE] == "server" and conf[CONF_PORT] == port for conf in servers):
        raise cv.Invalid(
            f"Port {port} is already the listen port of a uart_tcp or tcp_uart server.",
            [CONF_PORT],
        )
    return config


FINAL_VALIDATE_SCHEMA = cv.All(
    uart.final_validate_device_schema(
        "gcodestreamer", require_rx=True, require_tx=True
    ),
    _final_validate,
)


async def to_code(config: ConfigType) -> None:
    socket.require_tcp_listener()
    var = await binary_sensor.new_binary_sensor(
        config, config[CONF_PORT], config[CONF_BUFFER_SIZE]
    )
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
