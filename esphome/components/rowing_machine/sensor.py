import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_DISTANCE,
    CONF_DIV_RATIO,
    CONF_POWER,
    CONF_SPEED,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_SPEED,
    ICON_COUNTER,
    ICON_POWER,
    ICON_TIMER,
    ICON_WATER,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_METER,
    UNIT_METER_PER_SECOND,
    UNIT_MILLISECOND,
    UNIT_SECOND,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)
from esphome.types import ConfigType

from . import CONF_ROWING_MACHINE_ID, RowingMachine

DEPENDENCIES = ["rowing_machine"]

# A split is 500 m of boat travel, the SPLIT_DISTANCE_M the firmware divides by.
UNIT_SPLIT = "s/500m"
UNIT_STROKES_PER_MINUTE = "spm"
UNIT_FORCE = "N"
ICON_ROWING = "mdi:rowing"

CONF_SPLIT = "split"
CONF_FORCE = "force"
CONF_HANDLE_POWER = "handle_power"
CONF_WORK = "work"
CONF_STROKES = "strokes"
CONF_TOTAL_TIME = "total_time"
CONF_DRAG = "drag"
CONF_STROKE_RATE = "stroke_rate"
CONF_DRIVE_DURATION = "drive_duration"
CONF_RELEASE_DURATION = "release_duration"
CONF_DRIVE_LENGTH = "drive_length"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_ROWING_MACHINE_ID): cv.use_id(RowingMachine),
        cv.Optional(CONF_SPEED): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER_PER_SECOND,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_SPEED,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_ROWING,
        ),
        cv.Optional(CONF_SPLIT): sensor.sensor_schema(
            unit_of_measurement=UNIT_SPLIT,
            accuracy_decimals=1,
            icon=ICON_TIMER,
        ),
        cv.Optional(CONF_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_POWER,
        ),
        cv.Optional(CONF_FORCE): sensor.sensor_schema(
            unit_of_measurement=UNIT_FORCE,
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # Mean mechanical watts at the handle over the drive phase that just closed: the same
        # force the `force` sensor reports, times the cord speed.
        cv.Optional(CONF_HANDLE_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_POWER,
        ),
        cv.Optional(CONF_DISTANCE): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_DISTANCE,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_WORK): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT_HOURS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_STROKES): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            icon=ICON_COUNTER,
        ),
        cv.Optional(CONF_TOTAL_TIME): sensor.sensor_schema(
            unit_of_measurement=UNIT_SECOND,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_DRAG): sensor.sensor_schema(
            accuracy_decimals=1,
            icon=ICON_WATER,
        ),
        cv.Optional(CONF_DIV_RATIO): sensor.sensor_schema(
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_STROKE_RATE): sensor.sensor_schema(
            unit_of_measurement=UNIT_STROKES_PER_MINUTE,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_ROWING,
        ),
        cv.Optional(CONF_DRIVE_DURATION): sensor.sensor_schema(
            unit_of_measurement=UNIT_MILLISECOND,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_RELEASE_DURATION): sensor.sensor_schema(
            unit_of_measurement=UNIT_MILLISECOND,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        # Metres of cord the drive paid out, not pulses: pulses * 2*pi*drum_radius / magnets, about
        # 2.3 cm per pulse on the default 16 magnet wheel and 0.0575 m drum.
        cv.Optional(CONF_DRIVE_LENGTH): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER,
            accuracy_decimals=2,
            icon=ICON_COUNTER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_ROWING_MACHINE_ID])
    sensors = sensor.sub_sensors(config)
    await sensors(CONF_SPEED, hub.set_speed_sensor)
    await sensors(CONF_SPLIT, hub.set_split_sensor)
    await sensors(CONF_POWER, hub.set_power_sensor)
    await sensors(CONF_FORCE, hub.set_force_sensor)
    await sensors(CONF_HANDLE_POWER, hub.set_handle_power_sensor)
    await sensors(CONF_DISTANCE, hub.set_distance_sensor)
    await sensors(CONF_WORK, hub.set_work_sensor)
    await sensors(CONF_STROKES, hub.set_strokes_sensor)
    await sensors(CONF_TOTAL_TIME, hub.set_total_time_sensor)
    await sensors(CONF_DRAG, hub.set_drag_sensor)
    await sensors(CONF_DIV_RATIO, hub.set_div_ratio_sensor)
    await sensors(CONF_STROKE_RATE, hub.set_stroke_rate_sensor)
    await sensors(CONF_DRIVE_DURATION, hub.set_drive_duration_sensor)
    await sensors(CONF_RELEASE_DURATION, hub.set_release_duration_sensor)
    await sensors(CONF_DRIVE_LENGTH, hub.set_drive_length_sensor)
