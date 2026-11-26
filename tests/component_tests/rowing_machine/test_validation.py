"""The two time periods have to stay inside what the firmware counts in."""

import pytest

from esphome.components import rowing_machine
from esphome.components.esp32 import KEY_BOARD, KEY_VARIANT, VARIANT_ESP32
from esphome.config_validation import Invalid
from esphome.const import (
    CONF_INTERNAL_FILTER,
    CONF_NAME,
    CONF_PIN,
    CONF_TIMEOUT,
    PlatformFramework,
)
from esphome.types import ConfigType
from tests.component_tests.types import SetCoreConfigCallable


def periods_config(internal_filter: str, timeout: str) -> ConfigType:
    """The validated shape CONFIG_SCHEMA hands to the cross-key validator."""
    return {
        CONF_INTERNAL_FILTER: rowing_machine.validate_internal_filter(internal_filter),
        CONF_TIMEOUT: rowing_machine.validate_timeout(timeout),
    }


def hub_config(internal_filter: str, timeout: str) -> ConfigType:
    """The smallest config a user can write that carries both periods."""
    return {
        CONF_NAME: "erg",
        CONF_PIN: "GPIO4",
        rowing_machine.CONF_MAGNETS: 16,
        CONF_INTERNAL_FILTER: internal_filter,
        CONF_TIMEOUT: timeout,
    }


def set_accepted_target(set_core_config: SetCoreConfigCallable) -> None:
    """A platform the component allows, plus a board so the pin schema resolves."""
    set_core_config(
        PlatformFramework.ESP32_IDF,
        platform_data={KEY_BOARD: "esp32dev", KEY_VARIANT: VARIANT_ESP32},
    )


def test_filter_at_the_firmware_floor_is_accepted() -> None:
    assert rowing_machine.validate_internal_filter("1ms").total_milliseconds == 1


def test_filter_wider_than_the_floor_is_accepted() -> None:
    assert rowing_machine.validate_internal_filter("2ms").total_microseconds == 2000


def test_filter_below_the_firmware_floor_is_rejected() -> None:
    with pytest.raises(Invalid):
        rowing_machine.validate_internal_filter("0.5ms")


def test_timeout_within_the_countable_range_is_accepted() -> None:
    assert rowing_machine.validate_timeout("1ms").total_milliseconds == 1
    assert rowing_machine.validate_timeout("15min").total_minutes == 15


def test_timeout_below_the_firmware_floor_is_rejected() -> None:
    with pytest.raises(Invalid):
        rowing_machine.validate_timeout("0ms")


def test_timeout_past_the_countable_range_is_rejected() -> None:
    with pytest.raises(Invalid):
        rowing_machine.validate_timeout("16min")


def test_filter_wider_than_the_shortest_edge_gap_is_rejected() -> None:
    with pytest.raises(Invalid):
        rowing_machine.validate_internal_filter("6ms")


def test_periods_the_silence_gate_can_pass_are_accepted() -> None:
    assert rowing_machine.validate_periods(periods_config("2ms", "5s"))


def test_filter_as_long_as_the_timeout_is_rejected() -> None:
    with pytest.raises(Invalid):
        rowing_machine.validate_periods(periods_config("5ms", "5ms"))


def test_the_schema_rejects_a_filter_as_long_as_the_timeout(
    set_core_config: SetCoreConfigCallable,
) -> None:
    # Only CONFIG_SCHEMA puts validate_periods after the two per-key validators; calling it
    # directly above cannot tell us the wiring is still there.
    set_accepted_target(set_core_config)
    with pytest.raises(Invalid, match="must stay shorter than"):
        rowing_machine.CONFIG_SCHEMA(hub_config("5ms", "5ms"))


def test_the_schema_rejects_an_over_ceiling_filter(
    set_core_config: SetCoreConfigCallable,
) -> None:
    set_accepted_target(set_core_config)
    with pytest.raises(Invalid, match="at most 5ms"):
        rowing_machine.CONFIG_SCHEMA(hub_config("6ms", "30s"))


def test_the_schema_accepts_a_healthy_pair(
    set_core_config: SetCoreConfigCallable,
) -> None:
    set_accepted_target(set_core_config)
    config = rowing_machine.CONFIG_SCHEMA(hub_config("2ms", "30s"))
    assert config[CONF_INTERNAL_FILTER].total_milliseconds == 2
    assert config[CONF_TIMEOUT].total_milliseconds == 30000
