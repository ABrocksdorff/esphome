"""The two time periods have to stay inside what the firmware counts in."""

import pytest

from esphome.components import rowing_machine
from esphome.config_validation import Invalid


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
