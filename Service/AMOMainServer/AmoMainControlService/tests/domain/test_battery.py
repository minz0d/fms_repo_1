import pytest

from amo_main_control.domain.battery import (
    BatteryConfig,
    BatteryFilter,
    BatteryLevel,
    percent_of,
)


def test_percent_follows_pinky_default_line() -> None:
    curve = BatteryConfig().curve
    assert percent_of(6.8, curve) == 0.0
    assert percent_of(7.6, curve) == 100.0
    assert percent_of(7.0, curve) == pytest.approx(25.0)
    assert percent_of(8.0, curve) == 100.0


def test_one_bad_reading_does_not_change_the_level() -> None:
    battery = BatteryFilter()
    for v in (7.5, 7.52, 7.19, 7.51):  # 7.19: one bad ADC sample (measured)
        battery.update(v)
    assert battery.level is BatteryLevel.OK


def test_zero_reading_is_ignored() -> None:
    battery = BatteryFilter()
    battery.update(7.4)
    assert battery.update(0.0) is BatteryLevel.OK
    assert battery.voltage == pytest.approx(7.4)


def test_level_drops_only_after_confirmed_readings() -> None:
    battery = BatteryFilter(BatteryConfig(window=1, confirm=2))
    battery.update(7.3)
    assert battery.update(6.95) is BatteryLevel.OK
    assert battery.update(6.95) is BatteryLevel.LOW
    battery.update(6.7)
    assert battery.update(6.7) is BatteryLevel.CRITICAL
