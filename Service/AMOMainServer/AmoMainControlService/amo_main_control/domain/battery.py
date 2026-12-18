"""Battery voltage -> filtered voltage, percent and level.

Pinky Pro readings are noisy: a resting robot read 7.52 and 7.19 V in turn
because one bad ADC sample pulls the average down, and the voltage dips under
motor load. One low reading must not exclude or stop a robot, so the level uses
the median of the last readings and changes only after `confirm` readings in a
row. Adapted from pinky-security-patrol battery_monitor.py.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import StrEnum
from statistics import median


class BatteryLevel(StrEnum):
    UNKNOWN = 'UNKNOWN'
    OK = 'OK'
    LOW = 'LOW'
    CRITICAL = 'CRITICAL'


@dataclass(frozen=True, slots=True)
class BatteryConfig:
    low_voltage: float = 7.0  # Driving baseline rule: no driving below 7.0 V.
    critical_voltage: float = 6.8
    window: int = 5
    confirm: int = 2
    # (voltage, percent) pairs sorted by voltage, straight lines in between.
    # Default is Pinky's own line (6.8 V = 0 %, 7.6 V = 100 %) until calibrated.
    curve: tuple[tuple[float, float], ...] = field(default=((6.8, 0.0), (7.6, 100.0)))


def percent_of(voltage: float, curve: tuple[tuple[float, float], ...]) -> float:
    if voltage <= curve[0][0]:
        return curve[0][1]
    for (v0, p0), (v1, p1) in zip(curve, curve[1:], strict=False):
        if voltage <= v1:
            return p0 + (p1 - p0) * (voltage - v0) / (v1 - v0)
    return curve[-1][1]


def voltage_of(percent: float, curve: tuple[tuple[float, float], ...]) -> float:
    """Inverse of percent_of, to restore a stored reading."""
    return percent_of(percent, tuple((p, v) for v, p in curve))


class BatteryFilter:
    def __init__(self, config: BatteryConfig | None = None) -> None:
        self.config = config or BatteryConfig()
        self._samples: deque[float] = deque(maxlen=max(1, self.config.window))
        self.level = BatteryLevel.UNKNOWN
        self.voltage: float | None = None
        self._candidate: BatteryLevel | None = None
        self._count = 0

    @property
    def percent(self) -> float | None:
        if self.voltage is None:
            return None
        return percent_of(self.voltage, self.config.curve)

    def classify(self, voltage: float) -> BatteryLevel:
        if voltage <= self.config.critical_voltage:
            return BatteryLevel.CRITICAL
        if voltage <= self.config.low_voltage:
            return BatteryLevel.LOW
        return BatteryLevel.OK

    def update(self, voltage: float) -> BatteryLevel:
        """Add one reading; return the (possibly unchanged) level."""
        if voltage <= 0:
            return self.level  # A zero reading is a bad sample, not an empty battery.
        self._samples.append(voltage)
        self.voltage = median(self._samples)
        seen = self.classify(self.voltage)
        if self.level is BatteryLevel.UNKNOWN:
            self.level = seen
            return self.level
        if seen is self.level:
            self._candidate, self._count = None, 0
            return self.level
        if seen is not self._candidate:
            self._candidate, self._count = seen, 0
        self._count += 1
        if self._count >= self.config.confirm:
            self.level, self._candidate, self._count = seen, None, 0
        return self.level
