"""AMoDE light observations, driving intentions, and timing parameters."""

import math
from dataclasses import dataclass, fields
from enum import StrEnum


class Light(StrEnum):
    UNKNOWN = 'UNKNOWN'
    RED = 'RED'
    OFF = 'OFF'
    LEFT = 'LEFT_YELLOW'
    RIGHT = 'RIGHT_YELLOW'


class Intention(StrEnum):
    UNKNOWN = 'UNKNOWN'
    PENDING = 'PENDING'
    BRAKING = 'BRAKING_OR_STOPPED'
    NORMAL = 'NORMAL'
    EMERGENCY = 'EMERGENCY'
    LEFT = 'LEFT_TURN'
    RIGHT = 'RIGHT_TURN'
    REVERSING = 'REVERSING'


MODEL_LABELS = {
    'red_light': Light.RED,
    'light_off': Light.OFF,
    'left_yellow': Light.LEFT,
    'right_yellow': Light.RIGHT,
}
# Order defines the first transmitted phase. Receivers may see either phase first.
PATTERNS = {
    Intention.NORMAL: (Light.OFF,),
    Intention.BRAKING: (Light.RED,),
    Intention.EMERGENCY: (Light.RED, Light.OFF),
    Intention.LEFT: (Light.LEFT, Light.OFF),
    Intention.RIGHT: (Light.RIGHT, Light.OFF),
    Intention.REVERSING: (Light.LEFT, Light.RIGHT),
}
FLASH = {frozenset(seq): mode for mode, seq in PATTERNS.items() if len(seq) == 2}
STEADY = {seq[0]: mode for mode, seq in PATTERNS.items() if len(seq) == 1}


@dataclass(frozen=True, slots=True)
class Timing:
    half_period_s: float = 1.0
    tolerance_s: float = 0.25
    steady_s: float = 1.5
    debounce_s: float = 0.15
    min_confidence: float = 0.50
    observation_gap_s: float = 0.30
    unknown_after_s: float = 0.60

    def __post_init__(self) -> None:
        if not (
            all(math.isfinite(getattr(self, f.name)) for f in fields(self))
            and 0 < self.tolerance_s < self.half_period_s
            and self.steady_s > self.half_period_s + self.tolerance_s
            and 0 < self.debounce_s < self.half_period_s - self.tolerance_s
            and 0 < self.min_confidence <= 1
            and self.debounce_s <= self.observation_gap_s < self.unknown_after_s
        ):
            raise ValueError('Inconsistent AMoDE timing parameters')

    @property
    def max_phase_s(self) -> float:
        return self.half_period_s + self.tolerance_s

    def full_phase(self, age_s: float) -> bool:
        return abs(age_s - self.half_period_s) <= self.tolerance_s + 1e-8
