"""Translate measured motion and explicit vehicle signals into timed rear lights."""

import math
from dataclasses import dataclass
from enum import StrEnum

from interfaces.vehicle_lights import PATTERNS, Intention, Light, Timing

STILL_MPS = 0.003
TURN_ON_RAD_S = 0.10
TURN_OFF_RAD_S = 0.06
BRAKE_MPS2 = 0.04
MAX_INPUT_AGE_S = 0.5


class Turn(StrEnum):
    AUTO = 'auto'
    NONE = 'none'
    LEFT = 'left'
    RIGHT = 'right'


@dataclass(frozen=True, slots=True)
class Motion:
    """Signed forward velocity and acceleration. Positive yaw turns left."""

    speed_mps: float
    yaw_rate_rad_s: float = 0.0
    acceleration_mps2: float = 0.0
    turn: Turn = Turn.AUTO
    brake: bool = False
    emergency: bool = False

    def __post_init__(self):
        for value in (self.speed_mps, self.yaw_rate_rad_s, self.acceleration_mps2):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError('Expected finite motion measurements')
        if type(self.brake) is not bool or type(self.emergency) is not bool:
            raise ValueError('Expected boolean brake and emergency flags')
        object.__setattr__(self, 'turn', Turn(self.turn))

    def intention(self, previous: Intention = Intention.UNKNOWN) -> Intention:
        if self.emergency:
            return Intention.EMERGENCY
        # The four physical colors cannot encode simultaneous braking and turning.
        slowing = (
            self.acceleration_mps2 * (1 if self.speed_mps >= 0 else -1) <= -BRAKE_MPS2
        )
        if self.brake or abs(self.speed_mps) <= STILL_MPS or slowing:
            return Intention.BRAKING
        if self.speed_mps < 0:
            return Intention.REVERSING
        if self.turn != Turn.AUTO:
            return {
                Turn.LEFT: Intention.LEFT,
                Turn.RIGHT: Intention.RIGHT,
                Turn.NONE: Intention.NORMAL,
            }[self.turn]
        yaw = self.yaw_rate_rad_s
        if yaw >= TURN_ON_RAD_S or (
            previous == Intention.LEFT and yaw > TURN_OFF_RAD_S
        ):
            return Intention.LEFT
        if yaw <= -TURN_ON_RAD_S or (
            previous == Intention.RIGHT and yaw < -TURN_OFF_RAD_S
        ):
            return Intention.RIGHT
        return Intention.NORMAL


class Controller:
    """Use monotonic seconds. Equal commands refresh input age without restarting a phase."""

    def __init__(self, timing: Timing | None = None):
        self.timing = timing or Timing()
        self.mode = Intention.UNKNOWN
        self.started = 0.0
        self.last_tick = None
        self.last_input = None

    def step(self, now: float, command: Motion | Intention | None = None) -> Light:
        if not math.isfinite(now) or (
            self.last_tick is not None and now < self.last_tick
        ):
            raise ValueError('Monotonic time required')
        if (
            command is not None
            and not isinstance(command, Motion)
            and command not in PATTERNS
        ):
            raise ValueError('Unsupported light command')
        self.last_tick = now
        if self.last_input is None or now - self.last_input >= MAX_INPUT_AGE_S:
            self.mode = Intention.UNKNOWN
        if command is not None:
            mode = (
                command.intention(self.mode)
                if isinstance(command, Motion)
                else Intention(command)
            )
            if mode != self.mode:
                self.mode, self.started = mode, now
            self.last_input = now
        if self.mode == Intention.UNKNOWN:
            return Light.OFF
        pattern = PATTERNS[self.mode]
        phase = math.floor((now - self.started) / self.timing.half_period_s)
        return pattern[phase % len(pattern)]
