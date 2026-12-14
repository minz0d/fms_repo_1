"""Camera capture and odometry timestamps use the same Pinky Unix clock in ns."""

from dataclasses import dataclass
from math import isfinite

from settings import FRAME, HEIGHT, LIMITS, STRIPE_M, VERSION, WIDTH


def bounded(value: float, low: float, high: float) -> bool:
    return type(value) in (float, int) and isfinite(value) and low <= value <= high


@dataclass(frozen=True, slots=True)
class Stripe:
    near_m: float
    far_m: float
    width_px: float

    def __post_init__(self):
        if not (
            bounded(self.near_m, 0.04, 0.75)
            and bounded(self.far_m, 0.04, 0.8)
            and STRIPE_M - 0.008 - 1e-8
            <= self.far_m - self.near_m
            <= STRIPE_M + 0.010 + 1e-8
            and bounded(self.width_px, 1, 150)
        ):
            raise ValueError('Invalid stripe edges')


@dataclass(frozen=True, slots=True)
class Observation:
    source_ns: int
    signal: str
    lamp_reason: str
    lamp_box: list[int] | None
    limit: int
    lane: dict
    visible_from_m: float | None
    lines: tuple[Stripe, ...]
    frame: str = FRAME
    version: int = VERSION

    def __post_init__(self):
        if (
            self.frame != FRAME
            or type(self.version) is not int
            or self.version != VERSION
            or type(self.source_ns) is not int
            or self.source_ns <= 0
            or self.signal not in ('UNKNOWN', 'RED', 'GREEN', 'YELLOW')
            or type(self.limit) is not int
            or self.limit not in LIMITS
            or not isinstance(self.lamp_reason, str)
            or len(self.lamp_reason) > 100
            or len(self.lines) > 4
        ):
            raise ValueError('Observation contract mismatch')
        if self.lamp_box is not None:
            x1, y1, x2, y2 = self.lamp_box
            if not all(type(v) is int for v in self.lamp_box) or not (
                0 <= x1 < x2 <= WIDTH and 0 <= y1 < y2 <= HEIGHT
            ):
                raise ValueError('Invalid signal region')
        elif self.signal != 'UNKNOWN':
            raise ValueError('Signal without location')
        if self.visible_from_m is not None and not bounded(
            self.visible_from_m, 0.04, 0.50
        ):
            raise ValueError('Invalid visibility bound')
        if self.lines and self.visible_from_m is None:
            raise ValueError('No calibration for stripes')
        if not isinstance(self.lane, dict) or not isinstance(
            self.lane.get('reason'), str
        ):
            raise ValueError('Invalid lane data')
        for name in (
            'left_y_m',
            'right_y_m',
            'left_heading_rad',
            'front_distance_m',
            'observed_width_m',
        ):
            if self.lane.get(name) is not None and not bounded(self.lane[name], -2, 2):
                raise ValueError(f'Invalid lane field {name}')

    @classmethod
    def parse(cls, obj: dict) -> 'Observation':
        if (
            obj.get('frame') != FRAME
            or obj.get('version') != VERSION
            or not isinstance(obj.get('lines'), list)
        ):
            raise ValueError('Missing camera contract')
        return cls(**{**obj, 'lines': tuple(Stripe(**s) for s in obj['lines'])})
