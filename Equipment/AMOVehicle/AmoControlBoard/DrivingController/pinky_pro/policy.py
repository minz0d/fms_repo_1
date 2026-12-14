"""Two independent world-space stop lines on a surveyed straight course."""

from collections import deque
from dataclasses import dataclass, field
from math import isfinite
from statistics import median

from contract import Observation, Stripe
from settings import (
    CREEP_MPS,
    DELAY_S,
    GAP_M,
    LIMITS,
    MAX_AGE_NS,
    MAX_BLIND_M,
    MAX_SPEED_MPS,
    NOSE_M,
    REAR_M,
    STILL_MPS,
    STRIPE_M,
    TOLERANCE_M,
    braking_distance,
    speed_cap,
)

MATCH_M = 0.04
SEPARATION_M = 0.08


@dataclass
class Line:
    id: int
    samples: deque = field(default_factory=lambda: deque(maxlen=3))
    anchor: float | None = None
    last_ns: int = 0
    seen_at: float = 0.0
    visible: bool = False
    width_px: float | None = None

    @property
    def world(self) -> float | None:
        return median(self.samples) if self.samples else None

    def observe(self, stamp: int, capture_m: float, stripe: Stripe | None) -> None:
        if stamp <= self.last_ns:
            return
        self.visible = False
        if stripe is None:
            if self.anchor is None:
                self.samples.clear()
            return
        world = capture_m + stripe.near_m
        if self.anchor is None:
            if stamp - self.last_ns > MAX_AGE_NS or (
                self.samples and abs(self.world - world) > MATCH_M
            ):
                self.samples.clear()
        elif abs(self.anchor - world) > MATCH_M:
            return
        self.samples.append(world)
        if len(self.samples) == 3 and self.anchor is None:
            self.anchor = self.world
        self.visible = True
        self.last_ns = stamp
        self.seen_at = capture_m
        self.width_px = stripe.width_px

    def range_at(
        self, station: float, minimum: float | None
    ) -> tuple[float | None, str]:
        if self.anchor is None:
            return None, 'UNCONFIRMED'
        axle = self.world - station
        if self.visible:
            return axle - NOSE_M, 'VISION'
        if (
            minimum is not None
            and self.world - self.seen_at <= minimum + 0.018
            and axle <= minimum + 0.006
            and 0 <= station - self.seen_at <= MAX_BLIND_M
        ):
            return axle - NOSE_M, 'ODOMETRY'
        return None, 'LOST'


@dataclass(frozen=True)
class Decision:
    state: str
    reason: str
    v_mps: float
    line_id: int
    gap_m: float | None
    source: str
    width_px: float | None
    terminal: bool = False


class Policy:
    def __init__(self):
        self.first, self.second = Line(1), Line(2)
        self.last_ns = 0
        self.green_count = 0
        self.released = False
        self.cleared = False
        self.waiting = False
        self.done = None
        self.last_tick = None
        self.station = 0.0
        self.red_seen = False
        self.uncertain_second_m = None

    def observe(self, obs: Observation, capture_m: float) -> None:
        if obs.source_ns <= self.last_ns:
            return
        consecutive = obs.source_ns - self.last_ns <= MAX_AGE_NS
        self.last_ns = obs.source_ns
        self.green_count = (
            (self.green_count + 1 if consecutive else 1) if obs.signal == 'GREEN' else 0
        )
        if obs.signal in ('RED', 'YELLOW') and not self.cleared:
            self.red_seen = True
        ordered = sorted(obs.lines, key=lambda line: line.near_m)
        first = self.first
        near = next(
            (
                line
                for line in ordered
                if first.anchor is None
                or abs(capture_m + line.near_m - first.anchor) <= MATCH_M
            ),
            None,
        )
        first.observe(obs.source_ns, capture_m, near)
        if first.anchor is None:
            return
        far = next(
            (
                line
                for line in ordered
                if capture_m + line.near_m > first.anchor + SEPARATION_M
            ),
            None,
        )
        self.uncertain_second_m = None
        if far is not None and far.far_m - far.near_m < STRIPE_M - 0.005 - 1e-8:
            self.uncertain_second_m = capture_m + far.near_m
            far = None
        self.second.observe(obs.source_ns, capture_m, far)

    def step(
        self,
        obs: Observation,
        *,
        now_s: float,
        station: float,
        speed: float,
        lane_v: float,
        lane_issue: str | None,
        capture_m: float | None,
    ) -> Decision:
        if self.done:
            return self.done
        if (
            not all(map(isfinite, (station, speed, lane_v, now_s)))
            or station < self.station - 0.002
            or speed < -STILL_MPS
            or speed > MAX_SPEED_MPS + 0.02
            or lane_v < 0
        ):
            raise ValueError('INVALID_MOTION_INPUT')
        if self.last_tick is not None and not 0 < now_s - self.last_tick <= DELAY_S:
            raise ValueError('CONTROL_TIMEOUT')
        self.last_tick = now_s
        self.station = max(station, self.station)
        speed = max(0.0, speed)
        if (
            capture_m is None
            or not 0 <= capture_m <= self.station + 0.002
            or obs.source_ns < self.last_ns
        ):
            return Decision(
                'HOLD',
                'ODOMETRY_ALIGNMENT',
                0.0,
                2 if self.cleared else 1,
                None,
                'UNKNOWN',
                None,
            )
        self.observe(obs, capture_m)
        if self.released and self.station >= self.first.world + REAR_M + STRIPE_M:
            self.cleared = True
        if (
            self.first.anchor is not None
            and not self.cleared
            and self.red_seen
            and self.station + NOSE_M < self.first.world
        ):
            self.released = False
        target = self.second if self.cleared else self.first
        gap, source = target.range_at(self.station, obs.visible_from_m)
        cap = min(lane_v, LIMITS[obs.limit])

        def decide(state, reason, v=0.0, terminal=False):
            result = Decision(
                state, reason, v, target.id, gap, source, target.width_px, terminal
            )
            if terminal:
                self.done = result
            return result

        if lane_issue or cap <= 0:
            return decide('HOLD', lane_issue or 'LANE_UNAVAILABLE')
        if self.cleared:
            if target.anchor is None:
                possible = (
                    self.uncertain_second_m
                    if self.uncertain_second_m is not None
                    else target.world
                )
                if possible is not None:
                    room = possible - self.station - NOSE_M - GAP_M
                    reserve = braking_distance(max(speed, cap)) + TOLERANCE_M
                    if room <= reserve:
                        return decide('HOLD', 'UNCONFIRMED_SECOND_LINE_NEAR')
                    return decide(
                        'FOLLOW',
                        'CONFIRM_SECOND_LINE',
                        min(cap, speed_cap(room - reserve, speed)),
                    )
            if not target.samples:
                return decide('FOLLOW', 'SEARCH_SECOND_LINE', cap)
        else:
            if target.anchor is None:
                return decide('HOLD', 'CONFIRM_FIRST_LINE')
            if (
                not self.released
                and self.green_count >= 3
                and gap is not None
                and gap >= GAP_M - TOLERANCE_M
                and (not self.red_seen or speed <= STILL_MPS)
            ):
                self.released = True
                self.red_seen = False
                self.waiting = False
            if self.released:
                # A second stripe that is too close for the rear to clear the first
                # must never be crossed on the first lamp's authorization.
                next_line = self.second.world or self.uncertain_second_m
                if next_line is not None:
                    room = next_line - self.station - NOSE_M - GAP_M
                    if room <= braking_distance(max(speed, cap)) + TOLERANCE_M:
                        target = self.second
                        gap, source = target.range_at(self.station, obs.visible_from_m)
                        return decide('HOLD', 'INSUFFICIENT_LINE_SPACING')
                return decide('CROSS_FIRST', 'GREEN_CONFIRMED', cap)
            if gap is None:
                return decide('HOLD', 'LINE_LOST')
            if gap < GAP_M - TOLERANCE_M:
                return decide('STOP', 'LINE_OVERRUN', terminal=True)
            if self.waiting:
                return decide('WAIT_GREEN', 'RED_STOP')
            if obs.signal not in ('RED', 'YELLOW'):
                return decide(
                    'HOLD',
                    'CONFIRM_GREEN' if obs.signal == 'GREEN' else obs.lamp_reason,
                )
        if gap is None:
            return decide('HOLD', 'LINE_LOST')
        remaining = max(0.0, gap - GAP_M)
        if gap < GAP_M - TOLERANCE_M:
            return decide('STOP', 'LINE_OVERRUN', terminal=True)
        if remaining <= 0.002 or (
            speed <= CREEP_MPS and remaining <= braking_distance(speed)
        ):
            if self.cleared:
                return decide('STOP', 'SECOND_LINE_STOP', terminal=True)
            self.waiting = True
            return decide('WAIT_GREEN', 'RED_STOP')
        if source == 'ODOMETRY':
            cap = min(cap, CREEP_MPS)
        return decide(
            'BRAKE_SECOND' if self.cleared else 'BRAKE_RED',
            'TARGET_APPROACH',
            min(cap, speed_cap(remaining, speed)),
        )
