"""Crossing a junction without a map: the signal at the stop line, then a turn.

The seen stop line (confirmed by LineMemory) is where the signal decides: red
and unknown stop at the line, green goes, yellow goes only when it is too late
to stop; with no signal source the robot stops, waits and goes (GateRule).
Inside the junction there are no lane lines to follow (guide dashes at most),
so the turn is a path laid in odom from the lane the robot was keeping: on
past the line by `lead_m`, a quarter circle of `radius`, then straight on.
Once the robot has turned most of the way and the camera sees a lane that
starts on that path and runs its way, lane keeping takes the exit lane.
Units: metres, radians; points in odom.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from amode_drive.curves import circle, curve_cap
from amode_drive.follow import Limits, ramp, stop_cap, track
from amode_drive.geometry import Point, Polyline, Pose, apply, apply_all, inverse, wrap
from amode_drive.linememory import LineMemory
from amode_drive.signals import STALE_S, UNKNOWN, GateRule


@dataclass(frozen=True, slots=True)
class TurnShape:
    radius: float  # Centre line of the quarter circle.
    lead_m: float  # Stop line (near edge) to where the circle starts.


# The board's crossing, measured on a top photo (lane 0.195 m): left from the
# left-turn lane into the near lane of the crossing road, right from the
# right-turn lane round the kerb corner.
TURNS = {'left': TurnShape(0.33, 0.06), 'right': TurnShape(0.20, 0.05)}


@dataclass(slots=True)
class JunctionConfig:
    turn: str = ''  # left or right; empty: the run ends at the stop line.
    head: str = 'TL-W'  # Signal head of the approach.
    gate: str = 'auto'  # auto (signal while fresh), signal, stop_and_go
    gap_m: float = 0.03  # Front bumper to the stop line when stopped.
    exit_m: float = 0.4  # Lane keeping after the turn, then the run ends.
    speed: float = 0.05
    handover_deg: float = 55.0  # Turned this far, a seen lane may take over ...
    agree_m: float = 0.07  # ... if it starts this close to the turn path ...
    agree_deg: float = 30.0  # ... and runs this close to the exit heading.


def turn_path(anchor: Pose, line: Point, turn: str, shape: TurnShape) -> list[Point]:
    """Odom path from 0.1 m behind the anchor (lane centre under the robot)."""
    side = 1.0 if turn == 'left' else -1.0
    along = apply(inverse(anchor), line)[0] + shape.lead_m
    r, n = shape.radius, max(8, math.ceil(shape.radius * math.pi / 2 / 0.02))
    local = [(x * 0.02 - 0.1, 0.0) for x in range(round((along + 0.1) / 0.02))]
    for k in range(n + 1):
        a = math.pi / 2 * k / n
        local.append((along + r * math.sin(a), side * r * (1 - math.cos(a))))
    local += [(along + r, side * (r + 0.02 * k)) for k in range(1, 31)]
    return apply_all(anchor, local)


@dataclass(slots=True)
class Junction:
    config: JunctionConfig = field(default_factory=JunctionConfig)
    lines: LineMemory = field(default_factory=LineMemory)
    rule: GateRule = field(default_factory=GateRule)
    anchor: Pose | None = None  # Lane centre under the robot, last kept (odom).
    path: list[Point] | None = None  # The turn, odom, while crossing.
    line: Polyline | None = None  # The same path with distances.
    at: float = 0.0  # Robot's distance along it.
    passed: bool = False  # Through the junction: no more stop lines.

    def reset(self) -> None:
        self.lines.clear()
        self.rule.reset()
        self.anchor, self.path, self.line, self.passed = None, None, None, False

    def room(self, s, reach: float, lim: Limits) -> float | None:
        """Front bumper (plus the stop gap) to the confirmed stop line."""
        if self.passed:
            return None
        if s.stop is not None and s.t - s.stop_t <= 0.4:
            ahead = apply(inverse(s.odom), s.stop)[0]
            if 0.0 < ahead <= reach:
                self.lines.add(s.stop, s.odom[:2])
        if self.lines.line is None:
            return None
        ahead = apply(inverse(s.odom), self.lines.line)[0]
        return ahead - lim.half_length - self.config.gap_m

    def keep(self, odom: Pose, path: Polyline, room: float | None) -> None:
        """Follow the lane centre under the robot (base frame path): its heading
        over a 0.16 m chord, smoothed over frames (2 cm steps are too noisy) and
        held in the last 0.15 m, where little lane is left in view."""
        s0, _ = path.project((0.0, 0.0), -0.3, 0.4)
        (ax, ay, _), (bx, by, _) = path.at(s0 - 0.08), path.at(s0 + 0.08)
        x, y, _ = path.at(s0)
        yaw = wrap(odom[2] + math.atan2(by - ay, bx - ax))
        if self.anchor is not None:
            share = 0.1 if room is None or room > 0.15 else 0.0
            yaw = wrap(self.anchor[2] + share * wrap(yaw - self.anchor[2]))
        self.anchor = (*apply(odom, (x, y)), yaw)

    def go(self, s, room: float, v: float, lim: Limits) -> bool:
        """May the robot enter the junction now (a turn run only)?"""
        cfg = self.config
        if not cfg.turn:
            return False
        fresh = s.t - s.heads_t <= STALE_S
        mode = (
            ('signal' if fresh else 'stop_and_go') if cfg.gate == 'auto' else cfg.gate
        )
        self.rule.mode = mode
        head = s.heads.get(cfg.head, UNKNOWN) if fresh else UNKNOWN
        return self.rule.go(0.0, head, max(room, 0.0), False, v, lim.hard_brake, s.t)

    def begin(self, odom: Pose) -> None:
        anchor = self.anchor or odom
        shape = TURNS[self.config.turn]
        self.path = turn_path(anchor, self.lines.line, self.config.turn, shape)
        self.line, self.anchor, self.passed = Polyline(self.path), anchor, True
        self.at = self.line.project(odom[:2])[0]

    def drive(self, s, lim: Limits, v_now: float, dt: float, held: bool):
        """(v, yaw rate, ramped speed, state, info) along the turn."""
        line = self.line
        self.at = line.project(s.odom[:2], self.at - 0.1, self.at + 0.3)[0]
        piece = line.slice(max(self.at - 0.2, 0.0), min(self.at + 0.6, line.length))
        base = Polyline(apply_all(inverse(s.odom), piece))
        s0, e = base.project((0.0, 0.0), -0.3, 0.4)
        caps = {'turn': self.config.speed, 'curve': curve_cap(lim, base, s0, v_now)}
        caps['goal'] = stop_cap(lim, line.length - self.at)
        if held:
            caps['hold'] = 0.0
        state = min(caps, key=caps.get)
        v = ramp(lim, v_now, caps[state], dt)
        w = track(lim, base, v, circle(base, s0 + lim.preview_s * v, 0.06))
        info = {'turn_s': round(self.at, 3), 'offset': round(e, 3), 'src': 'turn',
                'caps': {k: round(x, 3) for k, x in caps.items()}}  # fmt: skip
        return *w, v, state, info

    def leave(self, s, lane: list[Point] | None) -> bool:
        """True once the exit lane is seen on the path, or the path is done."""
        cfg, base, s0 = self.config, self.line, self.at
        if s0 >= base.length - 0.05:
            return True
        side = 1.0 if cfg.turn == 'left' else -1.0
        turned = side * wrap(s.odom[2] - self.anchor[2])
        if turned < math.radians(cfg.handover_deg) or not lane or len(lane) < 4:
            return False
        _, off = base.project(lane[0], s0, base.length)
        (ax, ay), (bx, by) = lane[0], lane[3]
        exit_yaw = self.anchor[2] + side * math.pi / 2
        heading = abs(wrap(math.atan2(by - ay, bx - ax) - exit_yaw))
        return abs(off) <= cfg.agree_m and heading <= math.radians(cfg.agree_deg)
