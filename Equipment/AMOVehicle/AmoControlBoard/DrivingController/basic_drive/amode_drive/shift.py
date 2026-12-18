"""Lane change and overtaking without a map (basic functions 4 and 5, vision mode).

The camera sees only the robot's own lane, so the lane beside it is that lane
moved one lane width sideways (lanes on the board are parallel). A change is a
path laid in odom from the seen lane: on for `lead_m`, across over `length_m`
with a smooth step, then on in the new lane. Once across, a seen lane that lies
on the path hands back to lane keeping. The LiDAR keeps the gap to a vehicle
ahead in the lane, checks the other lane from behind to ahead of the robot
before any change, and finds a slow or parked vehicle worth overtaking.

Which side has a lane is not visible to the robot: a planned change names its
side; overtaking uses `room`, the lanes beside the robot's lane (left, right).
Units: metres, seconds; base frame points unless named odom.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace

from amode_drive.curves import circle, curve_cap
from amode_drive.follow import Limits, ramp, stop_cap, track
from amode_drive.geometry import Point, Polyline, Pose, apply, apply_all, inverse, wrap
from amode_drive.lidar import ahead_on_path

LANE_WIDTH_M = 0.195


@dataclass(slots=True)
class ShiftConfig:
    width_m: float = LANE_WIDTH_M
    lead_m: float = 0.03  # Straight on before the change starts.
    length_m: float = 0.45  # Along the lane, from the old lane to the new one.
    tail_m: float = 0.5  # Path kept in the new lane after the change.
    speed: float = 0.08
    straight_bend: float = 1.2  # 1/m: change only where the lane is this straight.
    agree_m: float = 0.04  # A seen lane this close to the path ...
    agree_deg: float = 15.0  # ... and this close to its heading takes over.
    reach_m: float = 0.6  # LiDAR looks this far along the lane (walls beyond).
    slow_v: float = 0.025  # A vehicle slower than this ahead is worth passing.
    blocked_s: float = 1.0  # Behind it this long before overtaking.
    pass_gap_m: float = 0.36  # Bumper gap kept to it: room to swing out.
    corridor_m: float = 0.065  # Half width kept clear along a change path.
    pass_length_m: float = 0.40  # Shorter change round a vehicle ahead.
    lost_s: float = 0.5  # A vehicle ahead missing from fewer scans than this stays.
    room: tuple[int, int] = (0, 0)  # Lanes beside the start lane (left, right).


def _smooth(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10 - 15 * u + 6 * u * u)


def extend(pts: list[Point], back: float, ahead: float) -> Polyline:
    """The seen lane with straight ends added, `back` behind the robot and
    `ahead` in front of it (the camera sees only about 0.35 m ahead)."""
    line = Polyline(pts)
    s0, _ = line.project((0.0, 0.0), -0.3, 0.4)
    chord = min(0.3, line.length)  # Directions over 0.3 m: 2 cm steps are noisy.
    a, b = line.points[0], line.at(chord)[:2]
    c, d = line.at(line.length - chord)[:2], line.points[-1]
    back_yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    ahead_yaw = math.atan2(d[1] - c[1], d[0] - c[0])
    pre = [(a[0] - k * math.cos(back_yaw), a[1] - k * math.sin(back_yaw))
           for k in _steps(max(back - s0, 0.0))][::-1]  # fmt: skip
    post = [(d[0] + k * math.cos(ahead_yaw), d[1] + k * math.sin(ahead_yaw))
            for k in _steps(ahead - (line.length - s0))]  # fmt: skip
    return Polyline([*pre, *line.points, *post])


def _steps(span: float) -> list[float]:
    n = math.ceil(span / 0.05) if span > 0 else 0
    return [span * k / n for k in range(1, n + 1)]


def side_lane(lane: Polyline, side: str, width: float = LANE_WIDTH_M) -> Polyline:
    w = width if side == 'left' else -width
    pts = []
    for p in lane.points:
        s, _ = lane.project(p)
        (ax, ay, _), (bx, by, _) = lane.at(s - 0.05), lane.at(s + 0.05)
        yaw = math.atan2(by - ay, bx - ax)
        pts.append((p[0] - w * math.sin(yaw), p[1] + w * math.cos(yaw)))
    return Polyline(pts)


def change_path(anchor: Pose, odom: Pose, side: str, cfg: ShiftConfig) -> list[Point]:
    """Odom path across to the next lane. Changes happen on straights, so the
    lane runs straight on from the anchor: the lane centre under the robot
    with its heading smoothed over frames (as for junction turns, a single
    frame's 2 cm steps are too noisy for a 1 m path)."""
    x0 = apply(inverse(anchor), odom[:2])[0]
    sign = 1.0 if side == 'left' else -1.0
    start = x0 + cfg.lead_m
    end = start + cfg.length_m + cfg.tail_m
    local, x = [], x0 - 0.1
    while x <= end + 1e-9:
        local.append((x, sign * cfg.width_m * _smooth((x - start) / cfg.length_m)))
        x += 0.02
    return apply_all(anchor, local)


@dataclass(slots=True)
class Lead:
    """Speed of the vehicle ahead from how fast the gap changes over `window_s`
    (LiDAR noise over one 0.05 s step would read as 0.1 m/s)."""

    window_s: float = 0.6
    v: float = math.inf
    seen: deque = field(default_factory=deque)  # (t, gap, own distance)
    own: float = 0.0
    t: float | None = None

    def update(self, t: float, gap: float, v_own: float) -> float:
        if self.t is not None:
            self.own += v_own * max(t - self.t, 0.0)
        self.t = t
        if not math.isfinite(gap):
            if self.seen and t - self.seen[-1][0] < 0.5:
                return self.v  # Missing from a few scans: still there.
            self.seen.clear()
            self.v = math.inf
            return self.v
        self.seen.append((t, gap, self.own))
        while len(self.seen) > 2 and t - self.seen[1][0] >= self.window_s:
            self.seen.popleft()
        t0, g0, d0 = self.seen[0]
        if t - t0 < self.window_s / 2:
            self.v = v_own if not math.isfinite(self.v) else self.v
            return self.v
        raw = ((gap - g0) + (self.own - d0)) / (t - t0)
        self.v = raw if not math.isfinite(self.v) else self.v + 0.5 * (raw - self.v)
        return self.v


@dataclass(slots=True)
class Shifter:
    config: ShiftConfig = field(default_factory=ShiftConfig)
    planned: list[tuple[float, str]] = field(default_factory=list)  # (at m, side)
    room: list[int] = field(default_factory=lambda: [0, 0])
    lead: Lead = field(default_factory=Lead)
    blocked_since: float | None = None
    side: str = ''
    path: list[Point] | None = None  # Odom, while changing.
    line: Polyline | None = None
    at: float = 0.0
    across_at: float = 0.0  # Distance along the path where the change ends.
    waits: int = 0  # Times a change waited for the other lane to clear.
    _waiting: bool = False

    def reset(self, planned=()) -> None:
        self.planned = sorted(planned)
        self.room = list(self.config.room)
        self.lead, self.blocked_since, self.path, self.line = Lead(), None, None, None
        self.waits, self._waiting = 0, False

    def request(self, side: str, at: float = 0.0) -> None:
        self.planned = sorted([*self.planned, (at, side)])

    def caps(
        self, s, lane: Polyline, v: float, lim: Limits, slow_ok: bool, bend: float = 0.0
    ) -> dict:
        """Speed cap behind a vehicle in the lane; a slow one is followed
        further back when it may be overtaken. In a bend only the seen lane is
        searched: straight on past it would run into the walls of the corner."""
        if s.scan is None:
            return {}
        straight = abs(bend) <= self.config.straight_bend
        ext = extend(lane.points, 0.0, self.config.reach_m + 0.1) if straight else lane
        gap = ahead_on_path(s.scan, ext, self.config.reach_m)
        lead_v = self.lead.update(s.t, gap, v)
        if not math.isfinite(gap) and self.lead.seen:  # Missed by a scan or two.
            t0, g0, d0 = self.lead.seen[-1]
            gap = g0 - (self.lead.own - d0) + max(lead_v, 0.0) * (s.t - t0)
        limit = self.config.slow_v * (2.0 if self.blocked_since else 1.0)  # Hysteresis.
        if math.isfinite(gap) and lead_v < limit and slow_ok:
            self.blocked_since = self.blocked_since or s.t
        else:
            self.blocked_since = None
        if not math.isfinite(gap):
            return {}
        may_pass = slow_ok and any(self.room) and lead_v < 0.5 * lim.v_max
        far = self.blocked_since or may_pass  # Keep room to swing out.
        keep = self.config.pass_gap_m if far else lim.follow_gap
        free = gap - lim.half_length - keep
        return {'vehicle': min(stop_cap(lim, free), max(free, 0.0) / 0.8)}

    def free(self, s, lane: Polyline, side: str, back=0.5, front=0.35) -> bool:
        """Nothing beside the robot on `side`, from `back` behind to `front`
        ahead: hits further than a body half width off the own lane, up to
        one and a half lanes away (the near side of a car there is what the
        LiDAR sees)."""
        if s.scan is None:
            return False  # No LiDAR, no lane change.
        own = extend(lane.points, back + 0.2, front + 0.2)
        s0, _ = own.project((0.0, 0.0), 0.0, own.length)
        sign, w = (1.0 if side == 'left' else -1.0), self.config.width_m
        for p in s.scan:
            if math.hypot(*p) > max(back, front) + 0.4:
                continue
            at, off = own.project(p, s0 - back - 0.1, s0 + front + 0.1)
            if s0 - back <= at <= s0 + front and 0.06 <= sign * off <= 1.5 * w:
                return False
        return True

    def decide(
        self, s, lane: Polyline, anchor, travelled: float, bend: float, line_room
    ):
        """'change' or 'overtake' when a change starts now, else None."""
        cfg = self.config
        if abs(bend) > cfg.straight_bend or line_room is not None:
            return None
        want, why = None, ''
        if self.planned and travelled >= self.planned[0][0]:
            want, why = self.planned[0][1], 'change'
        elif (
            self.blocked_since is not None and s.t - self.blocked_since >= cfg.blocked_s
        ):
            sides = [x for x, n in zip(('left', 'right'), self.room, strict=True) if n]
            want = next((x for x in sides if self.free(s, lane, x)), None)
            why = 'overtake'
        if want is None:
            return None
        if not self.free(s, lane, want):
            self.waits += not self._waiting
            self._waiting = True
            return None
        if why == 'change':
            self.planned.pop(0)
        self._waiting, self.blocked_since = False, None
        self.begin(s.odom, anchor or s.odom, want, why == 'overtake')
        return why

    def begin(self, odom: Pose, anchor: Pose, side: str, around=False) -> None:
        cfg = self.config
        if around:
            cfg = replace(cfg, length_m=cfg.pass_length_m)
        self.side, self.path = side, change_path(anchor, odom, side, cfg)
        self.line = Polyline(self.path)
        self.at = self.line.project(odom[:2], 0.0, 0.3)[0]
        self.across_at = self.at + cfg.lead_m + cfg.length_m
        k = 0 if side == 'left' else 1
        self.room[k], self.room[1 - k] = max(self.room[k] - 1, 0), self.room[1 - k] + 1

    def drive(self, s, lim: Limits, v_now: float, dt: float, held: bool):
        """(v, yaw rate, ramped speed, state, info) along the change."""
        line = self.line
        self.at = line.project(s.odom[:2], self.at - 0.1, self.at + 0.3)[0]
        piece = line.slice(max(self.at - 0.2, 0.0), min(self.at + 0.6, line.length))
        base = Polyline(apply_all(inverse(s.odom), piece))
        s0, e = base.project((0.0, 0.0), -0.3, 0.4)
        caps = {'shift': self.config.speed, 'curve': curve_cap(lim, base, s0, v_now)}
        caps['goal'] = stop_cap(lim, line.length - self.at)
        if s.scan is not None:  # A vehicle in the way along the change path.
            gap = ahead_on_path(
                s.scan, base, self.config.reach_m, self.config.corridor_m
            )
            if math.isfinite(gap):
                caps['vehicle'] = stop_cap(lim, gap - lim.half_length - lim.follow_gap)
        if held:
            caps['hold'] = 0.0
        state = min(caps, key=caps.get)
        v = ramp(lim, v_now, caps[state], dt)
        w = track(lim, base, v, circle(base, s0 + lim.preview_s * v, 0.06))
        info = {'shift_s': round(self.at, 3), 'offset': round(e, 3), 'src': 'shift',
                'side': self.side, 'caps': {k: round(x, 3) for k, x in caps.items()}}  # fmt: skip
        return *w, v, state, info

    def leave(self, s, lane: list[Point] | None) -> bool:
        """True once across and the new lane is seen on the path, or at its end."""
        cfg, line = self.config, self.line
        if self.at >= line.length - 0.05:
            return True
        if self.at < self.across_at + 0.05 or not lane or len(lane) < 4:
            return False
        _, off = line.project(lane[0], self.at, line.length)
        (ax, ay), (bx, by) = lane[0], lane[3]
        s_l, _ = line.project(lane[0], self.at, line.length)
        heading = abs(wrap(math.atan2(by - ay, bx - ax) - line.at(s_l)[2]))
        return abs(off) <= cfg.agree_m and heading <= math.radians(cfg.agree_deg)

    def done(self) -> None:
        self.path, self.line = None, None
