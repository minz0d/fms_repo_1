"""Speed caps along the path: zone signs, curves, stop lines, vehicles ahead.

Each cap is the highest speed that respects one rule; the brain drives at the
lowest. Function 2 and 3 of the basic driving set live here (stop lines,
signals, speed signs) together with following a vehicle ahead.
"""

from __future__ import annotations

import math

from amode_drive.follow import approach_cap, curve_cap, stop_cap
from amode_drive.geometry import Polyline
from amode_drive.lidar import ahead_on_path
from amode_drive.mission import Mission
from amode_drive.signals import STALE_S, UNKNOWN, GateRule


class Speeds:
    def __init__(self, config) -> None:
        self.config = config  # BrainConfig
        self.rule = GateRule(config.gate_mode)
        self._gap: tuple[float, float] | None = None
        self.lead_v = math.inf
        self.slow_lead = False

    def caps(
        self, mission: Mission, s, d: float, map_path: Polyline, seen: bool, v: float,
        held: bool,
    ) -> tuple[dict[str, float], float]:  # fmt: skip
        """(caps by name, path distance to stop at or inf)."""
        lim, plan = self.config.limits, mission.plan
        caps = {'zone': min(plan.zone_limit(d), lim.v_max)}
        for x, v_then in plan.zone_changes(d, 1.0):
            sign = approach_cap(lim, x - 0.08, v_then)  # Slow before the sign.
            caps['sign'] = min(caps.get('sign', 9.0), sign)
        caps['curve'] = curve_cap(lim, plan.path, d, v)
        caps['goal'] = stop_cap(lim, mission.remaining)
        if not seen:
            caps['no_lane'] = caps['zone'] * self.config.lost_share
        if held:
            caps['hold'] = 0.0
        stop_d = math.inf
        fresh = s.t - s.heads_t <= STALE_S
        mode = self.config.gate_mode
        auto = 'signal' if fresh else 'stop_and_go'
        base = auto if mode == 'auto' else mode
        for g in plan.gates:
            # A yield line (no signal head) is always stop, look, then go.
            self.rule.mode = base if g.signal else 'stop_and_go'
            to_line = g.at - d
            if to_line < lim.half_length - 0.01 or to_line > 1.5:
                continue
            room = to_line - lim.half_length - lim.line_gap
            head = s.heads.get(g.signal or '', UNKNOWN) if fresh else UNKNOWN
            key = round(g.at + mission.replans * 1000, 2)
            bumper = to_line - lim.half_length
            if not self.rule.go(key, head, bumper, False, v, lim.hard_brake, s.t):
                caps['line'] = stop_cap(lim, room)
                stop_d = g.at - lim.half_length - lim.line_gap
                break
        gap = ahead_on_path(s.scan, map_path) if s.scan is not None else math.inf
        self._lead_speed(s.t, gap, v)
        lane = mission.dmap.graph.lanes[plan.lane_at(d)]
        lc = self.config.lane_change
        self.slow_lead = gap < 0.9 and self.lead_v < lc.slow_share * caps['zone']
        passable = lc.overtake and (lane.left or lane.right) and not plan.change_at(d)
        if math.isfinite(gap):
            keep = lim.pass_gap if self.slow_lead and passable else lim.follow_gap
            free = gap - lim.half_length - keep
            caps['vehicle'] = min(stop_cap(lim, free), max(free, 0.0) / 0.8)
        return caps, stop_d

    def _lead_speed(self, t: float, gap: float, v: float) -> None:
        """Speed of the vehicle ahead from how fast the gap changes."""
        last, self._gap = self._gap, (t, gap)
        if not math.isfinite(gap) or last is None or not math.isfinite(last[1]):
            self.lead_v = v if math.isfinite(gap) else math.inf
            return
        dt = t - last[0]
        if dt > 1e-3:
            raw = v + (gap - last[1]) / dt
            self.lead_v += 0.3 * (raw - self.lead_v)
