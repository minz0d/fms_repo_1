"""The driving brain: one step from sensor input to a velocity command.

Free of ROS and clocks; the caller passes time and sensor data. Frames: map
(shared map), odom (robot odometry) and base (robot, x forward). The lane
centre from the vision stack comes in odom, the scan in base.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from amode_map.route import NoRoute

from amode_drive.follow import Limits, ramp, stop_cap, track
from amode_drive.geometry import Point, Polyline, Pose, apply_all, inverse
from amode_drive.lanechange import LaneChangeConfig, LaneChanger
from amode_drive.localize import Localizer, LocalizerConfig
from amode_drive.mission import Mission, Stop
from amode_drive.plan import DriveMap
from amode_drive.speed import Speeds


@dataclass(slots=True)
class Sense:
    t: float
    odom: Pose
    lane: list[Point] | None = None  # Observed lane centre, odom frame.
    lane_t: float = -math.inf
    scan: list[Point] | None = None  # Base frame.
    heads: dict[str, str] = field(default_factory=dict)
    heads_t: float = -math.inf
    map_from_odom: Pose | None = None  # From AMCL, when used.
    stop: Point | None = None  # Near edge of a seen stop line, odom frame.
    stop_t: float = -math.inf
    edge: list[Point] | None = None  # Lane centre guessed from the edge line, odom.
    edge_t: float = -math.inf
    sign_v: float = math.inf  # Cap from the last speed sign seen (m/s).


@dataclass(slots=True)
class Command:
    v: float
    w: float
    state: str  # idle, drive, arrived, hold, or the limit that sets the speed
    source: str  # vision or map
    route_odom: list[Point]  # Approved route for the vision stack.
    estop: bool
    info: dict


@dataclass(slots=True)
class BrainConfig:
    limits: Limits = field(default_factory=Limits)
    localizer: LocalizerConfig = field(default_factory=LocalizerConfig)
    lane_change: LaneChangeConfig = field(default_factory=LaneChangeConfig)
    gate_mode: str = 'auto'  # signal, stop_and_go, or auto (signal while fresh)
    use_tf: bool = False
    vision_age_s: float = 0.4
    lost_share: float = 0.6  # Speed share while the lane is not seen.
    snap_after_s: float = 1.0


def _lead_in(pts: list[Point], bend: float) -> list[Point]:
    """Extend a lane seen ahead back past the robot, bending like the map."""
    (ax, ay), (bx, by) = pts[0], pts[min(3, len(pts) - 1)]
    yaw = math.atan2(by - ay, bx - ax)
    back, x, y, out = 0.15 + max(ax, 0.0), ax, ay, []
    for _ in range(round(back / 0.02)):
        yaw -= bend * 0.01
        x, y = x - 0.02 * math.cos(yaw), y - 0.02 * math.sin(yaw)
        yaw -= bend * 0.01
        out.append((x, y))
    return [*reversed(out), *pts]


STILL_M = 0.0005  # Less odometry travel than this per step: standing still.
RETARGET_BACK_M = 0.3  # A retargeted mission's path starts this far behind the robot.


class Brain:
    def __init__(self, dmap: DriveMap, config: BrainConfig | None = None) -> None:
        self.dmap = dmap
        self.config = config or BrainConfig()
        self.loc = Localizer(self.config.localizer)
        self.changer = LaneChanger(self.config.lane_change)
        self.speeds = Speeds(self.config)
        self.mission: Mission | None = None
        self.held = False
        self.v = 0.0
        self.t: float | None = None
        self.reject_since: float | None = None
        self._still_yaw: float | None = None
        self._last_odom: Pose | None = None
        self._again = False
        self.events: list[tuple[float, str]] = []

    def start(self, stops: list[Stop], odom: Pose, name: str = '') -> None:
        self.mission = Mission(self.dmap, stops, name)
        if not self.config.use_tf:
            self.loc.anchor(self.mission.start_pose, odom)
        self.speeds.rule.reset()
        self.events.append((self.t or 0.0, f'start {name}'))

    def retarget(self, stops: list[Stop], odom: Pose, name: str = '') -> bool:
        """A new mission while driving: keep the localizer.

        `start()` anchors the map to the first stop as if the robot stood
        exactly there. Standing still that is right (the robot waits at a kerb,
        aligned with its lane) and it also resets the heading, which the lane
        corrections do not hold against gyro drift. Done while driving (Main
        Control sends a new route, the agent re-sends a lost drive) it throws
        the belief off by the lateral offset and, in a bend, by the heading,
        and the filter does not recover; so a moving robot keeps its belief and
        only the mission changes. The caller decides by measured motion. False
        (nothing changed) when the belief is not near the first stop.
        """
        if not self.loc.ready:
            return False
        pose = self.loc.to_map(odom)
        graph = self.dmap.graph
        lane, s = stops[0]
        if math.dist(pose[:2], graph.lanes[lane].at(s)[:2]) > 0.15:
            return False
        # Plan from behind the robot: a path that begins at the robot has
        # nothing behind it, and in a bend the along-lane fit of the localizer
        # then drags the belief back to the path start every frame.
        back = RETARGET_BACK_M
        if s >= back:
            first = (lane, s - back)
        else:
            before = graph.predecessors.get(lane, ())
            prev = next((p for p in before if graph.lanes[p].length > back - s), None)
            first = (
                (prev, graph.lanes[prev].length - (back - s)) if prev else (lane, 0.0)
            )
        try:
            mission = Mission(self.dmap, [first, *stops[1:]], name)
        except (ValueError, NoRoute):
            return False
        self.mission = mission
        self.changer = LaneChanger(self.config.lane_change)
        self.speeds.rule.reset()
        self.mission.track(pose)
        self.events.append((self.t or 0.0, f'retarget {name}'))
        return True

    def hold(self, on: bool) -> None:
        self.held = on

    def _idle(self, state: str) -> Command:
        self.v = 0.0
        return Command(0.0, 0.0, state, 'map', [], self.held, {})

    def step(self, s: Sense) -> Command:
        dt = 0.05 if self.t is None else min(max(s.t - self.t, 0.0), 0.2)
        self.t = s.t
        cfg, lim, m = self.config, self.config.limits, self.mission
        if s.map_from_odom is not None and cfg.use_tf:
            self.loc.set_tf(s.map_from_odom)
        if m is None or not self.loc.ready:
            return self._idle('idle')
        # Standing still - between rides as well as at a line - the gyro still
        # drifts; cancel it before the next mission starts on a wrong heading.
        self._hold_heading(s.odom)
        self.loc.travelled(s.odom)
        if m.done:
            return self._idle('arrived')
        pose = self.loc.to_map(s.odom)
        d = m.track(pose)
        seen = s.lane is not None and s.t - s.lane_t <= cfg.vision_age_s
        vision_part = not m.plan.map_only(d, 0.15)  # Lines ahead are usable.
        trusted = False
        usable = self._usable(s.lane, d) if seen else []
        if len(usable) >= 3:
            trusted = self.loc.correct(usable, m.plan.path, d, pose)
            if trusted:
                self.reject_since = None
            elif self.reject_since is None:
                self.reject_since = s.t
            elif s.t - self.reject_since > cfg.snap_after_s:
                self._snap(s, d, pose)
            pose = self.loc.to_map(s.odom)
            d = m.track(pose)
        base_from_map = inverse(pose)
        ahead = m.plan.path.slice(max(d - 0.05, 0.0), d + 1.2)
        map_path = Polyline(apply_all(base_from_map, ahead))
        source = 'vision' if trusted and vision_part else 'map'
        if source == 'vision':
            seen_base = apply_all(inverse(s.odom), s.lane)
            follow = Polyline(_lead_in(seen_base, m.plan.path.bend(d + 0.1)))
        else:
            follow = map_path
        caps, stop_d = self.speeds.caps(
            m, s, d, map_path, seen or not vision_part, self.v, self.held
        )
        event = self.changer.step(m, pose, s.scan, s.t, self.speeds.slow_lead)
        if event:
            self.events.append((s.t, event))
            if not self._again:
                self._again = True
                try:
                    return self.step(s)  # The plan changed; drive the new one.
                finally:
                    self._again = False
        if self.changer.wait_at is not None:
            caps['gap'] = stop_cap(lim, self.changer.wait_at - d - 0.02)
        state = min(caps, key=caps.get)
        want = caps[state]
        self.v = ramp(lim, self.v, want, dt)
        bend = m.plan.path.bend(d + lim.preview_s * self.v)
        v, w = track(lim, follow, self.v, bend)
        end = min(stop_d, m.plan.length, d + 1.5)
        route = self.loc.to_odom(
            m.plan.path.slice(max(d - 0.1, 0.0), max(end, d + 0.05))
        )
        info = {'d': round(d, 3), 'lane': m.plan.lane_at(d), 'offset': m.offset}
        info['caps'] = {k: round(x, 3) for k, x in caps.items()}
        info['lane_error'] = round(self.loc.last_error, 4)
        return Command(v, w, 'drive' if want >= caps['zone'] else state, source,
                       route, self.held, info)  # fmt: skip

    def _hold_heading(self, odom: Pose) -> None:
        """Standing still the robot cannot turn: cancel gyro drift (ZUPT).

        Still means the wheels did not move since the last step, not that the
        brain commanded zero: a robot ordered to stop in a bend keeps turning
        while it brakes, and cancelling that turn as drift threw the heading
        off by a few degrees at every such stop.
        """
        last = self._last_odom
        self._last_odom = odom
        moving = last is None or math.dist(odom[:2], last[:2]) > STILL_M
        if moving or self._still_yaw is None:
            self._still_yaw = None if moving else odom[2]
            return
        drift = odom[2] - self._still_yaw
        if abs(drift) > 1e-6:
            pose = self.loc.to_map(odom)
            self.loc.rotate_about(pose[:2], -drift)
        self._still_yaw = odom[2]

    def _usable(self, lane: list[Point], d: float) -> list[Point]:
        """Lane points that lie where the planned lane has plain lines."""
        plan, out = self.mission.plan, []
        for p in lane:
            q = self.loc.to_map((p[0], p[1], 0.0))
            s, _ = plan.path.project(q[:2], d - 0.1, d + 0.5)
            if plan.map_only(s) or s > plan.length - 0.02:
                break
            out.append(p)
        return out

    def _snap(self, s: Sense, d: float, pose: Pose) -> None:
        """Trust the camera after a long disagreement: move the map fully."""
        keep = self.loc.config
        self.loc.config = LocalizerConfig(gain=1.0, yaw_gain=0.0, accept_m=0.15)
        self.loc.correct(self._usable(s.lane, d), self.mission.plan.path, d, pose)
        self.loc.config = keep
        self.reject_since = None
        self.events.append((s.t, 'snap'))
