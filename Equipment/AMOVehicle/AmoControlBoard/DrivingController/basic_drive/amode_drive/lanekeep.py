"""Lane keeping by vision alone: drive along the lane the camera sees.

No map: any taped or painted road (basic function 1 on a real track), with
the brain's steering and the curvature of the seen lane. The low camera sees
from 0.2 m ahead, so recent sightings are kept in odom to reach the robot.
Stops after `distance` metres. A short dropout is bridged on memory (0.1 m);
a longer one stops the robot until the lane is steady again. In tight corners
(slower, aimed a little inside) and where the vision stack loses the lane,
the road's edge line leads: it stays in view, and the lane width is fixed.
At a seen stop line the run ends, or the signal decides and a turn crosses
the junction (amode_drive.junction) before lane keeping takes the exit lane.
The LiDAR keeps the gap to a vehicle ahead; planned lane changes and
overtaking cross to the next lane on a path laid from the seen lane
(amode_drive.shift).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field, replace

from amode_drive import geometry
from amode_drive.brain import Command, Sense
from amode_drive.curves import circle, curve_cap, seen_path
from amode_drive.follow import Limits, ramp, stop_cap, track
from amode_drive.geometry import Point, Polyline, Pose, apply, apply_all, inverse
from amode_drive.junction import Junction, JunctionConfig
from amode_drive.lanechoice import LaneChoice
from amode_drive.shift import ShiftConfig, Shifter


@dataclass(slots=True)
class KeepConfig:
    limits: Limits = field(default_factory=Limits)
    vision_age_s: float = 0.4
    lost_s: float = 4.0  # Lane unseen this long: stop.
    blind_m: float = 0.1  # Or driven this far on the remembered path.
    lost_share: float = 0.6  # Speed share while the lane is unseen.
    memory_s: float = 4.0  # Sightings kept to fill the gap below the camera.
    behind_m: float = 0.15  # Path kept behind the robot.
    stop_at_line: bool = False  # Stop at the first stop line seen, then end.
    line_reach: float = 0.65  # Seen stop lines further than this are ignored.
    line_wait_s: float = 1.0  # Standing at the line before the run ends.
    resume_frames: int = 3  # After a stop, a lane steady over this many frames ...
    resume_jump: float = 0.03  # ... moving less than this between them (m).
    tight_bend: float = 3.0  # 1/m: a tight corner (radius 0.33 m or less) ...
    tight_speed: float = 0.06  # ... is driven this slowly, to keep the lines in view.
    corner_in_m: float = 0.025  # ... aiming this far inside (on the board it ran wide).


class LaneKeeper:
    uses_seen_lane = True  # The ROS node feeds it the seen centreline.

    def __init__(
        self, distance: float, config: KeepConfig | None = None,
        junction: JunctionConfig | None = None, shift: ShiftConfig | None = None,
        changes: tuple[tuple[float, str], ...] = (),
    ) -> None:  # fmt: skip
        self.distance = distance
        self.config = config or KeepConfig()
        self.mission = None  # No map mission; the simulator may set one.
        self.held = False
        self.v = 0.0
        self.t: float | None = None
        self.travelled = 0.0
        self.last: Pose | None = None
        self.seen_t = -math.inf
        self.seen_d = 0.0  # Distance travelled at the newest sighting.
        self.memory: deque[tuple[float, Point]] = deque()
        self.junction = Junction(junction or JunctionConfig())  # Stop line, turn.
        self.bend_seen = 0.0  # Curvature of the lane last followed.
        self.waiting = False  # Stopped for a lost lane; resume on a steady one.
        self.steady, self.prev_y = 0, None
        self.at_line_t: float | None = None
        self.events: list[tuple[float, str]] = []
        self.choice, self.source = LaneChoice(), 'none'
        self.changes = tuple(changes)  # (after metres, side) of planned changes
        self.shift = Shifter(shift or ShiftConfig())
        self.changed_at = -math.inf  # Distance travelled when a change ended.

    def start(self, stops, odom: Pose, name: str = 'LK') -> None:
        self.travelled, self.last, self.v = 0.0, odom, 0.0
        self.memory.clear()
        self.at_line_t = None
        self.junction.reset()
        self.bend_seen, self.waiting, self.steady, self.prev_y = 0.0, False, 0, None
        self.choice.reset()
        self.shift.reset(self.changes)
        self.events.append((self.t or 0.0, f'start {name}'))

    def hold(self, on: bool) -> None:
        self.held = on

    def request_change(self, side: str) -> None:
        """Change to the lane on `side` as soon as it is free (a command)."""
        self.shift.request(side, self.travelled)

    def _handover(self, s: Sense, lane, lane_t) -> None:
        """Lane keeping takes over a new lane: forget the old one."""
        self.bend_seen = 0.0
        self.memory.clear()
        self.choice.reset()
        self._remember(replace(s, lane=lane, lane_t=lane_t))

    def _change(self, s: Sense, dt: float) -> Command:
        """Crossing to the next lane, until that lane is seen on the path."""
        sh, lim = self.shift, self.config.limits
        lane, lane_t, _ = self.choice.pick(s.t, s.lane, s.lane_t, s.edge, s.edge_t)
        fresh = lane is not None and s.t - lane_t <= self.config.vision_age_s
        if sh.leave(s, lane if fresh else None):
            sh.done()
            self.changed_at = self.travelled
            self._handover(s, lane, lane_t)
            self.events.append((s.t, 'in lane'))
            return self.step(s)
        v, w, self.v, state, info = sh.drive(s, lim, self.v, dt, self.held)
        info['d'] = round(self.travelled, 3)
        return Command(v, w, state, 'vision', sh.path, self.held, info)

    def _idle(self, state: str) -> Command:
        self.v = 0.0
        return Command(0.0, 0.0, state, 'vision', [], self.held, {})

    def _remember(self, s: Sense) -> None:
        cfg = self.config
        fresh = s.lane is not None and s.t - s.lane_t <= cfg.vision_age_s
        if fresh and len(s.lane) >= 3 and s.lane_t > self.seen_t:
            self.seen_t, self.seen_d = s.lane_t, self.travelled
            y = apply(inverse(s.odom), s.lane[0])[1]  # Where the new lane starts.
            near = self.prev_y is not None and abs(y - self.prev_y) < cfg.resume_jump
            self.steady, self.prev_y = (self.steady + 1 if near else 1), y
            self.memory.extend((s.lane_t, p) for p in s.lane)
        while self.memory and s.t - self.memory[0][0] > cfg.memory_s:
            self.memory.popleft()

    def _cross(self, s: Sense, dt: float) -> Command:
        """Inside the junction: the turn path, until the exit lane is seen."""
        j, lim = self.junction, self.config.limits
        lane, lane_t, _ = self.choice.pick(s.t, s.lane, s.lane_t, s.edge, s.edge_t)
        fresh = lane is not None and s.t - lane_t <= self.config.vision_age_s
        if j.leave(s, lane if fresh else None):
            j.path, j.line = None, None
            self.distance = self.travelled + j.config.exit_m
            self._handover(s, lane, lane_t)
            self.events.append((s.t, 'exit'))
        if j.path is None:
            return self.step(s)  # Lane keeping in the exit lane from now on.
        v, w, self.v, state, info = j.drive(s, lim, self.v, dt, self.held)
        info['d'] = round(self.travelled, 3)
        return Command(v, w, state, 'vision', j.path, self.held, info)

    def step(self, s: Sense) -> Command:
        dt = 0.05 if self.t is None else min(max(s.t - self.t, 0.0), 0.2)
        self.t = s.t
        cfg, lim = self.config, self.config.limits
        if self.last is None:
            return self._idle('idle')
        step = math.dist(s.odom[:2], self.last[:2])
        if self.v <= 0.001:  # Standing: odometry drift is not distance driven.
            self.last = s.odom
        elif step >= 0.01:  # Moving: count it, in steps above the jitter.
            self.travelled, self.last = self.travelled + step, s.odom
        left = self.distance - self.travelled
        if left <= 0.005:
            return self._idle('arrived')
        j = self.junction
        if j.path is not None:
            return self._cross(s, dt)
        if self.shift.path is not None:
            return self._change(s, dt)
        tight = abs(self.bend_seen) >= cfg.tight_bend
        lane, lane_t, self.source = self.choice.pick(
            s.t, s.lane, s.lane_t, s.edge, s.edge_t, tight
        )
        self._remember(replace(s, lane=lane, lane_t=lane_t))
        room = j.room(s, cfg.line_reach, lim) if cfg.stop_at_line else None
        go = room is not None and j.go(s, room, self.v, lim)
        if go and room <= 0.004:
            self.events.append((s.t, f'enter {j.config.turn}'))
            j.begin(s.odom)
            return self._cross(s, dt)
        if room is not None and room <= 0.004 and self.v <= 2 * lim.creep:
            self.at_line_t = self.at_line_t or s.t  # At the line: wait, then end.
            if not j.config.turn and s.t - self.at_line_t >= cfg.line_wait_s:
                return self._idle('arrived')
            self.v = 0.0
            return Command(0.0, 0.0, 'line', 'vision', [], self.held, {})
        pts = seen_path(self.memory, self.seen_t, s.odom, self.config.behind_m)
        lost = s.t - self.seen_t
        blind = self.travelled - self.seen_d  # Driven on memory alone.
        if len(pts) < 3 or lost > cfg.lost_s or blind > cfg.blind_m:
            if not self.waiting:  # Count steady frames from here on.
                self.steady, self.prev_y = 0, None
            self.waiting, self.v = True, 0.0
        if self.waiting and (
            lost > cfg.vision_age_s / 2 or self.steady < cfg.resume_frames
        ):
            return Command(0.0, 0.0, 'no_lane', 'vision', [], self.held, {})
        self.waiting = False
        if tight:
            pts = geometry.offset(pts, math.copysign(cfg.corner_in_m, self.bend_seen))
        path = Polyline(pts)
        j.keep(s.odom, path, room)
        why = self.shift.decide(s, path, j.anchor, self.travelled, self.bend_seen, room)
        if why:
            self.events.append((s.t, why))
            return self._change(s, dt)
        s0, e = path.project((0.0, 0.0), -0.3, 0.4)
        caps = {
            'cruise': lim.v_max,
            'curve': curve_cap(lim, path, s0, self.v),
            'goal': stop_cap(lim, left),
        }
        if lost > cfg.vision_age_s / 2:
            caps['no_lane'] = lim.v_max * cfg.lost_share
        caps['tight'] = cfg.tight_speed if tight else lim.v_max
        if s.sign_v < lim.v_max:
            caps['sign'] = s.sign_v
        caps.update(self.shift.caps(s, path, self.v, lim, room is None, self.bend_seen))
        if self.held:
            caps['hold'] = 0.0
        if room is not None:
            caps['line'] = j.config.speed if go else stop_cap(lim, room)
        state = min(caps, key=caps.get)
        self.v = ramp(lim, self.v, caps[state], dt)
        bend = circle(path, s0 + lim.preview_s * self.v, 0.06)
        v, w = track(lim, path, self.v, bend)
        self.bend_seen += 0.3 * (bend - self.bend_seen)  # A curve, not one frame.
        route = apply_all(s.odom, pts)
        info = {'d': round(self.travelled, 3), 'left': round(left, 3),
                'offset': round(e, 3), 'bend': round(bend, 2), 'src': self.source,
                'caps': {k: round(x, 3) for k, x in caps.items()}}  # fmt: skip
        return Command(v, w, state, 'vision', route, self.held, info)
