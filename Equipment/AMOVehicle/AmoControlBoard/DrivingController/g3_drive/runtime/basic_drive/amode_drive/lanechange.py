"""When to change lane: planned changes need a free gap, a blocked lane is left.

Functions 4 and 5 of the basic driving set. The target lane is checked with
the LiDAR from behind to ahead of the robot, so a vehicle coming up from
behind in the other lane also blocks the change.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from amode_map.route import CHANGE_M

from amode_drive.geometry import Point, Polyline, Pose, apply_all, inverse
from amode_drive.lidar import lane_busy
from amode_drive.mission import Mission


@dataclass(slots=True)
class LaneChangeConfig:
    check_before_m: float = 0.12  # Gap check this far before a planned change.
    blocked_s: float = 1.0  # Behind a slow vehicle this long before overtaking.
    slow_share: float = 0.4  # "Slow" means slower than this share of the zone.
    gate_clear_m: float = 0.8  # No overtaking this close to a stop line.
    overtake: bool = True
    wait_s: float = 6.0  # Waiting this long for a gap, plan the change later.


LANE_WIDTH_M = 0.195


def _before(graph, lane_id: str) -> str | None:
    pre = [k for k, v in graph.lanes.items() if lane_id in v.successors]
    plain = [k for k in pre if graph.lanes[k].road not in ('junction', 'link')]
    return (plain or pre or [None])[0]


def _ahead(graph, lane_id: str) -> str:
    nxt = graph.lanes[lane_id].successors
    plain = [k for k in nxt if graph.lanes[k].road not in ('junction', 'link')]
    return (plain or list(nxt))[0]


class LaneChanger:
    def __init__(self, config: LaneChangeConfig | None = None) -> None:
        self.config = config or LaneChangeConfig()
        self.blocked_since: float | None = None
        self.wait_at: float | None = None  # Stop before a change that has no gap.
        self.waiting_since: float | None = None
        self.defers = 0
        self.overtakes = 0
        self.waited = 0.0  # Seconds behind the last overtaken vehicle.

    @staticmethod
    def side_lane(mission: Mission, pose: Pose, side: str) -> Polyline:
        """The lane beside the robot, from 0.6 m behind to 0.6 m ahead, base frame.

        Built from the robot's own lane and its neighbours along the lane graph,
        shifted one lane width sideways (paired lanes are parallel).
        """
        graph = mission.dmap.graph
        lane_id, s = mission.here(pose)
        pts = []
        for k in range(-12, 13):
            lid, at = lane_id, s + k * 0.05
            while at < 0 and _before(graph, lid):
                lid = _before(graph, lid)
                at += graph.lanes[lid].length
            while at > graph.lanes[lid].length and graph.lanes[lid].successors:
                at -= graph.lanes[lid].length
                lid = _ahead(graph, lid)
            x, y, yaw = graph.lanes[lid].at(at)
            w = LANE_WIDTH_M if side == 'left' else -LANE_WIDTH_M
            pts.append((x - w * math.sin(yaw), y + w * math.cos(yaw)))
        return Polyline(apply_all(inverse(pose), pts))

    def busy(self, mission: Mission, side: str, pose: Pose, scan) -> bool:
        if scan is None:
            return True  # No LiDAR, no lane change.
        return lane_busy(scan, self.side_lane(mission, pose, side))

    def step(
        self,
        mission: Mission,
        pose: Pose,
        scan: list[Point] | None,
        now: float,
        stuck: bool,
    ) -> str | None:
        """Re-plan if needed; returns 'defer' or 'overtake' when it did.

        Before a planned change without a gap, wait_at is where to stop.
        """
        plan, d = mission.plan, mission.d
        started = plan.change_at(d)
        if started and (self.wait_at is None or d > started.start + 0.01):
            self.blocked_since = None
            self.wait_at = None
            return None  # Already crossing: finish the change.
        nxt = plan.next_change(d)
        self.wait_at = None
        if nxt and nxt.start - d <= self.config.check_before_m:
            if self.busy(mission, nxt.side, pose, scan):
                self.wait_at = nxt.start  # Wait for a gap before the change.
                if self.waiting_since is None:
                    self.waiting_since, self.defers = now, self.defers + 1
                if now - self.waiting_since > self.config.wait_s:
                    self.waiting_since = None
                    if mission.reroute(pose, hold=True):
                        return 'defer'  # Change later or go round instead.
                return None
        self.waiting_since = None
        return self._overtake(mission, pose, scan, now, stuck)

    def _room(self, mission: Mission, pose: Pose) -> bool:
        d = mission.d
        if mission.plan.map_only(d, CHANGE_M + 0.1):
            return False
        gate = next((g for g in mission.plan.gates if g.at > d), None)
        return gate is None or gate.at - d > self.config.gate_clear_m

    def _overtake(self, mission, pose, scan, now, stuck) -> str | None:
        if not stuck:
            self.blocked_since = None
            return None
        if self.blocked_since is None:
            self.blocked_since = now
        if not self.config.overtake or now - self.blocked_since < self.config.blocked_s:
            return None
        if not self._room(mission, pose):
            return None
        lane = mission.dmap.graph.lanes[mission.plan.lane_at(mission.d)]
        for side, other in (('left', lane.left), ('right', lane.right)):
            if other is None or self.busy(mission, side, pose, scan):
                continue
            if mission.reroute(pose, side=side):
                self.waited = now - self.blocked_since
                self.blocked_since = None
                self.overtakes += 1
                return 'overtake'
        return None
