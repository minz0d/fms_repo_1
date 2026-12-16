"""The route a vehicle is driving, its progress and its re-planning.

A mission is a list of (lane id, distance) stops in the shared map frame. The
first stop is where the vehicle starts. Re-planning always starts from where
the vehicle is, so the path distance restarts near zero.
"""

from __future__ import annotations

from itertools import pairwise

from amode_map.route import NoRoute, Route, change_now, join, plan

from amode_drive.geometry import Pose, compose, inverse
from amode_drive.plan import PRE_M, DriveMap, DrivePlan

Stop = tuple[str, float]


class Mission:
    def __init__(self, dmap: DriveMap, stops: list[Stop], name: str = '') -> None:
        if len(stops) < 2:
            raise ValueError('a mission needs a start and at least one stop')
        self.dmap, self.name = dmap, name
        self.stops = list(stops)
        self.closed: frozenset[str] = frozenset()
        self.d = 0.0
        self.offset = 0.0  # Sideways distance from the path (left positive).
        self.replans = 0
        g = dmap.graph
        first = plan(g, self.stops[0], self.stops[1], change_at_start=False)
        rest = [plan(g, a, b) for a, b in pairwise(self.stops[1:])]
        self._use(join(g, [first, *rest]), self.stops[1:])  # No change at the start.

    @property
    def start_pose(self) -> Pose:
        lane, s = self.stops[0]
        return self.dmap.graph.lanes[lane].at(s)

    def _use(self, route: Route, ahead: list[Stop]) -> None:
        self.plan = DrivePlan(self.dmap, route)
        self.ahead, self.ahead_d = [], []
        lo = 0.0
        for lane, s in ahead:
            p = self.dmap.graph.lanes[lane].at(s)[:2]
            lo, _ = self.plan.path.project(p, lo)
            self.ahead.append((lane, s))
            self.ahead_d.append(lo)
        self.d = 0.0

    @property
    def done(self) -> bool:
        return self.d >= self.plan.length - 0.01

    @property
    def remaining(self) -> float:
        return max(self.plan.length - self.d, 0.0)

    def track(self, pose: Pose) -> float:
        """Update and return the distance along the path of a map pose."""
        path = self.plan.path
        s, off = path.project(pose[:2], self.d - 0.05, self.d + 0.35)
        if s >= path.length - 0.02:  # Past the end counts as arrived.
            end = compose(inverse(path.at(path.length)), pose)
            s = path.length + max(end[0], -0.02)
        self.d, self.offset = max(s, 0.0), off
        return self.d

    def here(self, pose: Pose) -> Stop:
        lane = self.plan.lane_at(self.d)
        return lane, self.dmap.graph.lanes[lane].project(pose[:2])[0]

    def stops_left(self) -> list[Stop]:
        return [s for s, d in zip(self.ahead, self.ahead_d, strict=True) if d > self.d]

    def reroute(self, pose: Pose, side: str | None = None, hold: bool = False) -> bool:
        """Plan again from the pose: change lane now, or keep the lane for now.

        Returns False (and keeps the current plan) when no such route exists.
        """
        if self.plan.change_at(self.d):
            return False  # Never re-plan halfway across.
        here = self.here(pose)
        left = self.stops_left()
        if not left:
            return False
        graph = self.dmap.graph
        try:
            if side:
                first = self._change(here, side, left[0])
            else:
                first = plan(
                    graph, here, left[0], self.closed, change_at_start=not hold
                )
            rest = [plan(graph, a, b, self.closed) for a, b in pairwise(left)]
            route = join(graph, [first, *rest])
        except NoRoute:
            return False
        self.replans += 1
        self._use(route, left)
        self.track(pose)
        return True

    def _change(self, here: Stop, side: str, goal: Stop) -> Route:
        """Change lane now, or where the next lanelet starts if this one ends."""
        graph = self.dmap.graph
        ahead = (here[0], here[1] + PRE_M)  # The drift starts at the robot.
        try:
            reach = plan(graph, here, ahead, self.closed, change_at_start=False)
            return join(
                graph, [reach, change_now(graph, ahead, side, goal, self.closed)]
            )
        except NoRoute:
            lane = graph.lanes[here[0]]
            nxt = self.plan.lane_at(self.d + lane.length - here[1] + 0.02)
            if nxt not in lane.successors or lane.length - here[1] > 0.15:
                raise
            reach = plan(graph, here, (nxt, 0.0), self.closed, change_at_start=False)
            return join(graph, [reach, change_now(graph, (nxt, 0.0), side, goal)])

    def close(self, lanes: frozenset[str], pose: Pose) -> bool:
        """Avoid closed lanes from here on (Main Control road closures)."""
        old = self.closed
        self.closed = lanes
        if self.reroute(pose):
            return True
        self.closed = old
        return False
