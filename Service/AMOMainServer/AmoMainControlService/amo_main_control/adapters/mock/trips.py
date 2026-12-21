"""Trips on the shared F-17 lane graph for the simulation (simulated only).

A trip is the path a mock car drives: a short straight piece from where it is
onto the lane graph (when it starts off a lane, e.g. in a depot bay), the
shortest lane route, and a short piece to a place that is off the graph.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from amode_map.export import to_dict
from amode_map.graph import RoadGraph
from amode_map.route import NoRoute, Route, crossings, plan, plan_via, waypoints

from amo_main_control.application.ports import RoutePlan

ON_LANE_M = 0.05  # Closer than this to a lane counts as being on it (planning).
STANDS_ON_M = 0.12  # For occupancy: a vehicle off centre still holds its lane.

Point = tuple[float, float]


@dataclass(slots=True)
class Trip:
    target: str
    points: list[Point]
    cum: list[float]
    lanes: list[str | None]  # Lane of each segment; None off the lane graph.
    stops: list[tuple[float, str]] = field(default_factory=list)  # (m, head id)
    travelled: float = 0.0

    @property
    def length(self) -> float:
        return self.cum[-1]


def load_graph() -> RoadGraph:
    return RoadGraph(to_dict())


def place_points(graph: RoadGraph) -> dict[str, Point]:
    return {key: point for key, (point, _) in graph.places.items()}


Stop = tuple[str, float]


def join_point(
    graph: RoadGraph, pose: tuple[float, float, float | None]
) -> tuple[str, float, float]:
    """Where a pose joins the lane graph: (lane id, distance along, distance from)."""
    x, y, yaw = pose
    lane, s, d = graph.locate((x, y), heading=yaw)
    if d > ON_LANE_M:
        off_graph = [
            k for k, v in graph.lanes.items() if v.road not in ('junction', 'link')
        ]
        lane, s, d = graph.locate((x, y), off_graph)
    return lane, s, d


def stops_ahead(graph: RoadGraph, here: Stop, stops: list[Stop]) -> list[Stop]:
    """The stops of a route still ahead of `here`: from the one after its lane.

    A vehicle that is not on any lane of the route keeps all of them.
    """
    lanes = [lane for lane, _ in stops]
    if here[0] not in lanes:
        return list(stops)
    i = lanes.index(here[0])
    if stops[i][1] > here[1] + 1e-6:
        return list(stops[i:])
    return list(stops[i + 1 :])


def plan_route(
    graph: RoadGraph,
    pose: tuple[float, float, float | None],
    target: str,
    closed: frozenset[str] = frozenset(),
    via: list[Stop] | None = None,
) -> tuple[Route, Stop]:
    """The lane route from a pose to a place, through `via` stops if given."""
    lane, s, _ = join_point(graph, pose)
    here = (lane, s)
    goal = graph.access(target)
    ahead = stops_ahead(graph, here, via) if via else []
    if ahead and (ahead[-1][0] != goal[0] or abs(ahead[-1][1] - goal[1]) > 1e-3):
        ahead.append(goal)
    if ahead:
        route = plan_via(graph, [here, *ahead], closed)
    else:
        route = plan(graph, here, goal, closed)
    return route, here


def plan_trip(
    graph: RoadGraph,
    pose: tuple[float, float, float | None],
    target: str,
    closed: frozenset[str] = frozenset(),
    via: list[Stop] | None = None,
) -> Trip:
    x, y, _ = pose
    route, _ = plan_route(graph, pose, target, closed, via)
    points, lanes = [(x, y)], []
    for p, seg_lane in zip(route.points, [None, *route.lanes], strict=True):
        if math.dist(points[-1], p) > 1e-6:
            points.append(p)
            lanes.append(seg_lane)
    goal, _ = graph.places[target]
    if math.dist(points[-1], goal) > 1e-6:
        points.append(goal)
        lanes.append(None)
    if len(points) == 1:
        points.append(points[0])
        lanes.append(None)
    cum = [0.0]
    for a, b in zip(points, points[1:], strict=False):
        cum.append(cum[-1] + math.dist(a, b))
    lead = cum[1] if lanes and lanes[0] is None else 0.0
    heads = {line.id: line.signal for line in graph.stop_lines}
    stops = [(lead + at, heads[line]) for at, line in crossings(route, graph)]
    return Trip(target, points, cum, lanes, [(m, h) for m, h in stops if h])


def where(trip: Trip) -> tuple[float, float, float, str | None]:
    """(x, y, heading, lane) at the trip's travelled distance."""
    d = min(max(trip.travelled, 0.0), trip.length)
    i = 0
    while i < len(trip.cum) - 2 and trip.cum[i + 1] < d:
        i += 1
    (ax, ay), (bx, by) = trip.points[i], trip.points[i + 1]
    t = (d - trip.cum[i]) / ((trip.cum[i + 1] - trip.cum[i]) or 1.0)
    yaw = math.atan2(by - ay, bx - ax) if (ax, ay) != (bx, by) else 0.0
    return ax + (bx - ax) * t, ay + (by - ay) * t, yaw, trip.lanes[i]


class LaneRoutes:
    """Routes on the lane graph: dispatch ETAs, delivered routes, occupancy."""

    def __init__(
        self, graph: RoadGraph, speed_mps: float, avoid: frozenset[str] = frozenset()
    ) -> None:
        if speed_mps <= 0:
            raise ValueError('speed_mps must be positive')
        self.graph, self.speed = graph, speed_mps
        # Lanes no route uses (AMO_AVOID_ROADS): a stop on them is unreachable.
        self.avoid = frozenset(avoid)

    def from_pose(self, x_m: float, y_m: float, place_key: str) -> float | None:
        if place_key not in self.graph.places:
            return None
        try:
            return (
                plan_trip(self.graph, (x_m, y_m, None), place_key, self.avoid).length
                / self.speed
            )
        except (NoRoute, ValueError, LookupError):
            return None

    def between(self, from_key: str, to_key: str) -> float | None:
        start = self.graph.places.get(from_key)
        if start is None:
            return None
        return self.from_pose(start[0][0], start[0][1], to_key)

    def plan(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float | None,
        place_key: str,
        closed: frozenset[str] = frozenset(),
    ) -> RoutePlan | None:
        if place_key not in self.graph.places:
            return None
        try:
            route, _ = plan_route(
                self.graph, (x_m, y_m, yaw_rad), place_key, closed | self.avoid
            )
        except (NoRoute, ValueError, LookupError):
            return None
        lanes = tuple(dict.fromkeys(leg.lane for leg in route.legs))
        stops = tuple(waypoints(self.graph, route))
        return RoutePlan(lanes, stops, route.length / self.speed)

    def lane_at(self, x_m: float, y_m: float, yaw_rad: float | None) -> str | None:
        """The lane a vehicle stands on, or None off the graph (a depot bay)."""
        found = self.locate(x_m, y_m, yaw_rad)
        return found[0] if found else None

    def locate(
        self, x_m: float, y_m: float, yaw_rad: float | None
    ) -> tuple[str, float, float] | None:
        try:
            lane, s, d = self.graph.locate((x_m, y_m), heading=yaw_rad)
        except ValueError:
            return None
        if d > STANDS_ON_M:
            return None
        return lane, s, self.graph.lanes[lane].length

    def conflict_zones(self) -> tuple:
        return self.graph.conflict_zones()

    def yard_lanes(self) -> frozenset[str]:
        return self.graph.depot_lanes

    def places_of(self, kind: str) -> tuple[str, ...]:
        return self.graph.places_of(kind)

    def point_of(self, place_key: str) -> tuple[float, float] | None:
        place = self.graph.places.get(place_key)
        return place[0] if place else None

    def lane_length(self, lane_id: str) -> float | None:
        lane = self.graph.lanes.get(lane_id)
        return lane.length if lane else None
