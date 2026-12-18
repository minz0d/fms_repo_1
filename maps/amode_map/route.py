"""Shortest routes on the lane graph, with the manoeuvres along them.

A route follows lanelets and their successors; on a two-lane side it may change
to the neighbouring lane once per lanelet, over CHANGE_M. Closed lanelets are
never used; cargo-only lanelets and the depot yard only when the start or goal
is on one (the yard needs a turn on the spot at its end, so it is no detour).
Distances are metres along the route.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from itertools import pairwise

from amode_map.graph import Point, RoadGraph

CHANGE_M = 0.3  # Length of a lane change along the lane.
CHANGE_PENALTY_M = 0.2  # Extra cost so a route changes lane only for a reason.


@dataclass(frozen=True, slots=True)
class Leg:
    lane: str
    start: float
    end: float
    via: str = 'follow'  # How the leg was entered: follow, change_left, change_right


@dataclass(frozen=True, slots=True)
class Maneuver:
    at_m: float  # Distance along the route where it starts.
    kind: str  # left, right, straight, change_left, change_right, merge, split
    lane: str


@dataclass(slots=True)
class Route:
    legs: list[Leg]
    points: list[Point] = field(default_factory=list)
    cum: list[float] = field(default_factory=list)
    lanes: list[str] = field(default_factory=list)  # Lane of each segment.
    maneuvers: list[Maneuver] = field(default_factory=list)

    @property
    def length(self) -> float:
        return self.cum[-1] if self.cum else 0.0


class NoRoute(Exception):
    pass


def plan(
    graph: RoadGraph,
    start: tuple[str, float],
    goal: tuple[str, float],
    closed: frozenset[str] = frozenset(),
    change_at_start: bool = True,
) -> Route:
    """Shortest route from start to goal, each given as (lane id, distance).

    With change_at_start False the route keeps its lane at the start point, so a
    vehicle that cannot change lane yet is routed to a later change or around.

    Costs are kept to the micrometre, so routes of equal length are told apart
    by search order and not by float noise: planning again through a route's
    waypoints then gives the same lanes (the lane change is the earliest one).
    """
    if start[0] in closed or goal[0] in closed:
        raise NoRoute('start or goal lane is closed')
    for yard in (graph.cargo_lanes, graph.depot_lanes):
        if start[0] not in yard and goal[0] not in yard:
            closed = closed | yard  # No shortcut through a yard.
    seq = 0
    todo: list = [(0.0, seq, start[0], start[1], 'follow', [])]
    best: dict[tuple[str, float, bool], float] = {}
    while todo:
        cost, _, lane_id, s, via, legs = heapq.heappop(todo)
        lane = graph.lanes[lane_id]
        if lane_id == goal[0] and s <= goal[1] + 1e-9:
            return _build(graph, [*legs, Leg(lane_id, s, goal[1], via)])
        key = (lane_id, round(s, 3), via == 'follow')
        if best.get(key, math.inf) <= cost:
            continue
        best[key] = cost
        here = [*legs, Leg(lane_id, s, lane.length, via)]
        for nxt in lane.successors:
            if nxt not in closed:
                seq += 1
                step = round(cost + lane.length - s, 6)
                heapq.heappush(todo, (step, seq, nxt, 0.0, 'follow', here))
        if via != 'follow' or (not change_at_start and not legs):
            continue  # One lane change per lanelet; none at a held start.
        for side, other in (('change_left', lane.left), ('change_right', lane.right)):
            if other is None or other in closed:
                continue
            land = s + CHANGE_M
            if land > graph.lanes[other].length:
                continue
            seq += 1
            step = round(cost + CHANGE_M + CHANGE_PENALTY_M, 6)
            leg = Leg(lane_id, s, s, via)
            heapq.heappush(todo, (step, seq, other, land, side, [*legs, leg]))
    raise NoRoute(f'no route from {start[0]} to {goal[0]}')


def plan_via(
    graph: RoadGraph,
    stops: list[tuple[str, float]],
    closed: frozenset[str] = frozenset(),
) -> Route:
    """Shortest route through each (lane id, distance) in order."""
    return join(graph, [plan(graph, a, b, closed) for a, b in pairwise(stops)])


WAYPOINT_IN_M = 0.05  # A waypoint sits this far into its lane, so it is passed soon.


def waypoints(graph: RoadGraph, route: Route) -> list[tuple[str, float]]:
    """The (lane id, distance) stops that pin a route down, ending at its goal.

    One stop for each lane the route enters by choice: after a lane with several
    successors, or by a lane change. Lanes with one way on need none, so a
    vehicle that re-plans from where it is (Mission.reroute) keeps these choices
    without being sent back to a stop it has already passed.
    """
    stops: list[tuple[str, float]] = []
    for before, leg in pairwise(route.legs):
        chosen = leg.via != 'follow' or len(graph.lanes[before.lane].successors) > 1
        if chosen:
            lane = graph.lanes[leg.lane]
            s = min(leg.start + WAYPOINT_IN_M, lane.length, leg.end)
            stops.append((leg.lane, round(s, 3)))
    last = route.legs[-1]
    goal = (last.lane, round(last.end, 3))
    if stops and stops[-1][0] == goal[0] and stops[-1][1] >= goal[1]:
        stops.pop()
    return [*stops, goal]


def join(graph: RoadGraph, routes: list[Route]) -> Route:
    """One route from routes that each start where the previous one ends."""
    legs: list[Leg] = []
    for route in routes:
        part = route.legs
        if legs and legs[-1].lane == part[0].lane and part[0].via == 'follow':
            legs[-1] = Leg(legs[-1].lane, legs[-1].start, part[0].end, legs[-1].via)
            part = part[1:]
        legs.extend(part)
    return _build(graph, legs)


def change_now(
    graph: RoadGraph,
    at: tuple[str, float],
    side: str,
    goal: tuple[str, float],
    closed: frozenset[str] = frozenset(),
) -> Route:
    """Route that changes to the left or right lane at `at`, then to the goal."""
    lane = graph.lanes[at[0]]
    other = lane.left if side == 'left' else lane.right
    land = at[1] + CHANGE_M
    if other is None or other in closed or land > graph.lanes[other].length:
        raise NoRoute(f'no {side} lane change from {at[0]} at {at[1]:.2f} m')
    rest = plan(graph, (other, land), goal, closed).legs
    first = Leg(rest[0].lane, rest[0].start, rest[0].end, f'change_{side}')
    return _build(graph, [Leg(at[0], at[1], at[1]), first, *rest[1:]])


def _build(graph: RoadGraph, legs: list[Leg]) -> Route:
    route = Route(legs)
    for leg in legs:
        lane = graph.lanes[leg.lane]
        if leg.via != 'follow' or (route.lanes and lane.maneuver != 'lane'):
            kind = leg.via if leg.via != 'follow' else lane.maneuver
            route.maneuvers.append(Maneuver(route.length, kind, leg.lane))
        inner = [p for p, c in zip(lane.points, lane.cum, strict=True)
                 if leg.start < c < leg.end]  # fmt: skip
        pts = [lane.at(leg.start)[:2], *inner, lane.at(leg.end)[:2]]
        for p in pts:
            if route.points and math.dist(route.points[-1], p) < 1e-6:
                continue
            if route.points:
                route.cum.append(route.cum[-1] + math.dist(route.points[-1], p))
                route.lanes.append(leg.lane)
            else:
                route.cum.append(0.0)
            route.points.append(p)
    return route


def position(route: Route, travelled: float) -> tuple[float, float, float, str]:
    """(x, y, heading, lane) after `travelled` metres along the route."""
    if len(route.points) < 2:
        x, y = route.points[0] if route.points else (0.0, 0.0)
        return x, y, 0.0, route.legs[0].lane if route.legs else ''
    d = min(max(travelled, 0.0), route.length)
    i = 0
    while i < len(route.cum) - 2 and route.cum[i + 1] < d:
        i += 1
    (ax, ay), (bx, by) = route.points[i], route.points[i + 1]
    t = (d - route.cum[i]) / ((route.cum[i + 1] - route.cum[i]) or 1.0)
    yaw = math.atan2(by - ay, bx - ax)
    return ax + (bx - ax) * t, ay + (by - ay) * t, yaw, route.lanes[i]


def crossings(route: Route, graph: RoadGraph) -> list[tuple[float, str]]:
    """(distance along the route, stop line id) for each stop line it crosses."""
    out = []
    for line in graph.stop_lines:
        (cx, cy), (dx, dy) = line.ends
        for i in range(len(route.points) - 1):
            (ax, ay), (bx, by) = route.points[i], route.points[i + 1]
            den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx)
            if abs(den) < 1e-12:
                continue
            t = ((cx - ax) * (dy - cy) - (cy - ay) * (dx - cx)) / den
            u = ((cx - ax) * (by - ay) - (cy - ay) * (bx - ax)) / den
            if 0 <= t <= 1 and 0 <= u <= 1:
                out.append(
                    (route.cum[i] + t * (route.cum[i + 1] - route.cum[i]), line.id)
                )
                break
    return sorted(out)
