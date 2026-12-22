"""A drivable path from a lane graph route, with what happens along it.

All positions are in the shared map frame (metres, board lower-left origin, y
up) and all distances are metres along the path. Lane changes are blended over
the change length with a smooth step, so the path has no corner.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass

from amode_map.graph import RoadGraph
from amode_map.route import CHANGE_M, Route

from amode_drive.geometry import Point, Polyline, crossing

STEP_M = 0.01  # Path sample spacing.
MAP_ONLY_ROADS = frozenset({'junction', 'link'})
YARD_TURNS = frozenset({'yard_in', 'yard_out'})  # Guide lines only on some prints.
MAP_ONLY_MANEUVERS: frozenset[str] = frozenset()  # e.g. {'merge', 'split'}
CHANGE_MARGIN_M = 0.08  # Map guidance before and after a lane change.
PRE_M = 0.15  # The drift starts this much before the graph's change point,
# so a change on a straight is 0.45 m long, radius 0.18 m or more.


@dataclass(frozen=True, slots=True)
class Gate:
    at: float  # Distance of the stop line along the path.
    line: str
    signal: str | None


@dataclass(frozen=True, slots=True)
class Change:
    start: float
    end: float
    side: str  # left or right
    source: str
    target: str


class DriveMap:
    """The lane graph plus the stop line and signal facts the driver needs."""

    def __init__(self, doc: dict) -> None:
        self.doc = doc
        self.graph = RoadGraph(doc)
        self.stop_lanes = {s['id']: frozenset(s['lanelets']) for s in doc['stop_lines']}
        self.phases = {
            s['id']: (s.get('green_phase'), s.get('yellow_phase'))
            for s in doc.get('signals', ())
        }


def _chain_at(graph: RoadGraph, lane_id: str, s: float) -> Point:
    """Point at s along a lane, walking into plain neighbours past either end."""
    while s > graph.lanes[lane_id].length and graph.lanes[lane_id].successors:
        nxt = graph.lanes[lane_id].successors
        plain = [k for k in nxt if graph.lanes[k].road not in MAP_ONLY_ROADS]
        s -= graph.lanes[lane_id].length
        lane_id = (plain or list(nxt))[0]
    while s < 0:
        pre = [k for k, v in graph.lanes.items() if lane_id in v.successors]
        plain = [k for k in pre if graph.lanes[k].road not in MAP_ONLY_ROADS]
        if not plain:
            break
        lane_id = plain[0]
        s += graph.lanes[lane_id].length
    return graph.lanes[lane_id].at(s)[:2]


def _smooth(u: float) -> float:
    return u * u * u * (10 - 15 * u + 6 * u * u)


class DrivePlan:
    def __init__(self, dmap: DriveMap, route: Route) -> None:
        graph = dmap.graph
        self.route = route
        pts: list[Point] = []
        marks: list[tuple[int, str]] = []  # (first point index, lane)
        spans: list[tuple[int, int, str, str, str]] = []

        def add(p: Point, lane: str) -> None:
            if pts and math.dist(pts[-1], p) <= 1e-6:
                return
            if not marks or marks[-1][1] != lane:
                marks.append((len(pts), lane))
            pts.append(p)

        prev = None
        for leg in route.legs:
            lane = graph.lanes[leg.lane]
            if leg.via.startswith('change_') and prev is not None:
                back = 0.0  # Start the drift up to PRE_M before the change point.
                while len(pts) > 1 and back < PRE_M - 1e-9:
                    back += math.dist(pts[-1], pts[-2])
                    pts.pop()
                while marks and marks[-1][0] >= len(pts):
                    marks.pop()
                s_c, pre = prev.end, min(back, PRE_M)  # Less room at a start.
                span = CHANGE_M + pre
                first = len(pts)
                n = max(2, round(span / STEP_M))
                for k in range(n + 1):
                    u = k / n
                    a = _chain_at(graph, prev.lane, s_c - pre + u * span)
                    b = _chain_at(graph, leg.lane, leg.start - span + u * span)
                    w = _smooth(u)
                    add((a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1])), leg.lane)
                side = leg.via.removeprefix('change_')
                spans.append((first, len(pts) - 1, side, prev.lane, leg.lane))
            n = max(1, round((leg.end - leg.start) / STEP_M))
            for k in range(n + 1):
                add(lane.at(leg.start + (leg.end - leg.start) * k / n)[:2], leg.lane)
            prev = leg
        if len(pts) < 2:
            add(graph.lanes[route.legs[0].lane].at(route.legs[0].start + 0.02)[:2], '')
        self.path = Polyline(pts)
        cum = self.path.cum
        self._mark_d = [cum[i] for i, _ in marks]
        self._mark_lane = [lane for _, lane in marks]
        self.changes = [
            Change(cum[a], cum[b], s, src, dst) for a, b, s, src, dst in spans
        ]
        self.gates = self._gates(dmap)
        self._zones = self._zone_breaks(graph)
        self._map_only = self._map_only_spans(graph)

    @property
    def length(self) -> float:
        return self.path.length

    def lane_at(self, d: float) -> str:
        i = max(bisect.bisect_right(self._mark_d, d) - 1, 0)
        return self._mark_lane[i]

    def _gates(self, dmap: DriveMap) -> list[Gate]:
        out = []
        for line in dmap.graph.stop_lines:
            for d in crossing(self.path, *line.ends):
                if self.lane_at(d + 0.04) in dmap.stop_lanes.get(line.id, ()):
                    out.append(Gate(d, line.id, line.signal))
        return sorted(out, key=lambda g: g.at)

    def _zone_breaks(self, graph: RoadGraph) -> list[tuple[float, float]]:
        out: list[tuple[float, float]] = []
        for d, lane in zip(self._mark_d, self._mark_lane, strict=True):
            limit = graph.speed_limit(lane) if lane in graph.lanes else None
            limit = limit if limit is not None else 0.1
            if not out or out[-1][1] != limit:
                out.append((d, limit))
        return out

    def zone_limit(self, d: float, lag: float = 0.05) -> float:
        """Speed limit at d; a higher limit starts `lag` metres after its sign."""
        starts = [z[0] for z in self._zones]
        here = self._zones[max(bisect.bisect_right(starts, d) - 1, 0)][1]
        back = self._zones[max(bisect.bisect_right(starts, d - lag) - 1, 0)][1]
        return min(here, back)

    def zone_changes(self, d: float, ahead: float) -> list[tuple[float, float]]:
        """(distance from d, new limit) for zone limits starting within `ahead`."""
        return [(z - d, v) for z, v in self._zones if d < z <= d + ahead]

    def _map_only_spans(self, graph: RoadGraph) -> list[tuple[float, float]]:
        spans = [
            (c.start - CHANGE_MARGIN_M, c.end + CHANGE_MARGIN_M) for c in self.changes
        ]
        ends = [*self._mark_d[1:], self.length]
        for d0, d1, lane_id in zip(self._mark_d, ends, self._mark_lane, strict=True):
            lane = graph.lanes.get(lane_id)
            if lane and (
                lane.road in MAP_ONLY_ROADS
                or lane.maneuver in MAP_ONLY_MANEUVERS
                or lane.id in YARD_TURNS
            ):
                spans.append((d0 - 0.02, d1 + 0.02))
        return sorted(spans)

    def map_only(self, d: float, ahead: float = 0.0) -> bool:
        """True if vision lines are unreliable anywhere from d to d + ahead."""
        return any(a <= d + ahead and d <= b for a, b in self._map_only)

    def change_at(self, d: float) -> Change | None:
        return next((c for c in self.changes if c.start - 0.02 <= d <= c.end), None)

    def next_change(self, d: float) -> Change | None:
        return next((c for c in self.changes if c.start >= d - 0.02), None)
