"""The exported map as a lane graph a planner or simulator can query.

Works on the JSON document (metres, lower-left origin, y up), so anything that
reads the shared map sees the same graph.
"""

from __future__ import annotations

import bisect
import math
from dataclasses import dataclass

Point = tuple[float, float]


@dataclass(frozen=True, slots=True)
class Lane:
    id: str
    road: str
    maneuver: str
    zone: str
    points: tuple[Point, ...]
    cum: tuple[float, ...]  # Distance from the start to each point (m).
    successors: tuple[str, ...]
    left: str | None
    right: str | None
    access: str = 'all'  # all, or cargo (cargo vehicles only)

    @property
    def length(self) -> float:
        return self.cum[-1]

    def at(self, s: float) -> tuple[float, float, float]:
        """Position and heading (rad, counter-clockwise from x) at distance s."""
        s = min(max(s, 0.0), self.length)
        i = min(max(bisect.bisect_right(self.cum, s) - 1, 0), len(self.points) - 2)
        (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
        seg = self.cum[i + 1] - self.cum[i] or 1.0
        t = (s - self.cum[i]) / seg
        return ax + (bx - ax) * t, ay + (by - ay) * t, math.atan2(by - ay, bx - ax)

    def project(self, p: Point) -> tuple[float, float]:
        """(distance along the lane, distance from the lane) of the closest point."""
        best = (0.0, math.inf)
        for i in range(len(self.points) - 1):
            (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy or 1e-12
            t = min(1.0, max(0.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2))
            d = math.dist(p, (ax + dx * t, ay + dy * t))
            if d < best[1]:
                best = (self.cum[i] + t * math.sqrt(seg2), d)
        return best


def _lane(doc: dict) -> Lane:
    pts = tuple((float(x), float(y)) for x, y in doc['points'])
    cum = [0.0]
    for a, b in zip(pts, pts[1:], strict=False):
        cum.append(cum[-1] + math.dist(a, b))
    return Lane(
        doc['id'],
        doc['road'],
        doc['maneuver'],
        doc['speed_zone'],
        pts,
        tuple(cum),
        tuple(doc['successors']),
        doc.get('change_left'),
        doc.get('change_right'),
        doc.get('access', 'all'),
    )


@dataclass(frozen=True, slots=True)
class StopLine:
    id: str
    ends: tuple[Point, Point]
    signal: str | None


class RoadGraph:
    def __init__(self, doc: dict) -> None:
        self.map_id, self.version = doc['map_id'], doc['version']
        self.lanes = {lane['id']: _lane(lane) for lane in doc['lanelets']}
        self.speed_limits = dict(doc.get('speed_limits_mps', {}))
        self.places = {
            p['id']: ((float(p['point'][0]), float(p['point'][1])), p.get('lanelet'))
            for p in doc.get('places', ())
        }
        self.stop_lines = tuple(
            StopLine(s['id'], tuple(map(tuple, s['points'][:2])), s.get('signal'))
            for s in doc.get('stop_lines', ())
        )
        self.signals = {s['id']: s for s in doc.get('signals', ())}

    def locate(
        self, p: Point, lanes: list[str] | None = None, heading: float | None = None
    ) -> tuple[str, float, float]:
        """Closest lane to p as (lane id, distance along it, distance from it).

        With a heading, lanes pointing more than 90 degrees away are skipped, so a
        vehicle is not matched to the opposite direction where lanes overlap.
        """
        best = ('', 0.0, math.inf)
        for lane_id in lanes or self.lanes:
            lane = self.lanes[lane_id]
            s, d = lane.project(p)
            if heading is not None:
                yaw = lane.at(s)[2]
                if math.cos(yaw - heading) < 0:
                    continue
            if d < best[2]:
                best = (lane_id, s, d)
        if not best[0]:
            raise ValueError(f'no lane near {p}')
        return best

    def access(self, place_id: str) -> tuple[str, float]:
        """Where a vehicle joins the lane graph for a place: (lane id, distance).

        Places off the lane graph (depot, bays, cargo loading) use the closest
        lane outside the junction; the last bit is free-space manoeuvring.
        """
        point, lane_id = self.places[place_id]
        if lane_id:
            return lane_id, self.lanes[lane_id].project(point)[0]
        lanes = [k for k, v in self.lanes.items() if v.road not in ('junction', 'link')]
        lane_id, s, _ = self.locate(point, lanes)
        return lane_id, s

    @property
    def cargo_lanes(self) -> frozenset[str]:
        return frozenset(k for k, v in self.lanes.items() if v.access == 'cargo')

    def speed_limit(self, lane_id: str) -> float | None:
        return self.speed_limits.get(self.lanes[lane_id].zone)
