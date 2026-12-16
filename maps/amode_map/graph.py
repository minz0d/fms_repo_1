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
    lanelets: tuple[str, ...] = ()  # The lanelets that start at this line.


MERGE_CLEAR_M = 0.15  # Past this on the joined lane a vehicle has cleared the merge.


@dataclass(frozen=True, slots=True)
class ConflictZone:
    """Lanes only one vehicle should use at a time, and the lanes that lead in.

    A vehicle on an entry lane waits at its end (the stop or yield line) while
    another vehicle is on any zone lane. The junction is one zone (all its
    lanelets); each yield-line merge is a zone of the merging link, the lane
    it joins and that lane's other feeder, which has priority and never waits.
    """

    key: str
    lanes: frozenset[str]
    entries: frozenset[str]
    # Zone lanes that count only near their start: (lane id, metres). A vehicle
    # farther along has cleared the merge (it may be waiting at a kerbside stop).
    partial: tuple[tuple[str, float], ...] = ()

    def occupies(self, lane: str, s: float) -> bool:
        if lane not in self.lanes:
            return False
        for partial_lane, limit in self.partial:
            if lane == partial_lane:
                return s <= limit
        return True


class RoadGraph:
    def __init__(self, doc: dict) -> None:
        self.map_id, self.version = doc['map_id'], doc['version']
        self.lanes = {lane['id']: _lane(lane) for lane in doc['lanelets']}
        self.speed_limits = dict(doc.get('speed_limits_mps', {}))
        self.places = {
            p['id']: ((float(p['point'][0]), float(p['point'][1])), p.get('lanelet'))
            for p in doc.get('places', ())
        }
        self.place_kinds = {p['id']: p.get('kind', '') for p in doc.get('places', ())}
        self.stop_lines = tuple(
            StopLine(
                s['id'],
                tuple(map(tuple, s['points'][:2])),
                s.get('signal'),
                tuple(s.get('lanelets', ())),
            )
            for s in doc.get('stop_lines', ())
        )
        self.signals = {s['id']: s for s in doc.get('signals', ())}

    @property
    def predecessors(self) -> dict[str, tuple[str, ...]]:
        out: dict[str, list[str]] = {k: [] for k in self.lanes}
        for k, lane in self.lanes.items():
            for nxt in lane.successors:
                out[nxt].append(k)
        return {k: tuple(v) for k, v in out.items()}

    def conflict_zones(self) -> tuple[ConflictZone, ...]:
        """The junction and each yield-line merge, from the stop lines."""
        pred = self.predecessors
        zones: list[ConflictZone] = []
        junction = frozenset(k for k, v in self.lanes.items() if v.road == 'junction')
        if junction:
            entries = frozenset(
                p for k in junction for p in pred[k] if p not in junction
            )
            zones.append(ConflictZone('junction', junction, entries))
        for line in self.stop_lines:
            if line.signal:
                continue  # Signalled lines belong to the junction.
            for link in line.lanelets:
                lanes, partial = {link}, []
                for joined in self.lanes[link].successors:
                    lanes.add(joined)
                    partial.append((joined, MERGE_CLEAR_M))
                    lanes.update(p for p in pred[joined] if p != link)
                zones.append(
                    ConflictZone(
                        f'merge-{line.id}',
                        frozenset(lanes),
                        frozenset(pred[link]),
                        tuple(partial),
                    )
                )
        return tuple(zones)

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

    def places_of(self, kind: str) -> tuple[str, ...]:
        """Place ids of one kind (stop, stand, depot, depot_bay), in map order."""
        return tuple(k for k, v in self.place_kinds.items() if v == kind)

    @property
    def cargo_lanes(self) -> frozenset[str]:
        return frozenset(k for k, v in self.lanes.items() if v.access == 'cargo')

    @property
    def depot_lanes(self) -> frozenset[str]:
        """The depot gate, aisle and exit: a dead-end yard, never a through road."""
        return frozenset(k for k, v in self.lanes.items() if v.road == 'depot')

    def speed_limit(self, lane_id: str) -> float | None:
        return self.speed_limits.get(self.lanes[lane_id].zone)
