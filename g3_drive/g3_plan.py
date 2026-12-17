"""Directed routes in the G-3 print frame (metres, lower-left origin, y up)."""

from dataclasses import dataclass
import heapq
from itertools import count
import math

from amode_drive.geometry import Polyline, Pose, apply, inverse, wrap
from amode_map.f17_features import CROSSWALKS
from amode_map.graph import RoadGraph
from amode_map.shapes import H

YIELDS = {'turn_w_to_left','turn_n_to_top','turn_e_to_right'}


def bar_offset(lane_id):
    # North/east branch into the junction 20 mm before the painted bar.
    return .020 if lane_id.startswith(('x_n_', 'x_e_')) else 0.


@dataclass(frozen=True, slots=True)
class Section:
    kind: str
    start: float
    end: float
    lane: str
    side: int = 0  # +1 left, -1 right; lane is the destination for VLC.


@dataclass(slots=True)
class Trip:
    path: Polyline
    sections: list[Section]
    start: Pose
    goal: Pose


def _pose(lane, s):
    x, y, yaw = lane.at(s)
    if s < 0:  # Only possible at a manually placed approach start.
        x, y = apply((x, y, yaw), (s, 0.0))
    return x, y, yaw


def check_stop(graph, point, margin=0.):
    # Rectangles in the print definition use millimetres and y down.
    x, y = point
    for name, rect in CROSSWALKS:
        xs, ys = zip(*rect, strict=True)
        dx = max(min(xs) / 1000 - x, x - max(xs) / 1000, 0.0)
        dy = max((H - max(ys)) / 1000 - y, y - (H - min(ys)) / 1000, 0.0)
        if math.hypot(dx, dy) < .083 + margin:
            raise ValueError(f'goal overlaps crosswalk {name}')
    for line in graph.stop_lines:
        (a, b), (c, d) = line.ends
        u, v = c - a, d - b
        t = max(0., min(1., ((x - a) * u + (y - b) * v) / (u*u + v*v)))
        if math.hypot(x - a - t*u, y - b - t*v) < .095:
            raise ValueError(f'goal too close to stop or yield line {line.id}')


def _project(graph, pose, *, start):
    if len(pose) != 3 or not all(math.isfinite(z) for z in pose):
        raise ValueError('invalid board pose')
    choices = []
    for lane in graph.lanes.values():
        s, distance = lane.project(pose[:2])
        error = abs(wrap(lane.at(s)[2] - pose[2]))
        if start and lane.road.startswith('road_') and any(
            graph.lanes[k].road == 'junction' for k in lane.successors
        ):
            # A robot placed just before the straight can already face the
            # signal instead of following the last part of the feeder arc.
            a, b = apply(inverse(lane.at(0)), pose[:2])
            if -.10 <= a < 0 and abs(b) <= .06 and error <= math.radians(15):
                s, distance = a, abs(b)
        if start and error > math.radians(30):
            continue
        choices.append((distance, error, lane.id, s))
    if not choices:
        raise ValueError('no lane aligned with starting pose')
    nearest = min(choices)[0]
    # A goal arrow can resolve coincident lanes, never move a click across a divider.
    distance, _, key, s = min(
        (p for p in choices if p[0] <= nearest + .001), key=lambda p: (p[1], p[0])
    )
    lane = graph.lanes[key]
    if distance > (.075 if start else .090):
        raise ValueError(f'{"start" if start else "goal"} off lane or misaligned ({distance:.3f} m)')
    if lane.road in ('depot', 'junction') or (not start and lane.road == 'link'):
        raise ValueError(f'{"start" if start else "goal"} inside {lane.road}')
    if start and key in YIELDS and s < .10:
        raise ValueError('start too close to merge line; place upstream of the yield')
    if not start:
        check_stop(graph, pose[:2])
        check_stop(graph, lane.at(s)[:2], margin=.020)
    return key, s


def _change(graph, lane, s, goal):
    """Walk reciprocal straight pairs, ignoring side exits during a change."""
    side = 1 if lane.left else -1
    runs, distance = [], 0.
    direct = None
    while lane.left or lane.right:
        other = graph.lanes[lane.left if side == 1 else lane.right]
        if (other.road != lane.road or (other.right if side == 1 else other.left) != lane.id
                or abs(lane.length - other.length) > .001):
            break
        runs.append((distance, other, s))
        if other.id == goal[0] and goal[1] >= s:
            direct = distance + goal[1] - s
        distance += lane.length - s
        follow = [graph.lanes[k] for k in lane.successors if graph.lanes[k].road == lane.road]
        if len(follow) != 1 or (follow[0].left if side == 1 else follow[0].right) not in other.successors:
            break
        lane, s = follow[0], 0.
    if distance < .78 - 1e-6:
        return None
    if direct is not None and .78 - 1e-6 <= direct <= 1.12:
        return direct, goal, side
    travel = min(distance, .98)
    for prior, target, offset in reversed(runs):
        if prior <= travel:
            return travel, (target.id, min(target.length, offset + travel - prior)), side
    return None


def _route(graph, origin, goal):
    # Directed Dijkstra states include the entry station. A destination behind
    # the robot can be reached by legally returning to this lane at station zero.
    tickets = count()
    todo = [(0., next(tickets), origin, [])]
    visited = set()
    while todo:
        cost, _, state, legs = heapq.heappop(todo)
        if state is None:
            return legs
        if state in visited:
            continue
        visited.add(state)
        key, s = state
        lane = graph.lanes[key]
        if key == goal[0] and goal[1] >= s:
            heapq.heappush(todo, (cost + goal[1] - s, next(tickets), None,
                                  legs + [(state, goal, 0)]))
        for nxt in lane.successors:
            if graph.lanes[nxt].road != 'depot':
                heapq.heappush(todo, (cost + lane.length - s, next(tickets), (nxt, 0.),
                                      legs + [(state, (key, lane.length), 0)]))
        shift = _change(graph, lane, s, goal)
        if shift:
            travel, landing, side = shift
            heapq.heappush(todo, (cost + travel + .20, next(tickets), landing,
                                  legs + [(state, landing, side)]))
    raise ValueError('no legal route with sufficient lane-change distance')


def _shift_points(first, end, side):
    # Route preview only. The live VLC controller measures its own steering path.
    length, width = apply(inverse(first), end[:2])
    if length < .78 - 1e-6 or abs(width - side * .195) > .005 or abs(wrap(end[2]-first[2])) > .01:
        raise ValueError('invalid parallel lane-change geometry')
    n = math.ceil(length / .02)
    for i in range(1, n+1):
        along = length * i / n
        t = min(1., max(0., (along - .15) / .45))
        yield apply(first, (along, width * t*t*(3-2*t)))


def plan(graph: RoadGraph, start: Pose, goal: Pose, *, retry_left=False) -> Trip:
    """Snap the endpoints, route on directed lanes, then label cumulative arc lengths."""
    if graph.map_id != 'amode-g3':
        raise ValueError('G-3 graph required')
    origin = _project(graph, start, start=True)
    target = _project(graph, goal, start=False)
    arc = graph.lanes[origin[0]]
    if (arc.road == 'loop_corner' and origin[0] != target[0]
            and len(arc.successors) == 1):
        out = graph.lanes[arc.successors[0]]
        p = out.at(0.)
        err = abs(wrap(start[2] - p[2]))
        if (arc.length - origin[1] <= .04 and
                math.dist(start[:2], p[:2]) <= .05
                and err <= math.radians(10)):
            origin = out.id, 0.
        elif err < 1.24:
            raise ValueError(
                'Place robot on straight after bend and relocalize')

    first = _pose(graph.lanes[origin[0]], origin[1])
    last = graph.lanes[target[0]].at(target[1])
    if math.dist(first[:2], last[:2]) < .06:
        raise ValueError('goal already at the starting position')
    points, sections, length = [first[:2]], [], 0.
    for (source, a), (key, b), side in _route(graph, origin, target):
        lane = graph.lanes[key]
        if side:
            kind = 'VLC'
            p = graph.lanes[source].at(a)
            sample = _shift_points(p, lane.at(b), side)
        else:
            kind = 'link' if lane.road == 'link' else 'road'
            if lane.road == 'junction':
                kind = {'left': 'V2L', 'right': 'V2R', 'straight': 'straight'}[lane.maneuver]
            sample = [p for p, s in zip(lane.points, lane.cum, strict=True) if a < s < b]
            sample.append(lane.at(b)[:2])
        begin = length
        for point in sample:
            ds = math.dist(points[-1], point)
            if ds > 1e-6:
                points.append(point)
                length += ds
        if length > begin:
            sections.append(Section(kind, begin, length, key, side))
    for part in sections:
        room = part.start + bar_offset(part.lane)
        if part.kind in ('V2L', 'V2R') and room < .22:
            if not (retry_left and part.kind == 'V2L' and room >= .083):
                raise ValueError('start at least 25 cm before turn stop line')
        if part.kind == 'straight' or (part.lane in YIELDS and origin[0] != part.lane):
            if room < .105:
                raise ValueError('too close to crossing or yield line; move upstream')
    return Trip(Polyline(points), sections, first, last)
