"""Checks a lane graph must pass before the map is published.

Problems are rule breaks. Known items are accepted rule breaks that stay
listed until the map is changed (see maps/README.md).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from amode_map import f17_features as feat
from amode_map.lanes import Registry
from amode_map.shapes import Point

MIN_RADIUS = 200.0  # tightest bend the vision lane follower handles (mm)
JOIN_GAP = 2.0  # largest gap between a lanelet and its successor (mm)
CLEARANCE = 150.0  # lane centre to any prop, pole or building (mm)
SIGNAL_RANGE = (550.0, 800.0)  # camera detection band for signal heads (mm)
LOOK_BACK = 200.0  # the head must also be in range this far before the line
KNOWN_TIGHT = frozenset({'depot_in', 'depot_out'})  # 150 mm, driven on a laid path


@dataclass
class Report:
    problems: list[str] = field(default_factory=list)
    known: list[str] = field(default_factory=list)


def check(reg: Registry) -> Report:
    report = Report()
    _joins(reg, report)
    _radii(reg, report)
    _connected(reg, report)
    _clearance(reg, report)
    _signals(report)
    return report


def _joins(reg: Registry, report: Report) -> None:
    for lane in reg.lanelets.values():
        for nxt in lane.successors:
            if nxt not in reg.lanelets:
                report.problems.append(f'{lane.id}: unknown successor {nxt}')
                continue
            gap = math.dist(lane.piece.points[-1], reg.lanelets[nxt].piece.points[0])
            if gap > JOIN_GAP:
                report.problems.append(f'{lane.id} -> {nxt}: gap {gap:.1f} mm')
        for side in (lane.left, lane.right):
            if side is not None and side not in reg.lanelets:
                report.problems.append(f'{lane.id}: unknown neighbour {side}')


def circumradius(a: Point, b: Point, c: Point) -> float:
    cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    if abs(cross) < 1e-9:
        return math.inf
    return math.dist(a, b) * math.dist(b, c) * math.dist(a, c) / (2 * abs(cross))


def min_radius(points: tuple[Point, ...] | list[Point]) -> float:
    return min(
        (circumradius(*points[i - 1 : i + 2]) for i in range(1, len(points) - 1)),
        default=math.inf,
    )


def _radii(reg: Registry, report: Report) -> None:
    for lane in reg.lanelets.values():
        _bend(report, lane.id, min_radius(lane.piece.points), lane.id in KNOWN_TIGHT)
        # A kink between a lanelet and its successor also counts as a bend.
        for nxt in lane.successors:
            if nxt in reg.lanelets:
                run = [*lane.piece.points[-2:], reg.lanelets[nxt].piece.points[1]]
                known = lane.id in KNOWN_TIGHT or nxt in KNOWN_TIGHT
                _bend(report, f'{lane.id} -> {nxt}', min_radius(run), known)


def _bend(report: Report, where: str, radius: float, known: bool) -> None:
    if radius < MIN_RADIUS - 0.5:
        line = f'{where}: bend radius {radius:.0f} mm < {MIN_RADIUS:.0f} mm'
        (report.known if known else report.problems).append(line)


def _connected(reg: Registry, report: Report) -> None:
    """Every lanelet must reach every other one (strong connectivity)."""
    ids = list(reg.lanelets)
    forward = {k: reg.lanelets[k].successors for k in ids}
    backward: dict[str, list[str]] = {k: [] for k in ids}
    for k, succ in forward.items():
        for s in succ:
            backward.setdefault(s, []).append(k)
    for graph, word in ((forward, 'reach'), (backward, 'be reached from')):
        seen, todo = {ids[0]}, [ids[0]]
        while todo:
            for nxt in graph.get(todo.pop(), []):
                if nxt not in seen:
                    seen.add(nxt)
                    todo.append(nxt)
        for k in ids:
            if k not in seen:
                report.problems.append(f'{ids[0]} cannot {word} {k}')


def to_polyline(p: Point, points: tuple[Point, ...]) -> float:
    """Shortest distance from p to a sampled centreline (mm)."""
    best = math.inf
    for a, b in zip(points, points[1:], strict=False):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy or 1.0)
        t = min(1.0, max(0.0, t))
        best = min(best, math.dist(p, (a[0] + t * dx, a[1] + t * dy)))
    return best


def _rect_distance(p: Point, poly: list[Point]) -> float:
    xs, ys = [q[0] for q in poly], [q[1] for q in poly]
    dx = max(min(xs) - p[0], 0.0, p[0] - max(xs))
    dy = max(min(ys) - p[1], 0.0, p[1] - max(ys))
    return math.hypot(dx, dy)


def obstacles() -> list[tuple[str, object]]:
    """Props a vehicle body must clear: (name, distance function from a point)."""
    out: list[tuple[str, object]] = []
    for name, _, poly in feat.BUILDINGS:
        out.append((name, lambda p, poly=poly: _rect_distance(p, poly)))
    for i, c in enumerate(feat.TREES):
        out.append((f'TREE-{i + 1}', lambda p, c=c: math.dist(p, c) - feat.TREE_RADIUS))
    for name, _, c in feat.SIGNS:
        out.append((name, lambda p, c=c: math.dist(p, c)))
    for name, _, _, head, pole in feat.SIGNALS:
        base = pole or head
        out.append((f'{name} pole', lambda p, c=base: math.dist(p, c)))
    return out


def _clearance(reg: Registry, report: Report) -> None:
    for name, dist in obstacles():
        lane, d = min(
            (
                (k, min(dist(p) for p in v.piece.points))
                for k, v in reg.lanelets.items()
            ),
            key=lambda t: t[1],
        )
        if d < CLEARANCE - 0.5:
            report.problems.append(f'{name}: {d:.0f} mm from {lane}')


def signal_distances() -> dict[str, tuple[float, float]]:
    """Camera-to-head distance at the stop line and LOOK_BACK before it (mm)."""
    lines = {s[0]: s for s in feat.STOP_LINES}
    out = {}
    for name, _, line_id, head, _ in feat.SIGNALS:
        _, _, at, (ux, uy), _, _ = lines[line_id]
        before = (at[0] - ux * LOOK_BACK, at[1] - uy * LOOK_BACK)
        out[name] = (math.dist(head, at), math.dist(head, before))
    return out


def _signals(report: Report) -> None:
    lo, hi = SIGNAL_RANGE
    for name, (at, before) in signal_distances().items():
        if not (lo <= at <= hi and lo <= before <= hi):
            report.problems.append(
                f'{name}: head {at:.0f} / {before:.0f} mm outside {lo:.0f}-{hi:.0f}'
            )
