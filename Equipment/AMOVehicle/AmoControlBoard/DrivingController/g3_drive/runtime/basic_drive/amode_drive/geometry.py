"""Planar poses and polylines. Metres and radians, counter-clockwise angles."""

from __future__ import annotations

import bisect
import math
from collections.abc import Iterable, Sequence

Point = tuple[float, float]
Pose = tuple[float, float, float]  # x, y, yaw


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose(a: Pose, b: Pose) -> Pose:
    """Pose b given in frame a, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def apply(t: Pose, p: Point) -> Point:
    c, s = math.cos(t[2]), math.sin(t[2])
    return t[0] + c * p[0] - s * p[1], t[1] + s * p[0] + c * p[1]


def apply_all(t: Pose, pts: Iterable[Point]) -> list[Point]:
    return [apply(t, p) for p in pts]


class Polyline:
    """A path with distances along it; at least two distinct points."""

    def __init__(self, points: Sequence[Point]) -> None:
        pts = [tuple(points[0])]
        for p in points[1:]:
            if math.dist(pts[-1], p) > 1e-6:
                pts.append(tuple(p))
        if len(pts) < 2:
            raise ValueError('a polyline needs two distinct points')
        self.points: list[Point] = pts
        self.cum = [0.0]
        for a, b in zip(pts, pts[1:], strict=False):
            self.cum.append(self.cum[-1] + math.dist(a, b))

    @property
    def length(self) -> float:
        return self.cum[-1]

    def _seg(self, s: float) -> int:
        i = bisect.bisect_right(self.cum, s) - 1
        return min(max(i, 0), len(self.points) - 2)

    def at(self, s: float) -> Pose:
        """Pose at distance s; beyond the ends it extends along the end tangent."""
        i = self._seg(s)
        (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
        yaw = math.atan2(by - ay, bx - ax)
        d = s - self.cum[i]
        return ax + d * math.cos(yaw), ay + d * math.sin(yaw), yaw

    def project(
        self, p: Point, lo: float = -math.inf, hi: float = math.inf
    ) -> tuple[float, float]:
        """(distance along, signed offset, left positive) of the closest point.

        Only the part between lo and hi is searched, so a route that passes the
        same place twice is matched near the expected distance.
        """
        best = (0.0, math.inf, 0.0)
        i0 = self._seg(max(lo, 0.0))
        i1 = self._seg(min(hi, self.length)) + 1
        for i in range(i0, min(i1, len(self.points) - 1)):
            (ax, ay), (bx, by) = self.points[i], self.points[i + 1]
            dx, dy = bx - ax, by - ay
            seg = self.cum[i + 1] - self.cum[i]
            t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / (seg * seg)
            t = min(1.0, max(0.0, t))
            qx, qy = ax + dx * t, ay + dy * t
            d = math.hypot(p[0] - qx, p[1] - qy)
            if d < best[1]:
                side = dx * (p[1] - ay) - dy * (p[0] - ax)
                best = (self.cum[i] + t * seg, d, 1.0 if side >= 0 else -1.0)
        return best[0], best[1] * best[2]

    def slice(self, s0: float, s1: float, step: float = 0.02) -> list[Point]:
        """Points from s0 to s1 every `step` metres, ends included."""
        n = max(1, math.ceil((s1 - s0) / step))
        return [self.at(s0 + (s1 - s0) * k / n)[:2] for k in range(n + 1)]

    def bend(self, s: float, half: float = 0.03) -> float:
        """Signed curvature (1/m, left positive) around s."""
        return wrap(self.at(s + half)[2] - self.at(s - half)[2]) / (2 * half)

    def curvature(self, s0: float, s1: float, step: float = 0.04) -> float:
        """Largest absolute curvature (1/m) between s0 and s1."""
        worst, s = 0.0, s0
        while s < s1:
            y0, y1 = self.at(s)[2], self.at(s + step)[2]
            worst = max(worst, abs(wrap(y1 - y0)) / step)
            s += step / 2
        return worst


def offset(pts: Sequence[Point], d: float) -> list[Point]:
    """Polyline shifted d to the left of its direction (right if negative)."""
    out = []
    for i, p in enumerate(pts):
        a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
        n = math.dist(a, b) or 1.0
        out.append((p[0] - (b[1] - a[1]) / n * d, p[1] + (b[0] - a[0]) / n * d))
    return out


def crossing(path: Polyline, a: Point, b: Point) -> list[float]:
    """Distances along the path where it crosses the segment a-b."""
    out = []
    (cx, cy), (dx, dy) = a, b
    for i in range(len(path.points) - 1):
        (ax, ay), (bx, by) = path.points[i], path.points[i + 1]
        den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx)
        if abs(den) < 1e-12:
            continue
        t = ((cx - ax) * (dy - cy) - (cy - ay) * (dx - cx)) / den
        u = ((cx - ax) * (by - ay) - (cy - ay) * (bx - ax)) / den
        if 0 <= t < 1 and 0 <= u <= 1:
            out.append(path.cum[i] + t * (path.cum[i + 1] - path.cum[i]))
    return out
