"""Curvature of a seen lane: smoothing and three point circles (metres)."""

from __future__ import annotations

import math

from amode_drive.follow import Limits
from amode_drive.geometry import Point, Polyline, Pose, apply, inverse


def smooth(pts: list[Point]) -> list[Point]:
    """Three point moving average of the inner points (camera noise)."""
    return [
        tuple((a[i] + b[i] + c[i]) / 3 for i in (0, 1))
        for a, b, c in zip(pts, pts[1:], pts[2:], strict=False)
    ]


def circle(path: Polyline, s: float, half: float = 0.1) -> float:
    """Signed curvature (left positive) of the circle through three path
    points 2 * half apart; positions ride over camera noise better than
    headings do."""
    a, b, c = (path.at(s + k * half)[:2] for k in (-1, 0, 1))
    cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
    den = math.dist(a, b) * math.dist(b, c) * math.dist(a, c)
    return 0.0 if den < 1e-9 else 2 * cross / den


def curve_cap(lim: Limits, path: Polyline, s0: float, v: float) -> float:
    reach, k, s = 0.12 + v * v / (2 * lim.brake), 0.0, s0
    while s <= s0 + reach:
        k = max(k, abs(circle(path, s + 0.1)))
        s += 0.04
    return lim.v_max if k < 1e-6 else math.sqrt(lim.lateral / k)


def seen_path(memory, seen_t: float, odom: Pose, behind_m: float) -> list[Point]:
    """Base frame path from lane sightings (time, odom point): remembered points
    under and behind the robot, then the newest sighting (seen at seen_t)."""
    base_from_odom = inverse(odom)
    raw = [apply(base_from_odom, p) for t, p in memory if t == seen_t]
    if len(raw) < 3:
        return []
    newest = [raw[0], *smooth(raw), raw[-1]]
    first = newest[0][0]
    bins: dict[int, list[Point]] = {}  # 2 cm bins along x, averaged.
    for t, p in memory:
        q = apply(base_from_odom, p)
        if t < seen_t and -behind_m <= q[0] < first - 0.01:
            bins.setdefault(math.floor(q[0] / 0.02), []).append(q)
    thin = [
        (sum(q[0] for q in b) / len(b), sum(q[1] for q in b) / len(b))
        for _, b in sorted(bins.items())
    ]
    joined = [*thin, *newest]
    if joined[0][0] > 0.01 - behind_m:  # Extend straight back.
        (ax, ay), (bx, by) = joined[0], joined[min(3, len(joined) - 1)]
        yaw = math.atan2(by - ay, bx - ax)
        back = ax + behind_m
        joined.insert(0, (ax - back * math.cos(yaw), ay - back * math.sin(yaw)))
    return joined
