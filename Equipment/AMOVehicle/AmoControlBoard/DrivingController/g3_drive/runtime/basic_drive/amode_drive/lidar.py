"""What the LiDAR says about the lane ahead and the lane beside.

Scan points are in the robot base frame (x forward, y left, metres). Paths
given here are in the same frame.
"""

from __future__ import annotations

import math

from amode_drive.geometry import Point, Polyline

BODY_HALF_WIDTH_M = 0.06
CORRIDOR_HALF_M = 0.085  # Body half width plus a margin.


def scan_points(
    ranges: list[float],
    angle_min: float,
    angle_step: float,
    mount: tuple[float, float, float] = (0.0, 0.0, 0.0),
    lo: float = 0.05,
    hi: float = 3.0,
) -> list[Point]:
    """LaserScan ranges to base frame points; mount is the sensor pose."""
    mx, my, myaw = mount
    out = []
    for i, r in enumerate(ranges):
        if not (lo <= r <= hi) or math.isnan(r):
            continue
        a = myaw + angle_min + i * angle_step
        out.append((mx + r * math.cos(a), my + r * math.sin(a)))
    return out


def ahead_on_path(
    points: list[Point],
    path: Polyline,
    reach: float = 1.2,
    half: float = CORRIDOR_HALF_M,
) -> float:
    """Distance along the path from the robot to the nearest point in its way."""
    s0, _ = path.project((0.0, 0.0), -0.2, 0.3)
    best = math.inf
    for p in points:
        if p[0] < -0.05 or math.hypot(*p) > reach + 0.2:
            continue
        s, off = path.project(p, s0 - 0.05, s0 + reach)
        if abs(off) <= half and s0 < s < s0 + reach:
            best = min(best, s - s0)
    return best


def lane_busy(
    points: list[Point],
    lane: Polyline,
    back: float = 0.5,
    front: float = 0.35,
    half: float = CORRIDOR_HALF_M,
) -> bool:
    """True if anything is in the given lane from `back` behind to `front` ahead.

    The lane is measured from the point beside the robot.
    """
    s0, _ = lane.project((0.0, 0.0))
    for p in points:
        if math.hypot(*p) > max(back, front) + 0.3:
            continue
        s, off = lane.project(p, s0 - back - 0.05, s0 + front + 0.05)
        if abs(off) <= half and s0 - back <= s <= s0 + front:
            return True
    return False
