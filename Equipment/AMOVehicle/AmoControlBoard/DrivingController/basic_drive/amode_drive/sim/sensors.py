"""Simulated camera lane centre, LiDAR and odometry errors (simulated only)."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from amode_drive.geometry import Point, Polyline, Pose, apply, compose, inverse
from amode_drive.plan import DriveMap

LENGTH, WIDTH = 0.146, 0.12
VISION_ROADS = frozenset({'loop_top', 'loop_left', 'loop_right', 'loop_bottom'})
VISION_ROADS |= {'loop_corner', 'road_w', 'road_n', 'road_e', 'test', 'depot'}


@dataclass(slots=True)
class Noise:
    lane_point_m: float = 0.004  # Per point.
    lane_bias_m: float = 0.006  # Per frame, sideways.
    lane_drop: float = 0.03  # Share of lost frames.
    lane_delay_s: float = 0.08
    cmd_delay_s: float = 0.06
    odom_scale: float = 0.03  # Odometry reads 3 % long.
    odom_yaw_bias: float = 0.002  # rad/s gyro drift (0.11 deg/s).
    scan_m: float = 0.005
    lane_near: float = 0.09  # Closest lane point the camera sees.
    lane_far: float = 0.26


def lane_view(
    dmap: DriveMap, pose: Pose, rng: random.Random, n: Noise, route=frozenset()
):
    """Lane centre points ahead, map frame, of the lane the car is in.

    At a fork the camera stack follows the approved route, like the vision
    stack does with its map-guided mode.
    """
    graph = dmap.graph
    lanes = [k for k, v in graph.lanes.items() if v.road in VISION_ROADS]
    mine = [k for k in lanes if k in route]
    try:
        lane_id, s, off = graph.locate(pose[:2], mine or lanes, heading=pose[2])
        if off > 0.06 and mine:
            lane_id, s, off = graph.locate(pose[:2], lanes, heading=pose[2])
    except ValueError:
        return None
    if off > 0.1:
        return None
    lane = graph.lanes[lane_id]
    pts = []
    bias = rng.gauss(0.0, n.lane_bias_m)
    k = n.lane_near
    while k <= n.lane_far + 1e-9:
        here, at = lane, s + k
        if at > lane.length:
            nxt = [x for x in lane.successors if graph.lanes[x].road in VISION_ROADS]
            nxt = sorted(nxt, key=lambda x: x not in route)
            if not nxt:
                break
            here, at = graph.lanes[nxt[0]], at - lane.length
        x, y, yaw = here.at(at)
        e = bias + rng.gauss(0.0, n.lane_point_m)
        pts.append((x - e * math.sin(yaw), y + e * math.cos(yaw)))
        k += 0.017
    return pts if len(pts) >= 3 else None


def _box(pose: Pose) -> list[tuple[Point, Point]]:
    hx, hy = LENGTH / 2, WIDTH / 2
    c = [apply(pose, p) for p in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
    return list(zip(c, c[1:] + c[:1], strict=True))


def scan(pose: Pose, others: list[Pose], rng: random.Random, n: Noise) -> list[Point]:
    """Base frame hits on other cars, 1 degree rays, 3 m range."""
    edges = [e for o in others if math.dist(o[:2], pose[:2]) < 3.2 for e in _box(o)]
    if not edges:
        return []
    out = []
    ox, oy = pose[0], pose[1]
    for i in range(360):
        a = pose[2] + math.radians(i)
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for (ax, ay), (bx, by) in edges:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((ax - ox) * ey - (ay - oy) * ex) / den
            u = ((ax - ox) * dy - (ay - oy) * dx) / den
            if 0 < t < best and 0 <= u <= 1:
                best = t
        if best < 3.0:
            r = best + rng.gauss(0.0, n.scan_m)
            out.append((r * math.cos(math.radians(i)), r * math.sin(math.radians(i))))
    return out


def too_close(me: Pose, other: Pose, path: Polyline, gap: float = 0.10) -> bool:
    """Scripted cars: another car in my path closer than gap bumper to bumper."""
    rel = compose(inverse(me), other)[:2]
    if rel[0] <= 0 or rel[0] > 0.6:
        return False
    s, off = path.project(rel, -0.1, 0.8)
    s0, _ = path.project((0.0, 0.0), -0.1, 0.3)
    return abs(off) < 0.1 and s - s0 - LENGTH < gap + 0.03
