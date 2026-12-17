"""The road's edge line, seen from the road, as a lane centre guess.

In a tight corner the low camera loses the inner line and the vision stack
then reports nothing, while the outer line still crosses the image. Seen from
the robot's side, that line is the first white run above dark road in each
image column. Its near edge on the ground, shifted half a lane towards the
robot, is a centre line to follow until the vision has both lines again.
Units: metres, base frame (x forward, y left).
"""

from __future__ import annotations

import math

import cv2
import numpy as np

from amode_drive.geometry import Point, offset
from amode_drive.stopline import Ground

ROAD_V, ROAD_S = 150, 80  # Road: dark grey (carpet and lines are brighter).
WHITE_V, WHITE_S = 215, 70  # Line paint: bright and nearly grey.


def edge_points(img: np.ndarray, ground: Ground, step: int = 8) -> list[Point]:
    """Near edges of white runs right above dark road, one per column."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2HSV)
    sat, val = hsv[:, :, 1].astype(int), hsv[:, :, 2].astype(int)
    white = (val > WHITE_V) & (sat < WHITE_S)
    road = (val < ROAD_V) & (sat < ROAD_S)  # Coloured toys are not road.
    top = min(ground.horizon + 12, img.shape[0] - 1)
    out = []
    for u in range(step // 2, img.shape[1], step):
        col_w, col_r = white[top:, u], road[top:, u]
        rows = np.flatnonzero(col_w[:-4] & col_r[4:])  # White with road 4 px below.
        if rows.size:
            p = ground.point(u, top + rows.max() + 0.5)  # Nearest such edge.
            if p:
                out.append(p)
    return out


def chain(pts: list[Point], gap: float = 0.06) -> list[Point]:
    """Longest run of neighbouring points (columns are in image order)."""
    best: list[Point] = []
    run: list[Point] = []
    for p in pts:
        if run and math.dist(run[-1], p) > gap:
            best, run = max(best, run, key=len), []
        run.append(p)
    return max(best, run, key=len)


def fit(line: list[Point], deg: int = 2) -> list[Point]:
    """One smooth curve through the line (x and y over arc length)."""
    p = np.asarray(line)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    out = [np.polyval(np.polyfit(s, p[:, i], deg), s) for i in (0, 1)]
    return [(float(x), float(y)) for x, y in zip(*out, strict=True)]


def centre_guess(
    img: np.ndarray,
    ground: Ground,
    shift: float = 0.08,
    reach: float = 0.7,
    min_len: float = 0.15,
) -> tuple[list[Point], list[Point]] | None:
    """(edge line, centre guess) in base frame, from the robot's end on."""
    pts = [p for p in edge_points(img, ground) if math.hypot(*p) <= reach]
    line = chain(pts)
    if len(line) < 4 or math.dist(line[0], line[-1]) < min_len:
        return None
    ends = math.hypot(*line[0]), math.hypot(*line[-1])
    if min(ends) > min(math.hypot(*p) for p in line) + 0.02:
        return None  # Nearest in the middle: a line across the way, not an edge.
    if ends[1] < ends[0]:
        line.reverse()
    line = fit(line)  # Per-point normals of a jagged line make a wavy path.
    (ax, ay), (bx, by) = line[0], line[min(3, len(line) - 1)]
    robot_left = (bx - ax) * (0.0 - ay) - (by - ay) * (0.0 - ax) > 0
    return line, offset(line, shift if robot_left else -shift)
