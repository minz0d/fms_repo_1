"""White stop lines in the camera image, as a distance ahead of the robot.

A stop line is a solid white band across the lane: wide, nearly horizontal in
the image, and 2 to 7 cm thick on the ground. Lane dashes, arrows and the
wall above the floor fail one of those tests, and so does a line beside the
robot's path (it must reach across the robot's centre line). Pixels go to the ground with
the robot's camera calibration (the vision stack's YAML: camera_matrix,
distortion_coefficients, optical_to_base). Units: metres, base frame
(x forward, y left), image pixels for rows and columns.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

CROSS_M = 0.03  # A stop line ahead reaches at least this far to both sides.


@dataclass(frozen=True, slots=True)
class StopLine:
    distance: float  # Base origin to the near edge of the line, along x.
    lateral: float  # Sideways offset of the line centre (left positive).
    yaw: float  # Line direction against the base y axis (0: square on).
    thickness: float  # On the ground.
    length: float  # Seen length on the ground.
    rows: tuple[int, int]  # Image rows of the band (top, bottom).


class Ground:
    """Pixels to points on the floor, from a camera calibration."""

    def __init__(self, calib: dict) -> None:
        self.k = np.asarray(calib['camera_matrix'], float)
        self.dist = np.asarray(calib.get('distortion_coefficients', [0] * 5), float)
        t = np.asarray(calib['optical_to_base'], float)
        self.r, self.t = t[:3, :3], t[:3, 3]
        self.size = tuple(int(x) for x in calib.get('image_size', (640, 480)))
        rows = [v for v in range(self.size[1]) if self.point(self.size[0] / 2, v)]
        self.horizon = min(rows) if rows else self.size[1]

    def point(self, u: float, v: float) -> tuple[float, float] | None:
        px = np.array([[[u, v]]], float)
        x, y = cv2.undistortPoints(px, self.k, self.dist)[0, 0]
        ray = self.r @ np.array([x, y, 1.0])
        if ray[2] > -1e-3:  # At or above the horizon.
            return None
        s = -self.t[2] / ray[2]
        p = self.t + s * ray
        return float(p[0]), float(p[1])

    def pixel(self, x: float, y: float) -> tuple[int, int] | None:
        """Image pixel of a floor point (no distortion), or None if behind."""
        c = self.r.T @ (np.array([x, y, 0.0]) - self.t)
        if c[2] <= 1e-6:
            return None
        u, v, _ = self.k @ (c / c[2])
        return int(round(u)), int(round(v))


def _white(img: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = ((hsv[:, :, 1] < 70) & (hsv[:, :, 2] > 150)).astype(np.uint8)
    # Keep horizontal structure only: dashes and arrow stems are narrow.
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((1, 31), np.uint8))


def find(img: np.ndarray, ground: Ground, min_px: int = 150) -> StopLine | None:
    """The nearest stop line in a BGR image, or None."""
    mask = _white(img)
    top = min(ground.horizon + 12, img.shape[0] - 1)
    mask[:top] = 0
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best: StopLine | None = None
    for i in range(1, n):
        x, y, w, h, area = (int(a) for a in stats[i])
        if w < min_px or h < 3:
            continue
        line = _measure(labels == i, ground, x, y, w, h)
        if line and (best is None or line.distance < best.distance):
            best = line
    return best


def _measure(comp, ground: Ground, x, y, w, h) -> StopLine | None:
    cols = np.arange(x, x + w, max(w // 12, 1))
    edges = []
    for u in cols:
        rows = np.flatnonzero(comp[y : y + h, u])
        if rows.size:
            near = ground.point(u, y + rows.max() + 0.5)
            far = ground.point(u, y + rows.min() - 0.5)
            if near and far:
                edges.append((near, far))
    if len(edges) < max(4, 0.8 * len(cols)):  # A solid band, not broken pieces.
        return None
    near = np.array([e[0] for e in edges])
    far = np.array([e[1] for e in edges])
    thick = float(np.median(far[:, 0] - near[:, 0]))
    (a, b), (c, d) = near[0], near[-1]
    length = math.hypot(c - a, d - b)
    yaw = math.atan2(c - a, -(d - b)) if length > 1e-6 else 0.0
    if not (0.015 <= thick <= 0.08 and length >= 0.12 and abs(yaw) < 0.45):
        return None
    if near[:, 1].min() > -CROSS_M or near[:, 1].max() < CROSS_M:
        return None  # Beside the robot's path (a side road's line), not across it.
    mid = near.mean(axis=0)
    slope, ahead = np.polyfit(near[:, 1], near[:, 0], 1)  # Near edge x at y = 0.
    return StopLine(float(ahead), float(mid[1]), yaw, thick, length, (y, y + h - 1))
