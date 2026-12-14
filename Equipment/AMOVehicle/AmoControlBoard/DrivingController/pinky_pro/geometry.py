"""Calibrated pixel projection, independent paint tracking and metric lane curves."""

import math
from dataclasses import dataclass, field
from enum import IntEnum

import cv2
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree


class Source(IntEnum):
    OBSERVED = 1
    TEMPORAL_PREDICTED = 2
    WIDTH_INFERRED = 3
    MAP_GUIDED = 4


@dataclass
class Curve:
    points: np.ndarray = field(default_factory=lambda: np.empty((0, 2)))
    sources: np.ndarray = field(default_factory=lambda: np.empty(0, np.uint8))
    ages: np.ndarray = field(default_factory=lambda: np.empty(0))
    confidence: float = 0.0

    def __post_init__(self):
        if self.points.shape != (len(self.ages), 2) or len(self.sources) != len(
            self.ages
        ):
            raise ValueError('Curve points, sources and ages must be aligned')
        if (
            not np.isfinite(self.points).all()
            or not np.isfinite(self.ages).all()
            or np.any(self.ages < 0.0)
        ):
            raise ValueError('Invalid metric curve')

    @property
    def valid(self):
        return len(self.points) >= 3


def stations(points):
    return np.r_[0.0, np.linalg.norm(np.diff(points, axis=0), axis=1).cumsum()]


def smooth_polyline(points, spacing=0.022, deviation=0.008, smooth=True):
    points = np.asarray(points, float)
    if len(points) < 3:
        return np.empty((0, 2))
    points = points[
        np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.003]
    ]
    if len(points) < 3:
        return np.empty((0, 2))
    if smooth and len(points) >= 5:
        filtered = points.copy()
        filtered[1:-1] = (points[:-2] + 2 * points[1:-1] + points[2:]) / 4
        delta = filtered - points
        points += (
            delta
            * np.minimum(
                1.0, deviation / np.maximum(1e-9, np.linalg.norm(delta, axis=1))
            )[:, None]
        )
    distance = stations(points)
    if distance[-1] < 0.045:
        return np.empty((0, 2))
    sample = np.linspace(
        0.0, distance[-1], max(3, math.ceil(distance[-1] / spacing) + 1)
    )
    linear = np.column_stack([np.interp(sample, distance, axis) for axis in points.T])
    if not smooth:
        return linear
    fitted = CubicSpline(distance, points, bc_type='natural')(sample)
    return np.where(
        (np.linalg.norm(fitted - linear, axis=1) <= deviation)[:, None], fitted, linear
    )


class GroundProjection:
    """Homography on undistorted pixels, from calibrated optical-to-base extrinsics."""

    def __init__(self, intrinsic, optical_to_base, distortion, size, calibration_id):
        self.k = np.asarray(intrinsic, float).reshape(3, 3)
        self.mount = np.asarray(optical_to_base, float).reshape(4, 4)
        self.distortion = np.asarray(distortion, float)
        self.size = tuple(size)
        self.id = str(calibration_id)
        if (
            not np.isfinite(self.k).all()
            or not np.isfinite(self.mount).all()
            or self.mount[2, 3] <= 0
            or min(self.size) <= 0
            or not self.id
        ):
            raise ValueError('Invalid camera calibration')
        base_to_optical = np.linalg.inv(self.mount)
        self.ground_to_image = self.k @ base_to_optical[:3, [0, 1, 3]]
        self.image_to_ground = np.linalg.inv(self.ground_to_image)

    def project(self, pixels):
        p = np.asarray(pixels, float).reshape(-1, 2)
        if not len(p):
            return p, np.zeros(0, bool)
        if np.any(self.distortion):
            p = cv2.undistortPoints(
                p.reshape(-1, 1, 2), self.k, self.distortion, P=self.k
            ).reshape(-1, 2)
        ground = np.column_stack((p, np.ones(len(p)))) @ self.image_to_ground.T
        keep = ground[:, 2] > 1e-8
        coords = np.full((len(ground), 2), np.nan)
        coords[keep] = ground[keep, :2] / ground[keep, 2, None]
        keep &= (
            (coords[:, 0] >= 0.018)
            & (coords[:, 0] <= 0.65)
            & (np.abs(coords[:, 1]) <= 0.48)
        )
        return coords[keep], keep

    def pixels(self, xy):
        if np.any(self.distortion):
            transform = np.linalg.inv(self.mount)
            xyz = np.column_stack((xy, np.zeros(len(xy))))
            rotation = cv2.Rodrigues(transform[:3, :3])[0]
            image = cv2.projectPoints(
                xyz, rotation, transform[:3, 3], self.k, self.distortion
            )[0]
            return image.reshape(-1, 2)
        p = np.column_stack((xy, np.ones(len(xy)))) @ self.ground_to_image.T
        return p[:, :2] / np.maximum(p[:, 2, None], 1e-8)


def find_boundary(cloud, seed_y, prior=None, smooth=True, max_start=0.155):
    """Trace nearby lateral clusters from near to far, then sample by arc length."""
    found = []
    gradient = 0.0
    last_x = None
    idx = np.floor(cloud[:, 0] / 0.012).astype(int)
    for station in range(2, 41):
        x = (station + 0.5) * 0.012
        choices = cloud[idx == station]
        if not len(choices):
            if found and x - last_x > 0.106:
                break
            continue
        y = np.sort(choices[:, 1])
        clusters = np.split(y, np.flatnonzero(np.diff(y) > 0.009) + 1)
        candidates = [
            np.median(c)
            for c in clusters
            if (len(c) >= 2 or x < 0.24) and np.ptp(c) < 0.031
        ]
        if not candidates:
            continue
        if found:
            expected = found[-1][1] + gradient * (x - last_x)
            tolerance = 0.020 + 0.47 * (x - last_x)
        else:
            if x > max_start:
                break
            expected = seed_y
            if prior is not None and len(prior) >= 3:
                near = int(np.argmin(abs(prior[:, 0] - x)))
                if abs(prior[near, 0] - x) < 0.045:
                    expected = prior[near, 1]
            tolerance = 0.065
        candidate = min(candidates, key=lambda v: abs(v - expected))
        if abs(candidate - expected) > tolerance:
            continue
        if found:
            gradient = float(
                np.clip(
                    0.50 * gradient + 0.50 * (candidate - found[-1][1]) / (x - last_x),
                    -2.8,
                    2.8,
                )
            )
        found.append((x, candidate))
        last_x = x
    raw = np.asarray(found, float).reshape(-1, 2)
    if len(raw) < 4 or np.ptp(raw[:, 0]) < 0.047:
        return Curve()
    fitted = smooth_polyline(raw, smooth=smooth)
    if not len(fitted):
        return Curve()
    # Keep only directly supported samples; do not report interpolated paint
    # in a dashed gap as observed.
    observed = cKDTree(raw).query(fitted)[0] <= 0.013
    age = np.zeros(len(fitted))
    return Curve(
        fitted,
        np.where(observed, Source.OBSERVED, Source.WIDTH_INFERRED),
        age,
        float(min(0.97, 0.58 + np.ptp(raw[:, 0]))),
    )
