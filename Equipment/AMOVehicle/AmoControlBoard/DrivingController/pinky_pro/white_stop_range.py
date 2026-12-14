"""Measure the leading edge of a transverse white mark in a straight camera corridor."""

import math
from dataclasses import dataclass

import cv2
import numpy as np
from settings import LANE_WIDTH_M


@dataclass(frozen=True, slots=True)
class WhiteStopRange:
    distance_m: float
    pixels: tuple[tuple[int, int], tuple[int, int]]
    support: float
    thickness_m: float
    far_distance_m: float | None = None
    width_px: float | None = None
    far_pixels: tuple[tuple[int, int], tuple[int, int]] | None = None


def estimate_white_stop_ranges(
    bgr: np.ndarray,
    projection,
    lateral_center_m: float = 0.0,
    lane_width_m: float = LANE_WIDTH_M,
    *,
    expected_thickness_m: float,
    minimum_m: float | None = None,
) -> tuple[WhiteStopRange, ...]:
    """Measure separate transverse marks using the calibrated path corridor."""
    if (
        bgr.dtype != np.uint8
        or bgr.shape != (projection.size[1], projection.size[0], 3)
        or not math.isfinite(lateral_center_m)
        or not 0.14 <= lane_width_m <= 0.40
    ):
        return ()

    step = 0.0025
    stations = np.arange(0.035, 0.75, step)
    offsets = np.linspace(-0.41 * lane_width_m, 0.41 * lane_width_m, 41)
    x, y = np.meshgrid(stations, offsets + lateral_center_m, indexing='ij')
    xy = np.column_stack((x.ravel(), y.ravel()))
    pixels = projection.pixels(xy)
    front = (
        xy @ projection.ground_to_image[2, :2] + projection.ground_to_image[2, 2]
    ) > 0
    height, width = bgr.shape[:2]
    visible = (
        front
        & np.isfinite(pixels).all(axis=1)
        & ((pixels >= 1) & (pixels < [width - 1, height - 1])).all(axis=1)
    )
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    white = ((hsv[..., 1] <= 82) & (hsv[..., 2] >= 151)).astype(np.uint8) * 255
    grid = np.zeros(len(xy), dtype=bool)
    px, py = np.rint(pixels[visible]).astype(int).T
    grid[visible] = white[py, px] != 0
    grid = grid.reshape(x.shape)

    candidates = []
    for slope in (-0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15):
        sampled = np.arange(len(stations))[:, None] + np.rint(
            slope * offsets / step
        ).astype(int)
        inside = (sampled >= 0) & (sampled < len(stations))
        aligned = grid[np.clip(sampled, 0, len(stations) - 1), np.arange(len(offsets))]
        coverage = (aligned & inside).mean(axis=1)
        painted = np.flatnonzero(coverage >= 0.76)
        for run in np.split(painted, np.flatnonzero(np.diff(painted) > 1) + 1):
            thickness = len(run) * step
            if (
                0.009 <= thickness <= 0.045
                and 0 < run[0] <= run[-1] < len(stations) - 1
            ):
                candidates.append(
                    (float(coverage[run].mean()), run[0], slope, thickness)
                )

    if minimum_m is not None:
        candidates = [
            item for item in candidates if stations[item[1]] - step / 2 >= minimum_m
        ]
    ranges = []

    def rank(item):
        return item[0], item[3], -abs(item[2])

    candidates = [
        item
        for item in candidates
        if expected_thickness_m - 0.010 - 1e-9
        <= item[3]
        <= expected_thickness_m + 0.012 + 1e-9
    ]
    while candidates:
        nearest = min(item[1] for item in candidates)
        group = [item for item in candidates if item[1] <= nearest + 6]
        candidates = [item for item in candidates if item[1] > nearest + 6]
        ranked = sorted(group, key=rank, reverse=True)
        for support, row, slope, thickness in ranked[:3]:
            near = float(stations[row] - step / 2)
            refined = refine_edges(
                white,
                projection,
                lateral_center_m,
                offsets,
                near,
                slope,
                thickness,
                support,
                expected_thickness_m,
            )
            if refined is not None and (
                minimum_m is None or refined.distance_m >= minimum_m - step
            ):
                ranges.append(refined)
                break
    return tuple(ranges)


def edge_pixels(projection, center, offsets, station, slope):
    ends = np.column_stack(
        (station + slope * offsets[[0, -1]], center + offsets[[0, -1]])
    )
    return tuple(map(tuple, np.rint(projection.pixels(ends)).astype(int).tolist()))


def refine_edges(
    white, projection, center, offsets, near, slope, thickness, support, expected
):
    lateral = offsets[4:-4:4]
    positions = np.arange(-0.012, thickness + 0.013, 0.00125)
    x = near + positions[None, :] + slope * lateral[:, None]
    y = np.broadcast_to((center + lateral)[:, None], x.shape)
    pixels = projection.pixels(np.column_stack((x.ravel(), y.ravel()))).reshape(
        *x.shape, 2
    )
    values = cv2.remap(
        white,
        pixels[..., 0].astype(np.float32),
        pixels[..., 1].astype(np.float32),
        cv2.INTER_LINEAR,
    )
    pairs = []
    midpoint = int(np.argmin(abs(positions - thickness / 2)))
    height, width = white.shape
    for offset, points, trace in zip(lateral, pixels, values, strict=True):
        if trace[midpoint] < 128:
            continue
        before = np.flatnonzero(trace[:midpoint] < 128)
        after = np.flatnonzero(trace[midpoint + 1 :] < 128)
        if not len(before) or not len(after):
            continue
        edges = []
        for left in (int(before[-1]), int(after[0]) + midpoint):
            a, b = float(trace[left]), float(trace[left + 1])
            fraction = (127.5 - a) / (b - a)
            edges.append(points[left] + fraction * (points[left + 1] - points[left]))
        pair = np.asarray(edges)
        visible = (
            np.isfinite(pair).all()
            and (pair >= 2).all()
            and (pair < [width - 2, height - 2]).all()
        )
        if visible:
            pairs.append((offset, pair))
    if len(pairs) < 5:
        return None
    pixel_pairs = np.asarray([pair for _, pair in pairs])
    flat = pixel_pairs.reshape(-1, 2)
    undistorted = cv2.undistortPoints(
        flat.reshape(-1, 1, 2), projection.k, projection.distortion, P=projection.k
    ).reshape(-1, 2)
    ground_h = (
        np.column_stack((undistorted, np.ones(len(flat))))
        @ projection.image_to_ground.T
    )
    if not (ground_h[:, 2] > 1e-8).all():
        return None
    ground_x = (ground_h[:, 0] / ground_h[:, 2]).reshape(-1, 2)
    ground_x -= slope * np.asarray([offset for offset, _ in pairs])[:, None]
    widths = ground_x[:, 1] - ground_x[:, 0]
    consistent = abs(widths - expected) <= 0.011
    if np.count_nonzero(consistent) < 5:
        return None
    measured_near, measured_far = map(float, np.median(ground_x[consistent], axis=0))
    width_m = measured_far - measured_near
    if (
        not expected - 0.008 <= width_m <= expected + 0.010
        or np.median(abs(ground_x[consistent, 0] - measured_near)) > 0.006
    ):
        return None
    width_px = float(
        np.median(
            np.linalg.norm(np.diff(pixel_pairs[consistent], axis=1)[:, 0], axis=1)
        )
    )
    if not 1 <= width_px <= 150 or not 0.04 <= measured_near <= 0.75:
        return None
    return WhiteStopRange(
        measured_near,
        edge_pixels(projection, center, offsets, measured_near, slope),
        support,
        width_m,
        measured_far,
        width_px,
        edge_pixels(projection, center, offsets, measured_far, slope),
    )
