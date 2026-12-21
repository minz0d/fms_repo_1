"""Measured facial geometry; coordinates and distances are millimetres."""

from typing import Any

import cv2
import numpy as np


def triangulate_dense(
    cal: Any,
    left: Any,
    right: Any,
    image_size: Any,
    max_epi: float = 3.0,
    max_reprojection: float = 2.5,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    left, right = (np.asarray(left, np.float64), np.asarray(right, np.float64))
    if left.shape != right.shape or left.ndim != 2 or left.shape[1] != 2:
        raise ValueError('Need matching Nx2 image coordinates')
    n = len(left)
    xyz = np.full((n, 3), np.nan)
    valid = np.zeros(n, bool)
    epipolar = np.full(n, np.inf)
    reprojection = np.full(n, np.inf)
    bounds = np.asarray(image_size)
    in_bounds = (
        np.isfinite(left).all(1)
        & np.isfinite(right).all(1)
        & (left >= 0).all(1)
        & (right >= 0).all(1)
        & (left < bounds).all(1)
        & (right < bounds).all(1)
    )
    indices = np.flatnonzero(in_bounds)
    if not len(indices):
        return (xyz, valid, epipolar, reprojection)
    left_pixels, r = (left[indices], right[indices])
    k1, k2, d1, d2, rot, t = [cal[k] for k in ('K1', 'K2', 'D1', 'D2', 'R', 'T')]
    ul = cv2.undistortPoints(left_pixels[:, None], k1, d1).reshape(-1, 2)
    ur = cv2.undistortPoints(r[:, None], k2, d2).reshape(-1, 2)
    hom = cv2.triangulatePoints(
        np.c_[np.eye(3), np.zeros(3)], np.c_[rot, t], ul.T, ur.T
    ).T
    good_h = np.isfinite(hom).all(1) & (np.abs(hom[:, 3]) > 1e-10)
    measured = np.full((len(left_pixels), 3), np.nan)
    measured[good_h] = hom[good_h, :3] / hom[good_h, 3:4]
    xyz[indices] = measured
    right_xyz = measured @ rot.T + t.reshape(1, 3)
    depth_ok = (
        good_h
        & (measured[:, 2] > 150)
        & (measured[:, 2] < 2500)
        & (right_xyz[:, 2] > 0)
    )
    a = cv2.undistortPoints(left_pixels[:, None], k1, d1, P=k1).reshape(-1, 2)
    b = cv2.undistortPoints(r[:, None], k2, d2, P=k2).reshape(-1, 2)
    ah, bh = (np.c_[a, np.ones(len(a))], np.c_[b, np.ones(len(b))])
    lb, la = (ah @ cal['F'].T, bh @ cal['F'])
    residual = np.abs(np.sum(bh * lb, axis=1))
    epi = (
        0.5
        * residual
        * (
            1 / np.maximum(np.linalg.norm(la[:, :2], axis=1), 1e-12)
            + 1 / np.maximum(np.linalg.norm(lb[:, :2], axis=1), 1e-12)
        )
    )
    epipolar[indices] = epi
    good_indices = np.flatnonzero(depth_ok)
    if len(good_indices):
        pts = measured[good_indices]
        pl = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), k1, d1)[0].reshape(-1, 2)
        pr = cv2.projectPoints(pts, cv2.Rodrigues(rot)[0], t, k2, d2)[0].reshape(-1, 2)
        error = np.maximum(
            np.linalg.norm(pl - left_pixels[good_indices], axis=1),
            np.linalg.norm(pr - r[good_indices], axis=1),
        )
        reprojection[indices[good_indices]] = error
    valid = (
        in_bounds
        & np.isfinite(xyz).all(1)
        & (epipolar <= max_epi)
        & (reprojection <= max_reprojection)
    )
    return (xyz, valid, epipolar, reprojection)
