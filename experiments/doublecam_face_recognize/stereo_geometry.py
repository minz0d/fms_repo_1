"""stereo geometry adapter for the local stereo experiment."""

from typing import Any

import cv2
import numpy as np


def geometry(cal: Any, left: Any, right: Any) -> tuple[np.ndarray, float, float]:
    """Triangulate measured 2D correspondences; never use predicted landmark z."""
    left = np.asarray(left, np.float64).reshape(-1, 2)
    right = np.asarray(right, np.float64).reshape(-1, 2)
    k1, k2, d1, d2, r, t = [cal[k] for k in ('K1', 'K2', 'D1', 'D2', 'R', 'T')]
    ul = cv2.undistortPoints(left[:, None], k1, d1).reshape(-1, 2)
    ur = cv2.undistortPoints(right[:, None], k2, d2).reshape(-1, 2)
    homogeneous = cv2.triangulatePoints(
        np.c_[np.eye(3), np.zeros(3)], np.c_[r, t], ul.T, ur.T
    ).T
    if np.any(np.abs(homogeneous[:, 3]) < 1e-10):
        raise ValueError('degenerate_triangulation')
    xyz = homogeneous[:, :3] / homogeneous[:, 3:4]
    xyz_right = xyz @ r.T + t.reshape(1, 3)
    if (
        not np.isfinite(xyz).all()
        or np.any(xyz[:, 2] <= 0)
        or np.any(xyz_right[:, 2] <= 0)
    ):
        raise ValueError('invalid_depth')
    pl = cv2.projectPoints(xyz, np.zeros(3), np.zeros(3), k1, d1)[0].reshape(-1, 2)
    pr = cv2.projectPoints(xyz, cv2.Rodrigues(r)[0], t, k2, d2)[0].reshape(-1, 2)
    reproj = np.r_[
        np.linalg.norm(pl - left, axis=1), np.linalg.norm(pr - right, axis=1)
    ]
    # Symmetric epipolar distance in undistorted pixel coordinates.
    a = cv2.undistortPoints(left[:, None], k1, d1, P=k1).reshape(-1, 2)
    b = cv2.undistortPoints(right[:, None], k2, d2, P=k2).reshape(-1, 2)
    ah, bh = np.c_[a, np.ones(len(a))], np.c_[b, np.ones(len(b))]
    line_b, line_a = ah @ cal['F'].T, bh @ cal['F']
    residual = np.abs(np.sum(bh * line_b, axis=1))
    epi = (
        0.5
        * residual
        * (
            1 / np.maximum(np.linalg.norm(line_a[:, :2], axis=1), 1e-12)
            + 1 / np.maximum(np.linalg.norm(line_b[:, :2], axis=1), 1e-12)
        )
    )
    return xyz, float(np.percentile(reproj, 95)), float(np.percentile(epi, 95))


def face_metrics(cal: Any, left: Any, right: Any) -> dict[str, float]:
    xyz, reproj, epi = geometry(cal, left, right)
    rim = xyz[1:]
    center = rim.mean(axis=0)
    normal = np.linalg.svd(rim - center)[2][-1]
    if normal @ (-center) < 0:
        normal = -normal
    nose = float((xyz[0] - center) @ normal)
    all_center = xyz.mean(axis=0)
    all_normal = np.linalg.svd(xyz - all_center)[2][-1]
    planar_rms = float(np.sqrt(np.mean(((xyz - all_center) @ all_normal) ** 2)))
    width = float(np.linalg.norm(xyz[5] - xyz[6]))
    axis = xyz[6] - xyz[5]
    yaw = float(np.degrees(np.arctan2(axis[2], np.hypot(axis[0], axis[1]))))
    cheek_axis = left[6] - left[5]
    cheek_axis /= max(np.linalg.norm(cheek_axis), 1e-9)
    dl = float((left[0] - left[5]) @ cheek_axis)
    dr = float((left[6] - left[0]) @ cheek_axis)
    return {
        'nose_protrusion_mm': nose,
        'nonplanarity_rms_mm': planar_rms,
        'face_width_mm': width,
        'yaw_proxy_deg': yaw,
        'k_2d': (dl - dr) / max(dl + dr, 1e-9),
        'depth_mm': float(np.median(xyz[:, 2])),
        'reprojection_p95_px': reproj,
        'epipolar_p95_px': epi,
    }
