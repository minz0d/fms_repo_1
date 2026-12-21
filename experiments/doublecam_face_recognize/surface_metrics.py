"""Measured facial geometry; coordinates and distances are millimetres."""

from typing import Any

import numpy as np

from face_regions import ANCHORS, GROUPS, MEASUREMENT_IDS, NOSE_PROFILE, TARGETS


def summarize_surface(
    xyz: Any, valid: Any, camera_midpoint: Any = None
) -> dict[str, Any]:
    xyz, valid = np.asarray(xyz, np.float64), np.asarray(valid, bool)
    groups, counts = {}, {}
    for name, ids in GROUPS.items():
        ids = np.asarray(ids)
        usable = ids[valid[ids] & np.isfinite(xyz[ids]).all(1)]
        counts[name] = int(len(usable))
        # A group needs at least half its anchors; individual tip points need themselves.
        groups[name] = (
            xyz[usable].mean(0)
            if len(usable) >= max(1, int(np.ceil(len(ids) / 2)))
            else None
        )
    anchor_names = [name for name in ANCHORS if groups[name] is not None]
    result = {
        'status': 'INSUFFICIENT_REFERENCE_POINTS',
        'region_valid_counts': counts,
        'region_xyz_mm': {
            name: p.tolist() if p is not None else None for name, p in groups.items()
        },
        'delta_h_mm': {f'tip_minus_{name}': None for name in TARGETS},
        'normal_outward': None,
        'reference_center_mm': None,
        'normal_uncertainty_ratio': None,
        'surface_nonplanarity_rms_mm': None,
        'surface_relief_p05_p95_mm': None,
        'nose_profile_height_mm': {},
        'point_count': int(valid.sum()),
    }
    result['reference_region_count'] = len(anchor_names)
    # Four noncollinear region means give an overdetermined plane. Keep regional
    # N/A values rather than discarding otherwise usable measurements of the face.
    if len(anchor_names) < 4:
        return result
    if (
        not any(n.startswith(('brow', 'eye')) for n in anchor_names)
        or not any(n.startswith('cheek') for n in anchor_names)
        or not any(n.startswith(('jaw', 'chin')) for n in anchor_names)
    ):
        return result
    anchors = np.array([groups[n] for n in anchor_names])
    center = anchors.mean(0)
    _, singular, vt = np.linalg.svd(anchors - center, full_matrices=False)
    if singular[1] < 10:
        result['status'] = 'DEGENERATE_FACE_REFERENCE'
        return result
    normal = vt[-1]
    camera_midpoint = (
        np.zeros(3) if camera_midpoint is None else np.asarray(camera_midpoint)
    )
    if normal @ (camera_midpoint - center) < 0:
        normal = -normal
    # The sign is geometric, not forced positive by an assumed human nose shape.
    result['normal_outward'] = normal.tolist()
    result['reference_center_mm'] = center.tolist()
    result['normal_uncertainty_ratio'] = float(singular[-1] / singular[1])
    tip = groups['nose_tip']
    for name in TARGETS:
        if tip is not None and groups[name] is not None:
            result['delta_h_mm'][f'tip_minus_{name}'] = float(
                (tip - groups[name]) @ normal
            )
    for name in ('brow', 'cheek', 'jaw'):
        available = [
            result['delta_h_mm'][f'tip_minus_{name}_{side}'] for side in ('L', 'R')
        ]
        result['delta_h_mm'][f'tip_minus_{name}_mean'] = (
            float(np.mean(available)) if all(v is not None for v in available) else None
        )
    measured_ids = np.array(MEASUREMENT_IDS)
    measured_ids = measured_ids[valid[measured_ids]]
    if len(measured_ids) >= 6:
        pts = xyz[measured_ids]
        c = pts.mean(0)
        flat_normal = np.linalg.svd(pts - c, full_matrices=False)[2][-1]
        residual = (pts - c) @ flat_normal
        result['surface_nonplanarity_rms_mm'] = float(np.sqrt(np.mean(residual**2)))
        heights = (pts - center) @ normal
        result['surface_relief_p05_p95_mm'] = float(
            np.percentile(heights, 95) - np.percentile(heights, 5)
        )
    for i in NOSE_PROFILE:
        result['nose_profile_height_mm'][str(i)] = (
            float((xyz[i] - center) @ normal) if valid[i] else None
        )
    result['status'] = 'HEIGHTS_AVAILABLE' if tip is not None else 'NOSE_TIP_UNRELIABLE'
    return result
