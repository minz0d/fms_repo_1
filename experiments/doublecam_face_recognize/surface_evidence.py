"""Measured facial geometry; coordinates and distances are millimetres."""

from typing import Any

import numpy as np

from face_regions import EVIDENCE_THRESHOLDS


def geometry_evidence(surface: Any) -> str:
    """Exploratory shape hint. No identity, operator label or LIVE/PASS input."""
    if not surface or surface.get('status') != 'HEIGHTS_AVAILABLE':
        return 'NO_RELIABLE_EVIDENCE'
    keys = [
        'tip_minus_brow_L',
        'tip_minus_brow_R',
        'tip_minus_cheek_L',
        'tip_minus_cheek_R',
        'tip_minus_chin_tip',
    ]
    values = [surface['delta_h_mm'].get(k) for k in keys]
    values = [abs(v) for v in values if v is not None and np.isfinite(v)]
    rms = surface.get('surface_nonplanarity_rms_mm')
    span = surface.get('surface_relief_p05_p95_mm')
    if len(values) < 3 or rms is None or span is None:
        return 'NO_RELIABLE_EVIDENCE'
    t = EVIDENCE_THRESHOLDS
    if (
        rms <= t['flat_rms_max_mm']
        and span <= t['flat_relief_max_mm']
        and np.median(values) <= t['flat_median_abs_delta_max_mm']
        and max(values) <= t['flat_max_abs_delta_max_mm']
    ):
        return 'FLAT_SURFACE_SUSPECT'
    if (
        rms >= t['nonplanar_rms_min_mm']
        and span >= t['nonplanar_relief_min_mm']
        and np.median(values) >= t['nonplanar_median_abs_delta_min_mm']
    ):
        return 'NONPLANAR_SURFACE_EVIDENCE'
    return 'UNCERTAIN_GEOMETRY'
