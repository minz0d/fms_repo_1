"""Korean stereo demo rendering and selection adapter."""

from typing import Any

import numpy as np


def choose_face(
    frame: Any, candidates: Any, identity: Any, template: Any, threshold: float
) -> tuple[np.ndarray | None, float | None, str, int]:
    """Prefer a registered-identity match over a larger background face."""
    if not candidates:
        return None, None, 'NO_FACE', 0
    height, width = frame.shape[:2]
    scored = []
    for points in candidates:
        minimum = points.min(0)
        maximum = points.max(0)
        margin = (maximum - minimum) * 0.18
        lo = np.maximum(np.floor(minimum - margin).astype(int), 0)
        hi = np.minimum(np.ceil(maximum + margin).astype(int), [width, height])
        if np.any(hi <= lo):
            scored.append((None, points, 'FACE_CLIPPED'))
            continue
        feature, _, quality = identity.extract(frame[lo[1] : hi[1], lo[0] : hi[0]])
        score = float(feature @ template) if feature is not None else None
        scored.append((score, points, quality))
    matches = [p for p in scored if p[0] is not None and p[0] >= threshold]
    selected = (
        max(matches, key=lambda p: p[0])
        if matches
        else max(scored, key=lambda p: float(np.prod(np.ptp(p[1], axis=0))))
    )
    score, points, quality = selected
    return points, score, quality, len(candidates)
