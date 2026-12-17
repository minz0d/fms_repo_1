"""Retain competitive coarse modes without a silent per-yaw candidate cap."""

import math

import numpy as np


def competitive_modes(model, xy, points, deadline, selector, capacity=256):
    poses, scores = [], []
    for yaw in np.linspace(-math.pi, math.pi, 36, endpoint=False):
        candidates = np.column_stack([xy, np.full(len(xy), yaw)])
        score = model.score(candidates, points, deadline)
        finite = np.isfinite(score)
        poses.append(candidates[finite])
        scores.append(score[finite])
    poses, scores = np.concatenate(poses), np.concatenate(scores)
    if not len(scores):
        raise ValueError('no_finite_coarse_candidate')
    cutoff = float(scores.min()) + 0.035
    competitive = scores <= cutoff
    modes = selector(
        poses[competitive],
        scores[competitive],
        maximum=capacity + 1,
        distance=0.12,
        angle=math.radians(15),
    )
    if len(modes) > capacity:
        raise ValueError('competitive_global_modes_exceed_capacity')
    return modes, {
        'coarse_pose_count': len(xy) * 36,
        'coarse_competitive_pose_count': int(competitive.sum()),
        'coarse_mode_count': len(modes),
        'coarse_mode_capacity': capacity,
        'coarse_competition_cutoff_m': cutoff,
        'coarse_competition_margin_m': 0.035,
        'candidate_capacity_truncated': False,
    }
