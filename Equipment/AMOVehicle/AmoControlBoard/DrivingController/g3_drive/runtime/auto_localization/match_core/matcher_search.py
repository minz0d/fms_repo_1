"""Complete coarse-to-fine global search with explicit ambiguity rejection."""

import math
import time

import numpy as np

from .matcher_coarse import competitive_modes
from .matcher_fit import metrics, observations, validate_pose_fit
from .matcher_map import Deadline, MapModel, wrap


def distinct(poses, scores, maximum=16, distance=0.10, angle=math.pi / 15):
    picked = []
    for i in np.argsort(scores):
        if not math.isfinite(float(scores[i])):
            continue
        p = poses[i]
        if all(
            np.linalg.norm(p[:2] - old[:2]) > distance
            or abs(wrap(p[2] - old[2])) > angle
            for old, _ in picked
        ):
            picked.append((p.copy(), float(scores[i])))
            if len(picked) >= maximum:
                break
    return picked


def refine(model, seeds, points, offsets, angles, deadline):
    dx, dy, da = np.meshgrid(offsets, offsets, angles, indexing='ij')
    delta = np.column_stack([dx.ravel(), dy.ravel(), da.ravel()])
    out = []
    for seed, _ in seeds:
        choices = seed + delta
        score = model.score(choices, points, deadline)
        i = int(np.argmin(score))
        out.append((choices[i], float(score[i])))
    return distinct(
        np.asarray([p for p, _ in out]),
        np.asarray([v for _, v in out]),
        maximum=len(seeds),
    )


def match_global_pose(points, grid=None, *, model=None, origin=(0, 0), budget_s=15):
    result = {
        'accepted': False,
        'pose': None,
        'search_complete': False,
        'modes': [],
        'global_uniqueness_proven': False,
        'search_scope': 'discrete_coarse_grid_and_retained_refinements',
    }
    started = time.monotonic()
    try:
        if not math.isfinite(budget_s) or not 1 <= budget_s <= 60:
            raise ValueError('invalid_global_search_budget')
        deadline = started + budget_s
        p, o = observations(points, origin, maximum=180)
        if model is None:
            model = MapModel(grid)
        stride = max(1, round(0.08 / model.resolution))
        iy, ix = np.meshgrid(
            np.arange(0, model.height, stride),
            np.arange(0, model.width, stride),
            indexing='ij',
        )
        xy = np.column_stack([ix.ravel() + 0.5, iy.ravel() + 0.5]) * model.resolution
        keep = model.clear(np.column_stack([xy, np.zeros(len(xy))]))
        xy = xy[keep]
        if not len(xy):
            raise ValueError('no_coarse_free_footprint')
        seeds, audit = competitive_modes(model, xy, p, deadline, distinct)
        result.update(audit)
        if not seeds:
            raise ValueError('no_pose_candidate')
        modes = refine(
            model,
            seeds,
            p,
            np.arange(-0.06, 0.06001, 0.02),
            np.radians(np.arange(-8, 8.001, 2)),
            deadline,
        )
        modes = refine(
            model,
            modes,
            p,
            np.arange(-0.018, 0.018001, 0.006),
            np.radians(np.arange(-1.5, 1.5001, 0.5)),
            deadline,
        )
        checked = []
        for pose, _ in modes:
            if time.monotonic() > deadline:
                raise Deadline()
            fit = metrics(model, pose, p, o)
            rank = (
                fit['score_m']
                + 0.05 * fit['occluded_ray_fraction']
                + 0.025 * fit['unknown_ray_fraction']
            )
            checked.append((rank, pose, fit))
        checked.sort(key=lambda row: row[0])
        if not checked:
            raise ValueError('no_refined_candidate')
        result['modes'] = [
            {'pose': model.world(pose), 'rank_m': float(rank), **fit}
            for rank, pose, fit in checked[:8]
        ]
        rank, pose, _ = checked[0]
        result['pose'] = model.world(pose)
        fit = validate_pose_fit(model, p, result['pose'], o)
        gap = float(checked[1][0] - rank) if len(checked) > 1 else None
        ambiguous = gap is not None and gap < 0.004
        result.update(fit, search_complete=True, score_gap_m=gap, ambiguous=ambiguous)
        result['accepted'] = fit['accepted'] and not ambiguous
        result['reason'] = (
            'ambiguous_distant_pose_modes' if ambiguous else fit['reason']
        )
        if time.monotonic() > deadline:
            raise Deadline()
    except Deadline:
        result.update(
            accepted=False,
            pose=None,
            search_complete=False,
            reason='global_search_time_budget_exceeded',
        )
    except (ValueError, IndexError, TypeError) as error:
        result.update(accepted=False, pose=None, reason=str(error))
    result['elapsed_s'] = time.monotonic() - started
    return result
