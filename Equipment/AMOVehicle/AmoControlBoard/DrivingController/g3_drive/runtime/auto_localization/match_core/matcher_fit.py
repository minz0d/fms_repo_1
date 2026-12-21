"""Fresh scan/pose consistency and visibility checks, independent of ROS."""

import math

import numpy as np

LIMITS = {
    'known_endpoint_fraction': 0.80,
    'matched_endpoint_fraction': 0.65,
    'score_m': 0.025,
    'clear_ray_fraction': 0.65,
    'occluded_ray_fraction': 0.35,
}


def observations(points, origin, maximum=180):
    p, o = np.asarray(points, dtype=float), np.asarray(origin, dtype=float)
    if (
        p.ndim != 2
        or p.shape[1] != 2
        or len(p) < 45
        or o.shape != (2,)
        or not np.isfinite(p).all()
        or not np.isfinite(o).all()
    ):
        raise ValueError('insufficient_finite_scan_returns')
    angle = np.arctan2(p[:, 1] - o[1], p[:, 0] - o[0])
    if len(np.unique(np.floor((angle + math.pi) / (math.pi / 6)))) < 5:
        raise ValueError('insufficient_scan_angular_coverage')
    p = p[np.argsort(angle)]
    if len(p) > maximum:
        p = p[np.linspace(0, len(p) - 1, maximum).astype(int)]
    return p, o


def metrics(model, pose, points, origin):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    rotation = np.array([[c, s], [-s, c]])
    end = points @ rotation + pose[:2]
    begin = origin @ rotation + pose[:2]
    d, known = model.endpoints(end[:, 0], end[:, 1])
    vectors = end - begin
    lengths = np.linalg.norm(vectors, axis=1)
    steps = max(2, math.ceil(float(lengths.max()) / model.resolution))
    fractions = np.arange(1, steps + 1) / steps
    valid = fractions[None, :] * lengths[:, None] < lengths[:, None] - 0.03
    samples = begin[None, None, :] + vectors[:, None, :] * fractions[None, :, None]
    inside, cells = model.cells(samples[:, :, 0], samples[:, :, 1])
    blocked = np.any(valid & inside & (cells == 100), axis=1)
    unknown = np.any(valid & (~inside | (cells < 0)), axis=1)
    # A bounded transverse quantization tolerance never clears unknown rays.
    ids = np.flatnonzero(blocked & ~unknown & known & (d <= 0.03) & (lengths > 0.03))
    margin = min(0.015, model.resolution / math.sqrt(2))
    tolerated = np.zeros(len(points), dtype=bool)
    if len(ids):
        normal = (
            np.column_stack([-vectors[ids, 1], vectors[ids, 0]]) / lengths[ids, None]
        )
        for sign in [-1, 1]:
            shift = normal * sign * margin
            shifted = samples[ids] + shift[:, None, :]
            ok, values = model.cells(shifted[:, :, 0], shifted[:, :, 1])
            free = ~np.any(valid[ids] & (~ok | (values != 0)), axis=1)
            shifted_end = end[ids] + shift
            dist, seen = model.endpoints(shifted_end[:, 0], shifted_end[:, 1])
            tolerated[ids] |= free & seen & (dist <= 0.03)
    blocked &= ~tolerated
    count = max(1, math.ceil(len(points) * 0.85))
    return {
        'score_m': float(
            np.partition(np.minimum(d, 0.12), count - 1)[:count].mean()
            + 0.12 * (1 - known.mean())
        ),
        'known_endpoint_fraction': float(known.mean()),
        'matched_endpoint_fraction': float(np.mean(known & (d <= 0.03))),
        'clear_ray_fraction': float(np.mean(~blocked & ~unknown)),
        'occluded_ray_fraction': float(blocked.mean()),
        'unknown_ray_fraction': float(unknown.mean()),
    }


def validate_pose_fit(model, points, pose_world, origin=(0, 0)):
    try:
        p, o = observations(points, origin)
        pose = np.asarray(pose_world, dtype=float)
        if pose.shape != (3,) or not np.isfinite(pose).all():
            raise ValueError('invalid_pose')
        local = model.local(pose)
        if not model.clear(local[None, :])[0]:
            raise ValueError('localization_footprint_not_known_free')
        result = metrics(model, local, p, o)
        failed = [
            key
            for key in [
                'known_endpoint_fraction',
                'matched_endpoint_fraction',
                'clear_ray_fraction',
            ]
            if result[key] < LIMITS[key]
        ]
        failed += [
            key
            for key in ['score_m', 'occluded_ray_fraction']
            if result[key] > LIMITS[key] or not math.isfinite(result[key])
        ]
        return dict(
            result,
            accepted=not failed,
            rejected_checks=failed,
            reason='scan_pose_fit_valid'
            if not failed
            else 'scan_pose_fit_insufficient',
        )
    except (ValueError, IndexError, TypeError) as error:
        return {'accepted': False, 'reason': str(error)}


def validate_tracking_pose_fit(
    model, points, pose_world, origin=(0, 0), validator=validate_pose_fit
):
    """Tolerate modest changed occlusion only with strong tracking endpoints.

    The caller still supplies the normal validator, including manual-mode
    exclusions. Global search continues using validate_pose_fit directly.
    Footprint failures and every non-ray rejection remain blocking.
    """
    result = validator(model, points, pose_world, origin)
    if result.get('accepted') is not False:
        return result
    if result.get('reason') != 'scan_pose_fit_insufficient':
        return result
    rejected = result.get('rejected_checks')
    if not isinstance(rejected, (list, tuple)) or not rejected:
        return result
    if any(key not in ('clear_ray_fraction', 'occluded_ray_fraction') for key in rejected):
        return result
    keys = (
        'known_endpoint_fraction', 'matched_endpoint_fraction', 'score_m',
        'unknown_ray_fraction', 'clear_ray_fraction', 'occluded_ray_fraction',
    )
    try:
        values = [result[key] for key in keys]
        if any(isinstance(value, bool) or not math.isfinite(value) for value in values):
            return result
        known, matched, score, unknown, clear, occluded = values
        if not (
            0.90 <= known <= 1.0
            and 0.80 <= matched <= 1.0
            and 0.0 <= score <= 0.02
            and 0.0 <= unknown <= 0.10
            and 0.60 <= clear <= 1.0
            and 0.0 <= occluded <= 0.40
        ):
            return result
    except (KeyError, TypeError, ValueError):
        return result
    return dict(
        result,
        accepted=True,
        rejected_checks=[],
        reason='scan_pose_fit_valid_with_occlusion_tolerance',
        ray_policy='tracking_strong_endpoints_clear_0.60_occluded_0.40',
    )
