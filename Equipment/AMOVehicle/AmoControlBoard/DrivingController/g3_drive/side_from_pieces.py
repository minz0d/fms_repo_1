"""Assign the junction detector's measured dash centres and principal axes to a lane boundary."""

import math

import numpy as np


# The existing side finder looks for the nearest boundary in this lateral band.
SIDE_MIN, SIDE_MAX = .035, .22
SLOPE_MAX = .28
LINE_TOL = .012
AXIS_ERROR = math.radians(24)
CROSSING = math.radians(8)  # lc2.14: heading gap that marks a crossing, not a parallel row
# GuideFinder accepts individual marks up to 75 mm long. Two centres separated
# by less than that offer weak evidence: they can be pieces of one damaged mark.
MIN_SPAN = .080
MAX_LINK = .21  # do not connect isolated marks across a long unobserved interval


def _groups(indices, xs):
    """Continuous sequences in forward distance; indices already follow x order."""
    cuts = np.flatnonzero(np.diff(xs[indices]) > MAX_LINK) + 1
    return np.split(indices, cuts)


# One GuideFinder BEV cell is 5 mm. Three clear cells distinguish a real
# separation from the 1-2 missing cells common on a frayed edge.
GRID = .005
MIN_GAP = 3 * GRID
SINGLE_MARK = .075


def _extent(supports, index, x):
    if supports is None or index >= len(supports) or supports[index] is None:
        return None
    lo, hi = supports[index]
    if not (math.isfinite(lo) and math.isfinite(hi) and lo <= x <= hi
            and hi - lo >= 2 * GRID - 1e-8):
        return None
    return lo, hi


def _short_pair(a, b, extents, sign, reference_x):
    x1, y1, axis1, _ = a
    x2, y2, axis2, _ = b
    dx = x2 - x1
    if dx <= GRID:
        return None, 'centres overlap', 0
    slope = (y2 - y1) / dx
    offset = y1 + slope * (reference_x - x1)
    if abs(slope) > SLOPE_MAX or not SIDE_MIN <= sign * offset <= SIDE_MAX:
        return None, 'centres outside lane direction/band', 0
    e1, e2 = extents
    if e1 is None or e2 is None:
        return None, f'span {1000*dx:.0f}mm: need piece extents', 1
    gap = e2[0] - e1[1]
    if gap < MIN_GAP - 1e-8:
        return None, f'measured gap {1000*gap:.0f}mm < {1000*MIN_GAP:.0f}', 2
    if e2[1] - e1[0] <= SINGLE_MARK + 1e-8:
        return None, 'pair fits within one mark', 3
    # At least one axis must agree with the line between the measured centres.
    # On the other piece allow a transverse deviation of one ground pixel due
    # to raster quantization. Keep the strict axis gate on long hypotheses.
    angle = math.atan(slope)
    errors = [abs(axis1 - angle), abs(axis2 - angle)]
    lengths = [e1[1] - e1[0], e2[1] - e2[0]]
    if min(errors) > AXIS_ERROR or any(
        error > AXIS_ERROR + math.atan(GRID / length)
        for error, length in zip(errors, lengths)
    ):
        return None, 'gap found; piece axes disagree', 4
    return (float(offset), float(slope)), f'measured gap {1000*gap:.0f}mm', 5


def fit_boundary(shapes, sign, reference_x, supports=None, visible_gap=None):
    """Return a typed, measured boundary on the given side and a debug reason.

    Positive y is left. Members index the original GuideFinder.dash_shapes.
    x_min/x_max delimit measured centres. Optional supports are longitudinal
    occupied-cell extents (metres) indexed by original shape, or None.
    """
    rows = []
    for i, (x, y, ux, uy) in enumerate(shapes):
        if not all(math.isfinite(v) for v in (x, y, ux, uy)):
            continue
        if not .15 <= x <= .85 or sign * y < .01 or abs(ux) < 1e-6:
            continue
        # The sign of a PCA eigenvector is arbitrary.
        heading = math.atan(uy / ux)
        rows.append((x, y, heading, i))
    if len(rows) < 2:
        return None, f'{len(rows)} piece(s) on this side'
    rows.sort()
    xs, ys, axes, original = np.asarray(rows).T
    rel_x = xs - reference_x

    # Sweep a fixed grid of axis directions. A possible line is only examined
    # where at least two components vote for neighbouring lateral bins.
    proposals = {}
    extents = [_extent(supports, row[3], row[0]) for row in rows]
    reasons = {}
    rejected = (0, 'no separated aligned pieces')
    for j, row in enumerate(rows):
        for k in range(j + 1, len(rows)):
            if xs[k] - xs[j] >= MIN_SPAN:
                break
            pair, why, rank = _short_pair(row, rows[k], (extents[j], extents[k]),
                                           sign, reference_x)
            if pair is not None:
                seen, detail = (visible_gap(row[3], rows[k][3]) if visible_gap is not None
                                else (False, 'floor gap unavailable'))
                if not seen:
                    pair, why, rank = None, detail, 5
            if pair is None:
                if rank > rejected[0]:
                    rejected = rank, why
                continue
            group = np.asarray([j, k])
            proposals[j, k] = (*pair, 0., group)
            reasons[j, k] = why

    bin_size = .005
    for slope in np.linspace(-SLOPE_MAX, SLOPE_MAX, 15):
        offsets = ys - slope * rel_x
        oriented = np.abs(axes - math.atan(slope)) <= AXIS_ERROR
        bins = np.rint(sign * offsets[oriented] / bin_size).astype(int)
        bins = bins[(bins >= 4) & (bins <= 47)]
        votes = np.bincount(bins, minlength=48)
        votes = np.convolve(votes, (1, 1, 1), mode='same')
        for b in np.flatnonzero(votes >= 2):
            offset = sign * b * bin_size
            if not SIDE_MIN <= abs(offset) <= SIDE_MAX:
                continue
            matches = np.flatnonzero(oriented & (np.abs(offsets - offset) <= LINE_TOL))
            if matches.size < 2:
                continue
            for group in _groups(matches, xs):
                if len(group) < 2 or xs[group[-1]] - xs[group[0]] < MIN_SPAN:
                    continue
                # Different grid hypotheses on the same observed pieces are one fit.
                key = tuple(group.tolist())
                if key in proposals:
                    continue
                proposals[key] = None
                gx, gy = rel_x[group], ys[group]
                dx = gx - gx.mean()
                m = float(dx @ (gy - gy.mean()) / (dx @ dx))
                y0 = float(gy.mean() - m * gx.mean())
                residual = np.abs(gy - (y0 + m * gx))
                if (abs(m) > SLOPE_MAX or not SIDE_MIN <= sign * y0 <= SIDE_MAX
                        or residual.max() > LINE_TOL
                        or np.any(np.abs(axes[group] - math.atan(m)) > AXIS_ERROR)):
                    continue
                proposals[key] = (y0, m, float(residual.mean()), group)

    fits = [fit for fit in proposals.values() if fit is not None]
    if not fits:
        return None, rejected[1]

    # Choose the best-supported fit for the nearest physical stripe. Two
    # parallel rows of markings must not be treated as two views of one stripe.
    near = min(abs(f[0]) for f in fits)
    nearby = [f for f in fits if abs(f[0]) <= near + 2 * LINE_TOL]
    def quality(fit):
        group = fit[3]
        return (len(group), xs[group[-1]] - xs[group[0]], -fit[2])
    offset, slope, _, group = max(nearby, key=quality)
    lo, hi = float(xs[group[0]]), float(xs[group[-1]])
    selected = set(group.tolist())
    for other_y, other_m, _, other in nearby:
        if len(set(other.tolist()) & selected) >= 2:
            continue
        # lc2.14: a marking that CROSSES the boundary (a taped link guide arc) is not a
        # second parallel stripe. Only parallel rows make the choice ambiguous.
        if (abs(math.atan(other_m) - math.atan(slope)) > CROSSING
                and len(other) <= len(group)):
            continue
        # Distinct pieces supporting incompatible nearby lines are ambiguous.
        if max(abs(other_y - offset + (other_m - slope) * (x - reference_x))
               for x in (lo, hi)) > 2 * LINE_TOL:
            return None, 'ambiguous adjacent pieces'

    inside = sign * (offset + slope * rel_x - ys)
    nearer = ((inside > 2 * LINE_TOL) & (sign * ys >= SIDE_MIN)
              & (np.abs(axes - math.atan(slope)) <= AXIS_ERROR)
              & (xs >= lo - MAX_LINK) & (xs <= hi + MAX_LINK))
    if np.any(nearer):
        return None, 'nearer oriented piece'

    reason = reasons.get(tuple(group), 'aligned pieces')
    return {'kind': 'dashed', 'y': float(offset), 'slope': float(slope),
            'x_min': lo, 'x_max': hi, 'members': [int(original[j]) for j in group]}, reason
