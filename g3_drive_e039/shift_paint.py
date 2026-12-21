"""Verify paint while crossing a lane divider, using only current camera data."""

from __future__ import annotations

import math
from bisect import bisect_left
from typing import NamedTuple

from amode_drive.geometry import apply, compose, wrap
from side_from_pieces import LINE_TOL, fit_boundary


class Stripe(NamedTuple):
    lo: float  # measured longitudinal limits in the exit frame
    hi: float
    y: float
    slope: float
    count: int

    def y_at(self, x):
        return self.y + self.slope * (x - .5 * (self.lo + self.hi))


def capture_pose(history, stamp):
    """Interpolate time-bracketing sensor poses, rejecting gaps and stale tips."""
    if history is None or not history.t or not math.isfinite(stamp):
        return None
    times, poses = history.t, history.pose
    i = bisect_left(times, stamp)
    if i < len(times) and times[i] == stamp:
        return poses[i]
    if i == 0 or i == len(times):
        j = 0 if i == 0 else -1
        return poses[j] if abs(stamp - times[j]) <= .05 else None
    dt = times[i] - times[i-1]
    if not 0 < dt <= .10:
        return None
    f = (stamp - times[i-1]) / dt
    a, b = poses[i-1], poses[i]
    return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
            wrap(a[2] + f * wrap(b[2] - a[2])))


def _samples(frame, name, size, limit):
    samples = frame.get(name, [])
    if not isinstance(samples, list) or len(samples) > limit:
        return
    for row in samples:
        if not isinstance(row, (list, tuple)) or len(row) != size:
            continue
        if all(type(v) in (float, int) and -1.01 <= v <= 1.01 for v in row):
            yield row


def _dashes(pieces, side, axle_x):
    """Reuse the original axis, fit, gap and ambiguity tests after de-rotation."""
    if len(pieces) < 3:
        return None
    line, _ = fit_boundary(pieces, side, .4)
    if line is None or abs(line['slope']) > .20:
        return None
    # Do not count fragments of one broken dash as independent observations.
    xs = []
    for i in line['members']:
        x = pieces[i][0]
        if not xs or x - xs[-1] >= .035:
            xs.append(x)
    if len(xs) < 3 or xs[-1] - xs[0] < .10:
        return None
    mid = .5 * (xs[0] + xs[-1])
    return Stripe(axle_x + xs[0], axle_x + xs[-1],
                  line['y'] + line['slope'] * (mid - .4), line['slope'], len(xs))


def _outer_run(points):
    """Require a continuous narrow stripe. Never bridge a gap between marks."""
    run, best = [], []
    for x, y in sorted(points):
        if run and (not .005 <= x - run[-1][0] <= .017 or abs(y - run[-1][1]) > .008):
            run = []
        run.append((x, y))
        if len(run) > len(best):
            best = run
    if len(best) < 12:
        return None
    span = best[-1][0] - best[0][0]
    if span < .14:
        return None
    mx = sum(x for x, y in best) / len(best)
    my = sum(y for x, y in best) / len(best)
    m = sum((x-mx)*(y-my) for x, y in best) / sum((x-mx)**2 for x, y in best)
    if abs(m) > .20 or max(abs(y-my-m*(x-mx)) for x, y in best) > LINE_TOL:
        return None
    lo, hi = best[0][0], best[-1][0]
    return Stripe(lo, hi, my + m * (.5 * (lo + hi) - mx), m, len(best))


def measure(frame, pose, exit_frame, axle_x, width, sign):
    """Associate the divider and destination edge before any chassis-side filter.

    exit_frame is the inverse of the camera-measured target lane pose in odom.
    Its x origin is ahead of the vehicle. Only the longitudinal search distance
    is relative to the axle. The divider is +width/2 for a right change.
    """
    if not .12 <= width <= .32 or sign not in (-1, 1):
        return {}
    transform = compose(exit_frame, pose)
    c, s = math.cos(transform[2]), math.sin(transform[2])
    band = min(.045, .25 * width)
    pieces = {-1: [], 1: []}
    for x, y, ux, uy in _samples(frame, 'shift_dashes', 4, 64):
        if not .15 <= x <= .85 or not .98 <= math.hypot(ux, uy) <= 1.02:
            continue
        xx, yy = apply(transform, (x, y))
        if .15 <= xx-axle_x <= .75 and abs(abs(yy)-width/2) <= band:
            pieces[1 if yy > 0 else -1].append((xx-axle_x, yy, c*ux-s*uy, s*ux+c*uy))
    hits = {}
    for name, side in (('divider', -sign), ('outer_dash', sign)):
        stripe = _dashes(pieces[side], side, axle_x)
        if stripe:
            hits[name] = stripe

    # The divider may leave the field of view at maximum yaw. A continuous
    # line can support only the target outer edge, never a dashed divider.
    outer = []
    for x, y in _samples(frame, 'shift_ridges', 2, 192):
        if .23 <= x <= .66 and abs(y) <= .33:
            xx, yy = apply(transform, (x, y))
            if .15 <= xx-axle_x <= .75 and abs(yy-sign*width/2) <= band:
                outer.append((xx, yy))
    solid = _outer_run(outer)
    if solid:
        hits['outer_solid'] = solid
    return hits


def confirm(frames, history, exit_frame, axle_x, width, sign):
    """Only the same stripe supported in both distinct captures renews vision."""
    if len(frames) < 2 or not 0 < frames[-1]['t'] - frames[-2]['t'] <= .30:
        return None, 'need two recent captures'
    pair = []
    for frame in frames[-2:]:
        pose = capture_pose(history, frame['t'])
        if pose is None:
            return None, 'no matched odometry'
        pair.append(measure(frame, pose, exit_frame, axle_x, width, sign))
    return consistent(pair[0], pair[1], width)


def consistent(previous, current, width):
    """Require agreement over shared measured support, without extrapolation."""
    for name, new in current.items():
        old = previous.get(name)
        if old is None or abs(old.slope-new.slope) > .12:
            continue
        lo, hi = max(old.lo, new.lo), min(old.hi, new.hi)
        if hi - lo < .05:
            continue
        delta = max(abs(old.y_at(x) - new.y_at(x)) for x in (lo, hi))
        if delta <= min(.025, .15 * width):
            return 'shift_' + name, f'{new.count} samples, overlap {(hi-lo)*1000:.0f} mm'
    return None, 'no matching stripe' if not current else 'waiting for consistent stripe'
