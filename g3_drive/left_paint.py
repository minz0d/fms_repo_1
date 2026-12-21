"""Estimate a left arc from one confirmed camera row, in odometry coordinates.

Use the inner dash positions before lane offset, path construction or smoothing.
The caller owns camera freshness, frame association and route continuity.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class LeftPaint:
    center: tuple[float, float]
    radius: float  # centreline radius, including the lane half-width
    start_yaw: float
    end_yaw: float
    rms: float
    entry_yaw: float
    indices: tuple[int, ...]  # current marks used, in travel order

    def point(self, yaw):
        """Lane centre at a given travel tangent (radians, odom frame)."""
        return (self.center[0] + self.radius * math.sin(yaw),
                self.center[1] - self.radius * math.cos(yaw))

    @property
    def exit_xy(self):
        return self.point(self.entry_yaw + math.pi / 2)


def _circle(points):
    """Least-squares circle in mean-centred coordinates for numerical stability."""
    n = len(points)
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    xx = xy = yy = xz = yz = 0.
    for x, y in points:
        x, y = x - mx, y - my
        z = (x*x + y*y) / 2
        xx += x*x
        xy += x*y
        yy += y*y
        xz += x*z
        yz += y*z
    det = xx*yy - xy*xy
    if det <= 1e-6 * (xx + yy)**2:
        return None
    center = mx + (xz*yy - yz*xy)/det, my + (yz*xx - xz*xy)/det
    return center, sum(math.dist(center, p) for p in points) / n


def _angle(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def fit_left_paint(inner_odom, entry_yaw, half_width, *, tangents_odom=None):
    """Return a supported LeftPaint or None. Never include cached support knots.

    Angles are unwrapped relative to entry. A near-circular chain must also
    progress left, span enough of the bend, and predict a stable outlet when
    any one dash is omitted. Only use returned indices to construct route
    knots or accumulate support. No goal position or precomputed turn is used.
    """
    try:
        points = [(float(x), float(y)) for x, y in inner_odom]
        tangents = (None if tangents_odom is None else
                    [(float(u), float(v)) for u, v in tangents_odom])
        entry_yaw, half_width = float(entry_yaw), float(half_width)
    except (TypeError, ValueError, OverflowError):
        return None
    # Match the tracker limits on distinct marks and adjacent gaps.
    if (not 4 <= len(points) <= 12 or not math.isfinite(entry_yaw)
            or not .015 <= half_width <= .35
            or any(not math.isfinite(v) for p in points for v in p)):
        return None
    if tangents is not None and (len(tangents) != len(points) or any(
            not math.isfinite(u) or not math.isfinite(v) or math.hypot(u, v) < .5
            for u, v in tangents)):
        return None
    gaps = [math.dist(a, b) for a, b in zip(points, points[1:])]
    if any(not .030 <= d <= .175 for d in gaps):
        return None
    full = _fit_row(points, tangents, gaps, entry_yaw, half_width)
    if full is not None or len(points) < 5:
        return full

    # A single distant dot may belong to the opposite road. Only consider
    # dropping the last one, across a gap larger than three ordinary pitches.
    # Never search arbitrary subsets or bridge between separate rows.
    if gaps[-1] < max(.13, 3*max(gaps[:-1])):
        return None
    near = _fit_row(points[:-1], None if tangents is None else tangents[:-1],
                    gaps[:-1], entry_yaw, half_width, trimmed=True)
    if near is None:
        return None
    x, y = points[-1]
    last = _angle(math.atan2(x-near.center[0], near.center[1]-y) - entry_yaw)
    outside = math.dist(near.center, points[-1]) - (near.radius-half_width)
    if (not near.end_yaw - entry_yaw < last <= math.radians(100)
            or outside < max(.06, .75*half_width)):
        return None
    return near


def _fit_row(points, tangents, gaps, entry_yaw, half_width, *, trimmed=False):
    chord = math.dist(points[0], points[-1])
    if chord < .11:
        return None
    fit = _circle(points)
    if fit is None:
        return None
    center, inner_radius = fit
    radius = inner_radius + half_width
    if not .20 <= radius <= .75:
        return None
    errors = [math.dist(center, p) - inner_radius for p in points]
    rms = math.sqrt(sum(e*e for e in errors) / len(errors))
    if rms > .0025 or max(map(abs, errors)) > .004:
        return None
    # On a left arc the centre is to the left of the travel tangent.
    angles = [_angle(math.atan2(x-center[0], center[1]-y) - entry_yaw)
              for x, y in points]
    span = angles[-1]-angles[0]
    if (angles[0] < math.radians(-18) or angles[-1] > math.radians(100)
            or span < math.radians(30 if trimmed else 28)
            or any(not 0 < b-a <= math.radians(54) for a, b in zip(angles, angles[1:]))):
        return None
    if tangents is not None:
        for (u, v), angle in zip(tangents, angles):
            if abs(_angle(math.atan2(v, u) - entry_yaw - angle)) > math.radians(18):
                return None

    # Pixel quantisation at the stop line puts some complete rows just below
    # 30 degrees. Demand consistent pitch and stronger geometric support in
    # that case, or when discarding a distant dot. Never combine both cases.
    strict = trimmed or span < math.radians(30)
    if strict and (chord < .125 or max(gaps) > 1.35*min(gaps) or rms > .0005):
        return None
    max_shift = min(.02, .25*half_width) if strict else min(.03, .35*half_width)
    max_radius_change = .05 if strict else .08
    # Even submillimetre residuals can hide a poorly constrained short arc.
    # Compare *across* the outlet, where radius error would shift lanes.
    cs, sn = math.cos(entry_yaw), math.sin(entry_yaw)
    for i in range(len(points)):
        check = _circle(points[:i] + points[i+1:])
        if check is None:
            return None
        (x, y), r = check
        shift = (x-center[0])*cs + (y-center[1])*sn + r-inner_radius
        if abs(shift) > max_shift or abs(r-inner_radius) > max_radius_change:
            return None
    return LeftPaint(center, radius, entry_yaw+angles[0], entry_yaw+angles[-1],
                     rms, entry_yaw, tuple(range(len(points))))
