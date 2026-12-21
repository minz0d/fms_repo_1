"""Short, repeated camera rows at the west entry to x_w_n only."""
import math

from left_paint import LeftPaint, _angle


def _candidate(points, tangents, entry, half, pose):
    """Fit the current row. Three close points poorly constrain an exact circle."""
    if (not all(math.isfinite(v) for row in (points, tangents) for p in row for v in p)
            or any(math.hypot(*t) < .5 for t in tangents)):
        return None, 'invalid observations'
    a, b, c = points
    chord = math.dist(a, c)
    gaps = math.dist(a, b), math.dist(b, c)
    if chord < .061 or min(gaps) < .030 or max(gaps) > .175:
        return None, f'chord={chord:.3f} gaps={gaps[0]:.3f}/{gaps[1]:.3f}'
    # A left bend has its middle mark to the right of the endpoint chord.
    nx, ny = (a[1]-c[1])/chord, (c[0]-a[0])/chord
    sag = (a[0]-b[0])*nx + (a[1]-b[1])*ny
    heads = [_angle(math.atan2(v, u)-entry) for u, v in tangents]
    turn = _angle(heads[2]-heads[0])
    if sag < .001 or turn < math.radians(5):
        return None, f'weak left bend sag={sag*1000:.1f}mm turn={math.degrees(turn):.1f}'
    mx, my = (a[0]+c[0])/2, (a[1]+c[1])/2
    best, best_score = None, math.inf
    reason, gate = 'radius', 0
    # Keep the same admissible centreline radii as the original three-mark fit.
    # Each candidate passes through both live endpoints. The middle mark and
    # all three measured dash headings determine which radius is supported.
    for mm in range(200, 321, 2):
        radius = mm*.001
        r = radius-half
        if r <= chord/2:
            continue
        offset = math.sqrt(r*r-(chord/2)**2)
        cx, cy = mx+offset*nx, my+offset*ny
        residual = abs(math.hypot(cx-b[0], cy-b[1])-r)
        if residual > .004:
            if gate < 1:
                gate, reason = 1, 'middle residual >4mm'
            continue
        angles = [_angle(math.atan2(x-cx, cy-y)-entry) for x, y in points]
        if (angles[0] < math.radians(-18) or angles[2] > math.radians(100)
                or angles[2]-angles[0] < math.radians(15)
                or any(not 0 < v-u <= math.radians(54) for u, v in zip(angles, angles[1:]))):
            if gate < 2:
                gate, reason = 2, 'arc direction/span'
            continue
        errors = [abs(_angle(h-q)) for h, q in zip(heads, angles)]
        if max(errors) > math.radians(18):
            if gate < 3:
                gate, reason = 3, 'dash tangent >18deg'
            continue
        # The observed arc must start in our approach lane, not the other row.
        lateral = -(cx-pose[0])*math.sin(entry)+(cy-pose[1])*math.cos(entry)-radius
        if abs(lateral) > .70*half:
            if gate < 4:
                gate, reason = 4, 'entry offset'
            continue
        score = (residual/.002)**2 + sum((e/math.radians(10))**2 for e in errors)
        if score < best_score:
            best_score = score
            best = LeftPaint((cx, cy), radius, entry+angles[0], entry+angles[2],
                             residual/math.sqrt(3), entry, (0, 1, 2))
    return best, f'{reason} chord={chord:.3f} sag={sag*1000:.1f}mm'


class WestEntry:
    """Confirm geometry within this crossing. Never replay the reference fit."""

    def __init__(self):
        self.reference = None
        self.seq = self.stamp = self.count = 0

    def observe(self, guide, entry, half, pose):
        seq, stamp = guide['seq'], guide['frame_time_ns']
        if self.reference and (seq <= self.seq or stamp <= self.stamp):
            return None, 'duplicate frame'
        fit, reason = _candidate(guide['inner_odom'], guide['tangents_odom'], entry, half, pose)
        if fit is None:
            self.reference = None
            return None, reason
        ref, reset = self.reference, ''
        if ref is not None:
            if stamp-self.stamp > 400_000_000 or seq != self.seq+1:
                reset = 'frame gap'
            elif abs(ref.radius-fit.radius) > .020:
                reset = 'radius drift >20mm'
            elif math.dist(ref.center, fit.center) > .025:
                reset = 'center drift >25mm'
            elif math.dist(ref.exit_xy, fit.exit_xy) > .025:
                reset = 'outlet drift >25mm'
        if ref is None or reset:
            self.reference, self.count = fit, 0
        self.seq, self.stamp = seq, stamp
        self.count += 1
        if self.count < 3:
            return None, f'{reset or "confirming"} {self.count}/3 r={fit.radius:.3f}'
        return fit, f'confirmed r={fit.radius:.3f}'
