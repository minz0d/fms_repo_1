"""Short G3 starts. Infer a yield stripe or an entry tangent from camera paint.

Use one StationPaint per selected first action. rt.ref bounds the association
window and defines incoming axes only. All range estimates are made from the
current stage's camera components transformed at capture time. This module
neither releases the yield gate nor generates or publishes driving commands.
"""
import math
from statistics import median

from amode_drive.geometry import apply, compose, inverse

WEST_MERGE = 'turn_w_to_left'
WEST_WINDOW = (.580, 1.015, math.pi)
MERGE_KEYS = (WEST_MERGE, 'turn_n_to_top', 'turn_e_to_right')
ENTRY_WINDOWS = {'turn_top_to_n': (.875, 1.8925, 0.),
                 'turn_right_to_e': (2.1075, 1.2625, -math.pi/2)}
ENTRY_KEYS = tuple(ENTRY_WINDOWS)
R, GUIDE = .2475, .345
# Measured on the G3 print, relative to the geometric tangent. The white
# stripe spans -32 to -8 mm. Its centre precedes the near dash row by 170 mm.
YIELD_CENTRE = -.020


def _finite(p, size):
    return (isinstance(p, (tuple, list)) and len(p) == size and
            all(type(v) in (float, int) and math.isfinite(v) for v in p))


def _marks(frame, transform):
    co, si = math.cos(transform[2]), math.sin(transform[2])
    for key, size in (('dashes', 4), ('dash_round', 2)):
        values = frame.get(key, ())
        if not isinstance(values, (tuple, list)) or len(values) > 80:
            continue
        for p in values:
            if not _finite(p, size) or not .15 <= p[0] <= .78 or abs(p[1]) > .5:
                continue
            x, y = apply(transform, p[:2])
            if not .025 < x < .422 or not -.265 < y < .31:
                continue
            if size == 2:
                yield x, y, None, None
            else:
                u, v = p[2:]
                if .97 <= math.hypot(u, v) <= 1.03:
                    yield x, y, co*u-si*v, si*u+co*v


def _row(marks, at, step, lateral):
    """Fit a transverse row. Require its pitch and at least two real axes."""
    pts = sorted((y, x, u is not None) for x, y, u, v in marks
                 if abs(x-at) < .074 and (u is None or abs(u) < .36))
    if not 3 <= len(pts) <= 18:
        return None
    best = None
    for i, (a, x, _) in enumerate(pts):
        for b, z, _ in pts[i+1:]:
            if b-a < 1.7*step or abs(z-x) > .20*(b-a):
                continue
            m = (z-x)/(b-a)
            row = []
            for yy, xx, axis in pts:
                if abs(xx-x-m*(yy-a)) <= .012 and (not row or yy-row[-1][0] >= .62*step):
                    row.append((yy, xx, axis))
            if len(row) < 3 or sum(q[2] for q in row) < 2:
                continue
            if not row[0][0]-.04 <= lateral <= row[-1][0]+.04:
                continue
            # Gaps may cover a dash clipped by the guide intersection.
            gaps = [(p[0]-q[0])/step for q, p in zip(row, row[1:])]
            if sum(abs(g-round(g)) < .27 and 1 <= round(g) <= 3 for g in gaps) < 2:
                continue
            axis_x = [xx-m*(yy-lateral) for yy, xx, _ in row]
            delta = median(axis_x)-at
            if abs(delta) > .062:
                continue
            spread = max(axis_x)-min(axis_x)
            score = (len(row), -spread, row[-1][0]-row[0][0])
            if best is None or score > best[0]:
                best = score, delta, m
    return best and best[1:]


def _rows(marks, lateral):
    inner = _row(marks, .150, .0555, lateral)
    outer = _row(marks, .345, .0855, lateral)
    if not inner or not outer:
        return None
    if abs(inner[0]-outer[0]) > .029 or abs(inner[1]-outer[1]) > .17:
        return None
    # Project the transverse line onto the passing axle's axis. Two parallel
    # rows supply longitudinal range only. They do not identify lane centre.
    return (.65*inner[0]+.35*outer[0], lateral)


def _guide(marks, lateral):
    """Clockwise outer guide. Two marks propose a centre, three or more vote.

    dashes have unoriented tangent axes. Both components of a right-turn
    tangent have opposite signs in incoming axes. No round or transverse
    marks can manufacture curvature. Reject a constant-heading dotted line.
    """
    pts = sorted((x, y, u, v) for x, y, u, v in marks
                 if u is not None and u*v < -.14 and -.235 < y < .145
                 and abs(math.hypot(x, y+R)-GUIDE) < .085)
    if not 3 <= len(pts) <= 18:
        return None
    best = None
    for i, (a, b, _, _) in enumerate(pts):
        for x, y, _, _ in pts[i+1:]:
            dx, dy = x-a, y-b
            chord = math.hypot(dx, dy)
            if not .097 <= chord <= .405 or dy >= -.025:
                continue
            k = math.sqrt((GUIDE/chord)**2-.25)
            cx, cy = (a+x)*.5+dy*k, (b+y)*.5-dx*k
            if abs(cx) > .065 or abs(cy+R) > .060 or abs(cy+R-lateral) > .055:
                continue
            support = []
            for px, py, u, v in pts:
                hx, hy = px-cx, py-cy
                r = math.hypot(hx, hy)
                angle = math.atan2(hx, hy)
                if not .12 < angle < 1.475 or abs(r-GUIDE) > .012:
                    continue
                # The orientation must agree with the measured radius.
                err = abs(u*hx+v*hy)/r
                if err < .36:
                    support.append((angle, math.atan2(abs(v), abs(u)), abs(r-GUIDE), err))
            seen = []
            for item in sorted(support):
                if not seen or item[0]-seen[-1][0] >= .099:
                    seen.append(item)
            if len(seen) < 3 or seen[-1][0]-seen[0][0] < .28:
                continue
            if seen[-1][1]-seen[0][1] < .12 or median(p[3] for p in seen) > .23:
                continue
            error = sum(p[2]+.023*p[3] for p in seen)/len(seen)
            score = (len(seen), -error, seen[-1][0]-seen[0][0])
            if best is None or score > best[0]:
                best = score, cx, cy+R
    return best and best[1:]


class StationPaint:
    """observe(s, frame) returns odom (x,y) or None. Never keep across stages.

    For merges the point is the centre of the yield stripe. For entries it is
    the geometric arc tangent. 'tangent' always reports the geometric tangent.
    """
    def __init__(self, rt):
        self.rt = rt
        self.stamp = -math.inf
        self.votes = []
        self.source = ''
        self.tangent = None
        self.why = 'awaiting station paint'

    def observe(self, s, frame):
        self.tangent = None
        rt = self.rt
        merge = rt.key in MERGE_KEYS
        if not merge and rt.key not in ENTRY_KEYS:
            return None
        if not isinstance(frame, dict) or not _finite(frame.get('pose'), 3):
            return None
        ns = frame.get('ns')
        if type(ns) not in (float, int) or not math.isfinite(ns):
            return None
        t = ns*1e-9
        if not rt.frame(frame, s.t) or not -.025 <= s.t-t <= .30 or t-self.stamp < .025:
            return None
        if t-self.stamp > .38:
            self.votes.clear()
        self.stamp = t
        x, y, yaw = rt.position(s.odom)
        if not (-.34 <= x <= .026 and abs(y) <= .068 and abs(yaw) <= .31):
            self.votes.clear()
            self.why = 'outside station approach'
            return None
        marks = list(_marks(frame, compose(inverse(rt.ref), frame['pose'])))
        arc = _guide(marks, y)
        rows = _rows(marks, y) if merge else None
        bar = frame.get('station_bar')
        stripe = None
        if merge and _finite(bar,3):
            bx,by,bh = compose(compose(inverse(rt.ref),frame['pose']),bar)
            # An isolated transverse band must also be in the correct relation
            # to an independently observed inner row, outer row or guide.
            if -.081 <= bx <= .041 and abs(by-y) <= .050 and abs(bh) <= .21:
                candidates = [p for p in (arc, rows) if p]
                if not candidates:
                    for at,step in ((.150,.0555),(.345,.0855)):
                        near = _row(marks,at,step,y)
                        if near is not None:
                            candidates.append(near)
                if candidates and all(abs(bx-YIELD_CENTRE-p[0]) <= .034 for p in candidates):
                    stripe = bx-YIELD_CENTRE,by
        if rows and arc and abs(rows[0]-arc[0]) > .035:
            self.votes.clear()
            self.why = 'transverse rows disagree with curved guide'
            return None
        if not rows and not arc and not stripe:
            self.votes.clear()
            self.why = f'no confirmed paint in {len(marks)} components'
            return None
        tx, ty = stripe or rows or arc
        if not -.022 <= tx-x <= .35:
            self.votes.clear()
            self.why = 'paint outside tangent window'
            return None
        self.votes = self.votes[-2:]+[(t, rows, arc, stripe)]
        self.why = f'station paint {len(self.votes)}/3'
        if len(self.votes) < 3 or t-self.votes[0][0] > .65:
            return None
        # Do not add two detections of the same image as separate votes.
        for index, label in ((3, 'yield_bar_row'), (1, 'yield_rows'), (2, 'outer_guide')):
            samples = [v[index] for v in self.votes]
            if not all(samples):
                continue
            xs, ys = zip(*samples)
            if max(xs)-min(xs) > .024 or max(ys)-min(ys) > .028:
                continue
            tx, ty = median(xs), median(ys)
            self.source = label
            self.why = f'{label} confirmed in three captures'
            self.tangent = apply(rt.ref, (tx, ty))
            if merge:
                return apply(rt.ref, (tx+YIELD_CENTRE, ty))
            return self.tangent
        self.why = 'inconsistent station paint'
        return None
