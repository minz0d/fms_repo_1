"""Short approach from S4. Check the actual yield sighting against the near dash row."""
import math
from statistics import median

from amode_drive.geometry import apply, compose, inverse


class EastStart:
    def __init__(self):
        self.stamp = -math.inf
        self.rows = []
        self.line = None
        self.why = 'waiting for near transverse dashes'

    def observe(self, rt, s, frame, mark):
        # Independent of the existing stop decision. Nothing here releases it.
        if not mark.seen or not rt.frame(frame, s.t):
            return
        t = frame['ns']*1e-9
        if t <= self.stamp or not 0 <= s.t-t <= .30:
            return
        if t-self.stamp > .40:
            self.rows.clear()
        self.stamp = t
        self.line = None
        rx, ry, yaw = rt.position(s.odom)
        raw, camera_at = mark.seen[-1]
        bx, by = apply(inverse(rt.ref), raw)
        if (not -.25 <= rx <= -.04 or abs(ry) > .065 or abs(yaw) > math.radians(15)
                or not -.075 <= bx <= .035 or abs(by) > .085
                or not .05 <= bx-rx <= .21 or math.dist(camera_at, s.odom[:2]) > .15):
            self.rows.clear()
            self.why = 'yield stripe outside entry window'
            return
        # The inner dotted border is 150 mm beyond the tangent. The lane
        # divider is 345 mm beyond it and cannot substitute for this row.
        ref = compose(inverse(rt.ref), frame['pose'])
        marks = []
        for x, y, u, v in frame.get('dashes', ()):
            X, Y = apply(ref, (x, y))
            if (.085 <= X <= .215 and abs(Y) <= .25 and math.hypot(u, v) > .5
                    and abs(u*math.cos(ref[2])-v*math.sin(ref[2])) <= .42):
                marks.append((Y, X))
        for x, y in frame.get('dash_round', ()):
            X, Y = apply(ref, (x, y))
            if .085 <= X <= .215 and abs(Y) <= .25:
                marks.append((Y, X))
        marks.sort()
        # Require a coherent row, even where the curved guides cross it.
        rows = []
        for _, centre in marks:
            row = []
            for y, x in marks:
                if abs(x-centre) <= .014 and (not row or y-row[-1][0] >= .034):
                    row.append((y, x))
            if len(row) >= 3 and row[-1][0]-row[0][0] >= .09:
                offset = median(x for _, x in row)-.17
                if abs(offset-bx) <= .035:
                    rows.append((len(row), -abs(offset-bx), offset))
        if not rows:
            self.rows.clear()
            self.why = f'no matching near row ({len(marks)} marks)'
            return
        value = max(rows)[2]
        if self.rows and abs(value-median(self.rows)) > .015:
            self.rows.clear()
        self.rows = self.rows[-2:]+[value]
        self.why = f'near row {len(self.rows)}/3'
        if len(self.rows) == 3:
            # Retain the physical stripe. The dashes only corroborate its range.
            self.line = (t, raw)

    def recent(self, s):
        if self.line and 0 <= s.t-self.line[0] <= .30:
            return self.line[1]
        return None
