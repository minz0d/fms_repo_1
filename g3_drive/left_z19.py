"""Goal-local evidence for the D2 west left turn. Distances in metres."""
import math
import time
from collections import deque
from statistics import median

from amode_drive.geometry import apply, inverse, wrap
from entry_r4_path import guide_route


def spots(finder, pose):
    """Small, separate white components, including clipped dashes at image left."""
    cv = finder.cv2
    n, _, stats, centers = cv.connectedComponentsWithStats(finder.floor_white, 8)
    out = []
    for k in range(1, n):
        _, _, w, h, area = stats[k]
        if not (4 <= area <= 90 and max(w, h) <= 15 and min(w, h) <= 9):
            continue
        col, row = centers[k]
        x = finder.X1 - (row + .5)*finder.RES
        y = finder.Y1 - (col + .5)*finder.RES
        if .16 <= x <= .50 and .045 <= y <= .28:
            out.append(apply(pose, (float(x), float(y))))
    return out if len(out) <= 32 else []


def _fit(points, half):
    # The radius prior regularises short arcs. Endpoints, middle and tangents
    # are measurements. The map route does not enter this computation.
    best = None
    for i, a in enumerate(points):
        for c in points[i+2:]:
            dx, dy = c[0]-a[0], c[1]-a[1]
            chord = math.hypot(dx, dy)
            if not .061 <= chord <= .34 or dx < .035 or dy < .008:
                continue
            for mm in range(250, 327, 4):
                r = mm*.001
                ri = r-half
                if chord >= 2*ri:
                    continue
                factor = math.sqrt(ri**2-(chord*.5)**2)/chord
                cx = (a[0]+c[0])*.5 - dy*factor
                cy = (a[1]+c[1])*.5 + dx*factor
                if not (.125 < cx < .345 and abs(cy-r) <= .055):
                    continue
                group = []
                for x, y, h, count in points:
                    angle = math.atan2(x-cx, cy-y)
                    err = abs(math.hypot(x-cx, y-cy)-ri)
                    diff = abs(wrap(angle-h))
                    if -.05 <= angle <= 1.56 and err <= .007 and diff <= .34:
                        group.append((angle, x, y, err, diff))
                group.sort()
                if len(group) < 3 or group[-1][0]-group[0][0] < .30:
                    continue
                if any(not .026 <= (v[0]-u[0])*ri <= .16 for u,v in zip(group,group[1:])):
                    continue
                cost = sum((p[3]/.004)**2 + (p[4]/.19)**2 for p in group)/len(group)
                cost += ((r-.2925)/.034)**2 + ((cy-r)/.05)**2
                key = (len(group), -cost)
                if best is None or key > best[0]:
                    best = key, cx, cy, r, group
    if best is None:
        return None
    return best[1:]


class WestMemory:
    def __init__(self, goal):
        self.goal = goal
        self.rows = deque(maxlen=30)
        self.capture = self.seq = self.latest = self.live = 0
        self.last_match = None
        self.model = None
        self.tried = False
        self.why = 'collecting approach'
        self.line = None

    def collect(self, packet, line):
        if line is not None:
            if self.line and math.dist(line,self.line) > .025:
                self.rows.clear()
            self.line = tuple(line)
        if not packet:
            return
        received, m = packet
        g = m.get('left_inner') or {}
        ns = m.get('frame_time_ns',0)
        seq = m.get('seq',0)
        if not (self.goal and m.get('left_goal_id') == self.goal
                and m.get('z19_capture',0) > self.capture
                and m.get('inner_reason') == 'observed inner boundary'
                and seq == g.get('seq') and ns == g.get('frame_time_ns')
                and seq > self.seq and ns > self.latest
                and 0 <= time.monotonic()-received <= .30
                and 0 <= time.time_ns()-ns <= 300_000_000):
            return
        p, t, pose = g.get('inner_odom',()), g.get('tangents_odom',()), m.get('pose_odom',())
        if not (2 <= len(p) == len(t) <= 12 and len(pose)==3
                and all(len(v)==2 and all(map(math.isfinite,v)) for v in (*p,*t))
                and all(math.hypot(*v) > .50 for v in t)
                and all(map(math.isfinite,pose))):
            return
        self.capture = m['z19_capture']
        self.seq, self.latest = seq, ns
        self.rows.append((ns,seq,pose,p,t))

    def fit(self, pose, half, now):
        frame = inverse(pose)
        groups = []
        for ns, seq, old, points, tangents in self.rows:
            x,y = apply(frame,old[:2])
            if not (0 < now-ns <= 9_500_000_000 and -.17 <= x <= .006
                    and abs(y) <= .026 and abs(wrap(old[2]-pose[2])) <= .15):
                continue
            for p,(u,v) in zip(points,tangents):
                x,y = apply(frame,p)
                h = wrap(math.atan2(v,u)-pose[2])
                if not (.13 < x < .58 and .035 < y < .34 and -.24 < h < 1.77):
                    continue
                match = next((q for q in groups if math.dist(q[0][:2],(x,y)) < .016),None)
                if match is None:
                    groups.append([(x,y,h,seq)])
                elif match[-1][3] != seq:
                    match.append((x,y,h,seq))
        rows = []
        for q in groups:
            if len(q) >= 2:
                x,y,h,ids = zip(*q)
                rows.append((median(x),median(y),median(h),len(ids)))
        rows.sort()
        if not 3 <= len(rows) <= 12:
            self.why = f'{len(rows)} repeated marks'
            return None
        best = _fit(rows,half)
        if best is None:
            self.why = 'no consistent left arc'
            return None
        cx,cy,r,group = best
        used = [q for q in groups if len(q)>=2 and any(
            math.dist(q[0][:2],z[1:3]) < .018 for z in group)]
        if len({p[3] for q in used for p in q}) < 3:
            self.why = 'need three independent frames'
            return None
        # Join the actual measured interval at its tangents.
        def knot(a):
            return (*apply(pose,(cx+r*math.sin(a),cy-r*math.cos(a))),pose[2]+a)
        knots = [knot(z[0]) for z in group]
        measured, reason = guide_route(pose,knots,None,half)
        if not measured:
            self.why = reason
            return None
        last = group[-1][0]
        if len(measured) < 2 or math.dist(measured[-1],knots[-1][:2]) > .001:
            self.why = 'approach end mismatch'
            return None
        delta = math.atan2(measured[-1][1]-measured[-2][1],measured[-1][0]-measured[-2][0])
        if abs(wrap(delta-knots[-1][2])) > math.radians(12):
            self.why = 'approach heading mismatch'
            return None
        n = max(1,math.ceil(r*(math.pi/2-last)/.01))
        arc = [knot(last+(math.pi/2-last)*i/n)[:2] for i in range(1,n+1)]
        marks = [apply(pose,z[1:3]) for z in group]
        return measured,arc,r,marks,tuple(pose),max(p[3] for q in used for p in q),min(
            ns for ns,seq,*_ in self.rows if any(seq==p[3] for q in used for p in q))

    def recover(self, crossing, j, s, m, half, polyline, tail):
        line = j.lines.line
        if getattr(crossing, 'z20_memory', None) is not None and getattr(j.lines,'on_exit',False):
            line = j.lines.approach_line
        if (not j.passed or not self.line or line is None
                or math.dist(line,self.line) > .025
                or m.get('left_goal_id') != self.goal or not self.rows
                or math.dist(crossing.entry[:2],s.odom[:2]) > .008
                or abs(wrap(s.odom[2]-crossing.entry[2])) > .04):
            self.why = 'no matched stop or observations'
            return False
        now = time.time_ns()
        if not self.tried:
            self.tried = True
            self.model = self.fit(s.odom,half,now)
        if self.model is None:
            return False
        measured,arc,r,marks,origin,seq,oldest = self.model
        if (not 0 <= now-oldest <= 9_500_000_000 or
                math.dist(origin[:2],s.odom[:2])>.006 or abs(wrap(origin[2]-s.odom[2]))>.035):
            self.why = 'expired approach'
            return False
        stamp = m.get('z19_capture',0)
        if not (stamp > self.live and 0 <= now-stamp <= 300_000_000):
            return False
        prev,self.live = self.live,stamp
        # Require two current images of the same real mark. Never update a
        # stored camera timestamp or count an old observation as a live row.
        hits = {i for i,p in enumerate(marks)
                if any(math.dist(p,q)<=.022 for q in m.get('z19_spots',()))}
        ok = self.last_match and hits.intersection(self.last_match) and stamp-prev<=400_000_000
        self.last_match = hits
        if not ok:
            self.why = f'confirming clipped paint ({len(hits)} matches)'
            return False
        end = (*arc[-1],origin[2]+math.pi/2)
        path = list(measured)+arc+[apply(end,(i*.02,0.)) for i in range(1,int(tail/.02)+1)]
        # Preserve all original measured-arc distance and exit checks.
        crossing.approve(j,s,path,polyline)
        crossing.r5_k = 1/r
        crossing.r5_added = polyline(path).length-polyline(measured).length
        crossing.support_meta = dict(method='live_inner_arc', source='z19_approach_rechecked',
            live=0, saved_marks=len(marks), observation_seq=seq, inner_odom=marks,
            age_s=round((now-oldest)*1e-9,3), measured_end_m=polyline(measured).length,
            exit_xy_odom=arc[-1], recheck_ns=stamp)
        crossing.inner_reason = 'z19 west: verified approach arc'
        return True
