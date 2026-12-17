"""Last-resort measured inner row at the west x_w_n stop, per V2L stage."""
import math
import time
from collections import Counter, deque
from statistics import median

from amode_drive.geometry import apply, inverse, wrap
from entry_r4_path import guide_route


_HALF = .0975                 # paint to centre on the 195 mm print
_AGE = 9_500_000_000
_FRESH = 300_000_000


def west_spots(finder, pose):
    """Return compact white components in odom. No heading from a clipped blob."""
    n, _, stats, centres = finder.cv2.connectedComponentsWithStats(finder.floor_white, 8)
    out = []
    for k in range(1, n):
        col, row, w, h, area = map(int, stats[k])
        if area < 2 or area > 45 or max(w, h) > 10 or min(w, h) > 7:
            continue
        u, v = centres[k]
        x = float(finder.X1 - (v+.5)*finder.RES)
        y = float(finder.Y1 - (u+.5)*finder.RES)
        if not (.155 <= x <= .69 and .015 <= y <= .355):
            continue
        visible = finder.floor_visible[max(0,row-1):row+h+1, max(0,col-1):col+w+1]
        clip = visible.shape != (h+2,w+2) or not visible.all()
        if not clip and (area < 5 or min(w,h) < 2):
            continue
        out.append((*apply(pose,(x,y)), int(clip)))
    return out if len(out) <= 32 else []


def _frame(m, goal, now):
    stamp, ns, seq = (m.get(k) for k in ('z19_capture','frame_time_ns','seq'))
    pose = m.get('pose_odom') or ()
    spots = m.get('z20_west_spots', m.get('z19_spots')) or ()
    if not (goal and m.get('left_goal_id') == goal
            and all(type(t) is int for t in (stamp,ns,seq))
            and 0 <= now-stamp <= _FRESH and 0 <= now-ns <= _FRESH
            and -50_000_000 <= ns-stamp <= _FRESH
            and isinstance(pose,(tuple,list)) and len(pose) == 3
            and all(type(n) in (float,int) and math.isfinite(n) for n in pose)
            and isinstance(spots,(tuple,list)) and len(spots) <= 32):
        return None
    marks = [(p[0],p[1],bool(p[2]) if len(p)==3 else False) for p in spots
             if isinstance(p,(tuple,list)) and len(p) in (2,3)
             and all(type(n) in (float,int) and math.isfinite(n) for n in p)]
    return stamp, ns, seq, pose, marks


def _groups(rows, pose, anchor, now):
    frame, groups = inverse(pose), []
    for stamp, _, _, old, pts in rows:
        dx,dy = apply(frame,old[:2])
        if not (0 < now-stamp <= _AGE-400_000_000 and -.17 <= dx <= .008
                and abs(dy) <= .030 and abs(wrap(old[2]-pose[2])) <= .15):
            continue
        for ox,oy,clip in pts:
            x,y = apply(frame,(ox,oy))
            if not (-.037 <= x-anchor <= .255 and .036 < y < .35):
                continue
            close = [g for g in groups if math.dist(g[0][:2],(x,y)) <= .016]
            if close:
                g = min(close, key=lambda g: math.dist(g[0][:2],(x,y)))
                if g[-1][3] != stamp:
                    g.append((x,y,clip,stamp))
            elif len(groups) < 48:
                groups.append([(x,y,clip,stamp)])
            else:
                return []
    repeated = []
    for g in groups:
        if len(g) < 2:
            continue
        full = [p for p in g if not p[2]]
        reliable = full if len(full) >= 2 else g
        repeated.append((median(q[0] for q in reliable), median(q[1] for q in reliable),
                         len(full), frozenset(q[3] for q in g)))
    return sorted(repeated,key=lambda p:p[0])


def _candidate(row, ri, cx, cy, anchor):
    # Angles in the stopped camera frame. Neighbours are ~44 mm apart.
    if len(row)<3 or row[0][0] > .56 or row[-1][0]-row[0][0] < .385:
        return None
    if sum(p[2] >= 2 for _,_,p in row) < 2:
        return None
    stamps = Counter(t for _,_,p in row for t in p[3])
    if len(stamps) < 3 or sum(cnt >= 2 for cnt in stamps.values()) < 2:
        return None
    missing, spacing = 0, 0.
    for (a,_,p), (b,_,q) in zip(row,row[1:]):
        gap = ri*(b-a)
        if .028 <= gap <= .060:
            pitch = .044
        elif .073 <= gap <= .104 and not missing:
            missing, pitch = 1, .088
        else:
            return None
        h = math.atan2(q[1]-p[1],q[0]-p[0])
        if abs(wrap(h-(a+b)*.5)) > .32:
            return None
        spacing += ((gap-pitch)/.013)**2
    # A straight stripe with perspective noise must not become a left bend.
    x,y = row[0][2][:2]
    dx,dy = row[-1][2][0]-x, row[-1][2][1]-y
    chord = math.hypot(dx,dy)
    sag = max(((p[0]-x)*dy-(p[1]-y)*dx)/chord for _,_,p in row[1:-1])
    expected = ri - math.sqrt(max(0.,ri*ri-(chord*.5)**2))
    if sag < max(.002, .40*expected):
        return None
    rms = math.sqrt(sum(err*err for _,err,_ in row)/len(row))
    if rms > .0055:
        return None
    cost = ((rms/.004)**2 + ((cx-anchor)/.027)**2 + ((cy-ri-_HALF)/.036)**2
            + ((ri-.195)/.015)**2 + spacing/len(row) + .4*missing)
    return len(row), -cost, cx, cy, ri+_HALF, rms, row


def _fit(points, anchor):
    choices = []
    for i,a in enumerate(points):
        for b in points[i+2:]:
            dx,dy = b[0]-a[0], b[1]-a[1]
            chord = math.hypot(dx,dy)
            if not (.069 <= chord <= .30 and dx > .043 and dy > .012):
                continue
            for mm in range(177,214,6):
                ri = mm*.001
                f = math.sqrt(ri*ri - .25*chord*chord)/chord
                cx,cy = (a[0]+b[0])*.5-dy*f, (a[1]+b[1])*.5+dx*f
                if abs(cx-anchor) > .040 or abs(cy-ri-_HALF) > .045:
                    continue
                start = math.atan2(a[0]-cx,cy-a[1])
                finish = math.atan2(b[0]-cx,cy-b[1])
                if not .012 <= start < finish <= 1.555:
                    continue
                row = []
                for p in points:
                    angle = math.atan2(p[0]-cx,cy-p[1])
                    err = math.hypot(p[0]-cx,p[1]-cy)-ri
                    if start <= angle <= finish and abs(err) <= .009:
                        row.append((angle,err,p))
                row.sort(key=lambda z:z[0])
                # Allow irrelevant paint beyond the fitted interval, never
                # cherry-pick unrelated points across large gaps inside it.
                choice = _candidate(row,ri,cx,cy,anchor)
                if choice:
                    choices.append(choice)
    if not choices:
        return None, 'no repeated arc with correct dash pitch'
    choices.sort(key=lambda c:c[:2],reverse=True)
    count,score,cx,cy,r,_,_ = choices[0]
    for n,value,x,y,radius,_,_ in choices[1:]:
        if n < count or value < score-.8:
            break
        if math.dist((cx+r,cy),(x+radius,y)) > .033:
            return None, 'ambiguous outlet'
    return choices[0], 'row confirmed'


class WestRows:
    def __init__(self, goal):
        self.goal = goal
        self.rows = deque(maxlen=96)
        self.line = self.model = None
        self.capture = self.latest = self.seq = 0
        self.previous = None
        self.tried = False
        self.why = 'collecting west marks'

    def collect(self, packet, line):
        if line is not None:
            if self.line is not None and math.dist(self.line,line) > .025:
                self.rows.clear()
            self.line = tuple(line)
        if not packet or not 0 <= time.monotonic()-packet[0] <= .30:
            return
        frame = _frame(packet[1],self.goal,time.time_ns())
        if frame is None:
            return
        stamp,ns,seq,_,pts = frame
        if stamp > self.capture and ns > self.latest and seq > self.seq:
            self.capture,self.latest,self.seq = stamp,ns,seq
            if pts:
                self.rows.append(frame)

    def _measure(self, pose, line, half, now):
        x,_ = apply(inverse(pose),line)
        if not .060 <= x <= .160:
            self.why = 'stop distance mismatch'
            return None
        anchor = x+.130
        points = _groups(self.rows,pose,anchor,now)
        if not 3 <= len(points) <= 14:
            self.why = f'{len(points)} repeated marks'
            return None
        result,self.why = _fit(points,anchor)
        if result is None:
            return None
        _,_,cx,cy,r,rms,row = result
        def knot(a):
            return (*apply(pose,(cx+r*math.sin(a),cy-r*math.cos(a))), pose[2]+a)
        knots = [knot(a) for a,_,_ in row]
        measured,reason = guide_route(pose,knots,None,half)
        if not measured:
            self.why = reason
            return None
        if len(measured)<2 or math.dist(measured[-1],knots[-1][:2]) > .001:
            self.why = 'measured connector gap'
            return None
        end = math.atan2(measured[-1][1]-measured[-2][1],measured[-1][0]-measured[-2][0])
        if abs(wrap(end-knots[-1][2])) > math.radians(12):
            self.why = 'measured connector heading'
            return None
        last = row[-1][0]
        n = max(1,math.ceil(r*(math.pi/2-last)/.010))
        arc = [knot(last+(math.pi/2-last)*i/n)[:2] for i in range(1,n+1)]
        marks = [apply(pose,p[:2]) for _,_,p in row]
        used = set().union(*(p[3] for _,_,p in row))
        seq = max(q[2] for q in self.rows if q[0] in used)
        return measured,arc,r,rms,marks,tuple(pose),seq,min(used)

    def recover(self, crossing, j, s, m, half, polyline, tail):
        line = j.lines.approach_line if getattr(j.lines,'on_exit',False) else j.lines.line
        if (not j.passed or crossing.have_route or not self.rows or self.line is None
                or line is None or math.dist(self.line,line) > .025
                or math.dist(crossing.entry[:2],s.odom[:2]) > .008
                or abs(wrap(s.odom[2]-crossing.entry[2])) > .04):
            self.why = 'no matched stationary west approach'
            return False
        now = time.time_ns()
        frame = _frame(m,self.goal,now)
        if frame is None:
            self.why = 'waiting for current goal camera frame'
            return False
        stamp,ns,seq,pose,pts = frame
        if stamp <= self.capture or ns <= self.latest or seq <= self.seq:
            return False
        self.capture,self.latest,self.seq = stamp,ns,seq
        if not self.tried:
            self.tried = True
            self.model = self._measure(s.odom,line,half,now)
        if self.model is None:
            return False
        measured,arc,r,rms,marks,origin,obs_seq,oldest = self.model
        if (not 0 <= now-oldest <= _AGE or any(
                math.dist(origin[:2],p[:2])>.008 or abs(wrap(origin[2]-p[2]))>.04
                for p in (s.odom,pose))):
            self.why = 'approach expired or moved'
            return False
        hits = {i for i,point in enumerate(marks)
                if any(math.dist(point,p[:2]) <= .018 for p in pts)}
        previous,self.previous = self.previous,(stamp,hits)
        if not (previous and 30_000_000 <= stamp-previous[0] <= 350_000_000
                and len(hits & previous[1]) >= (1 if len(marks) >= 4 else 2)):
            self.why = f'checking same current marks ({len(hits)})'
            return False
        end = (*arc[-1],origin[2]+math.pi/2)
        path = list(measured)+arc+[apply(end,(i*.02,0.)) for i in range(1,int(tail/.02)+1)]
        length = polyline(measured).length
        crossing.approve(j,s,path,polyline)
        crossing.r5_k, crossing.r5_added = 1/r, j.line.length-length
        crossing.support_meta = dict(method='live_inner_arc',source='z20_west_rows',
            live=0,saved_marks=len(marks),observation_seq=obs_seq,inner_odom=marks,
            age_s=round((now-oldest)*1e-9,3),measured_end_m=length,rms_mm=round(rms*1000,2),
            exit_xy_odom=arc[-1],recheck_ns=stamp,recheck_matches=len(hits & previous[1]))
        self.why = 'measured approach and current paint agree'
        crossing.inner_reason = 'z20 west: '+self.why
        return True
