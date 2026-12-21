"""Station selection and terminal camera measurements, independent of steering.

Static board data is read only before the controller starts. EndPaint runs in
wheel odometry, sees only the final goal, and can only inform stopping.
"""
from collections import deque
from statistics import median
import math

from amode_drive.geometry import apply, compose, inverse, wrap
from amode_drive.linememory import LineMemory
from right_turns_z15 import RightTurn
from station_paint_z20 import StationPaint, MERGE_KEYS


def identify(graph, pose, *, departure=False):
    if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
        raise ValueError('invalid station pose')
    # The minimum lane-centre spacing is 195 mm. The snap disk never reaches
    # the centre divider. An arbitrary road click retains the original planner.
    near = []
    for i in range(1,13):
        k = 'S'+str(i)
        if k not in graph.places:
            continue
        xy, lane_id = graph.places[k]
        distance = math.dist(pose[:2],xy)
        if distance > (.075 if departure else .060) + 1e-8:
            continue
        lane = graph.lanes[lane_id]
        centre = tuple(lane.at(lane.project(xy)[0]))
        if math.dist(xy,centre[:2]) > .002:
            raise ValueError('station lane registration mismatch '+k)
        if departure and abs(wrap(pose[2]-centre[2])) > math.radians(30):
            continue
        near.append((distance, k, centre))
    if len(near) != 1:
        return '', pose
    return near[0][1], near[0][2]


def reserved_bay(pose, bays):
    return any(abs(pose[0]-x) <= .10 and abs(pose[1]-y) <= .095
               for x,y,_ in bays.values())


def near_terminal(pose, target, name):
    x,y,h = compose(inverse(target), pose)
    return (math.hypot(x,y) <= .050 and abs(h) <= math.radians(15)
            and (name != 'S3' or x <= .015)
            and (name != 'S10' or x <= .025)
            and (name != 'S4' or x >= -.018))


# Camera centre of the painted bar, not the board lanelet boundary. A
# station has *one* applicable bar, before a known merge; side streets do not.
_YIELD = {'S1': (MERGE_KEYS[0],.160),
          'S3': (MERGE_KEYS[1],.100),
          'S4': (MERGE_KEYS[2],.220)}


def terminal_error(goal,pose):
    x,y,h = compose(inverse(goal),pose)
    return -x,-y,h


class EndPaint:
    """Recover longitudinal range at a difficult final yield using fresh paint.

    Vision must agree over several current-stage frames. Do not widen the
    odometry corridor and do not transform any point into a steering command.
    """
    def __init__(self,name,goal,token,start):
        self.name,self.goal,self.token,self.start = name,goal,token,start
        self.reference = _YIELD.get(name)
        self.bars = deque(maxlen=5)
        self.bar_stamp = self.guide_stamp = -math.inf
        self.guide = self.measured = None
        self.classic = LineMemory()
        self.stop_stamp = self.confirmed_at = -math.inf
        self.bad = False
        self.lane_at = -math.inf

    def _stripe(self,s,frame,now):
        """Validate a continuous 195 mm stripe, not three joined zebra marks."""
        if now <= self.bar_stamp or not -.025 <= s.t-now <= .30:
            return
        if now-self.bar_stamp > .38:
            self.bars.clear()
        self.bar_stamp = now
        sample = frame.get('station_bar')
        if not sample or len(sample)!=3 or not all(math.isfinite(z) for z in sample):
            return
        # Transform with odometry at exposure, not callback time.
        point = compose(frame['pose'],sample)
        x,y,theta = compose(inverse(s.odom),point)
        if not (.125 < x < .50 and abs(y) < .062 and abs(theta) < .22):
            return
        if self.bars and (math.dist(self.bars[-1][1][:2],point[:2]) > .028
                          or abs(wrap(self.bars[-1][1][2]-point[2])) > .12):
            self.bars.clear()
            self.bad = True
        self.bars.append((now,point,s.odom[:2]))

    def _stripe_estimate(self,s):
        if len(self.bars) < 3:
            return None
        first,last = self.bars[0],self.bars[-1]
        if last[0]-first[0] > .88 or s.t-last[0] > .36:
            return None
        if max(math.dist(p[:2],last[1][:2]) for _,p,_ in self.bars) > .019:
            return None
        x,y = (median(p[axis] for _,p,_ in self.bars) for axis in (0,1))
        return (x,y), math.dist(first[2],last[2])

    def observe(self,s,frame,lane_proof):
        self.bad = False
        ahead,side,h = terminal_error(self.goal,s.odom)
        if not self.reference or not (-.12 <= ahead <= .31 and abs(side) < .182 and abs(h) <= .27):
            return None
        key,gap = self.reference
        if lane_proof:
            self.lane_at = s.t
        if s.stop is not None and s.stop_t > self.stop_stamp and 0 <= s.t-s.stop_t <= .32:
            self.stop_stamp = s.stop_t
            x,y = apply(inverse(s.odom),s.stop)
            if .13 <= x <= .52 and abs(y) < .058 and abs(x-gap-ahead) <= .105:
                self.classic.add(s.stop,s.odom[:2])
                if self.classic.line is not None:
                    if math.dist(self.classic.line,s.stop)<1e-6:
                        self.confirmed_at = s.stop_t
                    else:
                        self.bad = True
        ns = frame.get('ns') or 0
        now = ns*1e-9
        if (frame.get('goal_id') == self.token and now >= self.start and frame.get('pose')
                and -.025 <= s.t-now <= .30):
            self._stripe(s,frame,now)
            # For a large odometry offset, the centre of the current visual
            # corridor provides a search window only. The camera provides range.
            if self.guide is None and .015 <= ahead+gap+.020 <= .345:
                ref = apply((s.odom[0],s.odom[1],self.goal[2]),(ahead+gap+.020,0.))
                self.guide = StationPaint(RightTurn(key,(*ref,self.goal[2]),self.token,self.start))
            if self.guide is not None:
                observed = self.guide.observe(s,frame)
                if self.guide.why == 'transverse rows disagree with curved guide':
                    self.bad = True
                if observed is not None:
                    if self.measured and math.dist(self.measured,observed)>.040:
                        self.bad = True
                    self.measured = observed
                    self.guide_stamp = now
        bar = self._stripe_estimate(s)
        guide = self.measured if 0 <= s.t-self.guide_stamp <= .42 else None
        classic = self.classic.line if 0 <= s.t-self.confirmed_at <= .40 else None
        frame_inv = inverse(s.odom)
        candidates = []
        if guide is not None:
            candidates.append((guide,self.guide.source))
        if bar is not None:
            candidates.append((bar[0],'bar'))
        if classic is not None:
            candidates.append((classic,'stripe_memory'))
        if not candidates:
            return None
        offsets = [apply(frame_inv,p) for p,k in candidates]
        lengths = [p[0] for p in offsets]
        # The stop detector measures the near edge, the band estimator the centre.
        if max(lengths)-min(lengths) > .037:
            self.bad = True
            return None
        if (not bar and not guide) or abs(offsets[0][1]) > .055:
            return None
        if guide is None and (bar[1] < .012 or (classic is None and s.t-self.lane_at > .55)):
            return None
        if not bar and not classic and (s.t-self.lane_at > .48 or self.guide.source not in ('outer_guide','yield_bar_row')):
            return None
        if abs(side) > .09 and not (bar or (guide is not None and classic is not None)):
            return None
        if abs(side) > .09 and s.t-self.lane_at > .60 and guide is None:
            return None
        x = offsets[1 if bar and guide is not None else 0][0]
        err = x-gap
        if abs(ahead-err) > .095 or abs(h) > math.radians(14):
            self.bad = True
            return None
        return dict(kind='+'.join(k for _,k in candidates), along_m=round(err,4),
                    odom_along_m=round(ahead,4), odom_side_m=round(side,4))
