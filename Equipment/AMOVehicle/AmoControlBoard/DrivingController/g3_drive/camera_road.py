"""Visual decisions between LK5 and the intersection / change controllers.

All poses in this module are wheel odometry, never map or board coordinates.
There is no graph, planner path, waypoint or AMCL pose in this interface.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from amode_drive.geometry import Polyline, apply, apply_all, compose, inverse, wrap
from right_final_map import observed_boundary_points


def observed_exit(s):
    """A fresh longitudinal road stripe, seen after the change of direction."""
    if not -.05 <= s.t-s.lane_t < .32:
        return False
    for border in observed_boundary_points(s.lane):
        pts = [(x,y) for x,y in apply_all(inverse(s.odom), border)
               if .10 < x < .44 and .025 < abs(y) < .17]
        if len(pts) < 3:
            continue
        pts.sort()
        dx = pts[-1][0]-pts[0][0]
        if dx >= .095 and max(y for _,y in pts)-min(y for _,y in pts) <= .24*dx:
            return True
    return False


def _dash_row(dashes, sign):
    pts = [(x,y) for x,y,u,v in dashes if abs(u) > .88 and
           .14 <= x <= .74 and .024 < y*sign < .185]
    if len(pts) < 3:
        return None
    mx, my = (sum(v)/len(v) for v in zip(*pts))
    if max(x for x,y in pts)-min(x for x,y in pts) < .10:
        return None
    m = sum((x-mx)*(y-my) for x,y in pts)/sum((x-mx)**2 for x,y in pts)
    b = my-m*mx
    if abs(m) > .31 or max(abs(y-m*x-b) for x,y in pts) > .014:
        return None
    return m, b, min(x for x,y in pts), max(x for x,y in pts)


@dataclass(frozen=True)
class Bend:
    points: tuple
    centre: tuple
    radius: float
    width: float
    exit_yaw: float
    src: str
    t: float

    def matches(self, other):
        return (self.src == other.src and abs(self.radius-other.radius) < .04
                and math.dist(self.centre, other.centre) < .055
                and abs(wrap(self.exit_yaw-other.exit_yaw)) < .18)


def opening(frame):
    """Right fork into a two-lane street, with its inside curb outside the FOV.

    Estimate the incoming axis from parallel rows, the outgoing axis from
    the far island edge. The selected outlet is one and a half lane widths
    inside that edge. Fit a tangent connection in the measured opening.
    """
    far = frame.get('mouth')
    left, right = (_dash_row(frame['dashes'], k) for k in (1,-1))
    if not far or not left or not right:
        return
    lo, hi = max(left[2], right[2]), min(left[3],right[3])
    if hi-lo < .085 or abs(left[0]-right[0]) > .105:
        return
    slope, offset = (left[0]+right[0])/2, (left[1]+right[1])/2
    h = math.atan(slope)
    origin = (0., offset, h)
    width = ((left[0]-right[0])*(lo+hi)/2 + left[1]-right[1])*math.cos(h)
    angle = wrap(h-far['heading'])
    if not (.155 <= width <= .225 and abs(offset) < .075 and
            abs(angle-math.pi/2) < .23 and far['span_m'] >= .08):
        return
    fx, fy = apply(inverse(origin), far['corner'])
    # The transverse edge must terminate alongside the right row, not
    # across our travel lane. Do not use the first visible dash as a corner.
    if not (.48*width < -fy < 1.15*width and -.04 < far['corner'][0]-right[3] < .25):
        return
    ca, sa = math.cos(angle), math.sin(angle)
    cross = fx + (fy*ca - 1.5*width)/sa
    # The lateral reach to the measured corner plus half the current
    # lane width sets the rounding. No stored bend radius or approach lead.
    radius = -fy + .5*width
    lead = cross-radius*math.tan(angle/2)
    if not -.04 <= lead <= .32:
        return
    pts = [(-.10, 0.), (lead, 0.)]
    for i in range(1, 37):
        a = angle*i/36
        pts.append((lead+radius*math.sin(a),radius*(math.cos(a)-1)))
    ref = compose(frame['pose'],origin)
    return Bend(tuple(apply_all(ref,pts)),apply(ref,(lead,-radius)),radius,
                width,wrap(ref[2]-angle),'camera_opening',frame['ns']*1e-9)


def curb(frame):
    """A continuous, right-hand inner stripe, offset by the camera half-width."""
    c = frame.get('curb')
    if not c or c['side'] != 'right' or c['span_deg'] < 28 or c['rms'] > .004:
        return
    r, x, y = c['radius'], c['cx'], c['cy']
    if not -.04 < x < .36 or abs(y+r) > .06:
        return
    pts = [(-.10,y+r),(x,y+r)]
    pts.extend((x+r*math.sin(i*math.pi/72), y+r*math.cos(i*math.pi/72))
               for i in range(1,37))
    pose = frame['pose']
    return Bend(tuple(apply_all(pose,pts)),apply(pose,(x,y)),r,
                2*c['lane_offset'],wrap(pose[2]-math.pi/2),'camera_curb',frame['ns']*1e-9)


def _matches_lane(s, line, width):
    """Revalidate the turn using measured stripe support, including its exit."""
    if not -.05 <= s.t-s.lane_t <= .32:
        return False
    for border in observed_boundary_points(s.lane):
        hits = {1:[], -1:[]}
        for p in border:
            x, y = apply(inverse(s.odom), p)
            if not (.1 < x < .55 and abs(y) < .40):
                continue
            at, off = line.project(p)
            if at >= line.length-.005:
                # The last tangent is used only to check measured outlet paint.
                dx, off = apply(inverse(line.at(line.length)),p)
                if dx > .40:
                    continue
                at += dx
            if abs(abs(off)-width*.5) <= .029:
                hits[1 if off>0 else -1].append(at)
        if any(len(v)>=3 and max(v)-min(v)>.072 for v in hits.values()):
            return True
    return False


class Connector:
    """Only an observed branch can take steering away from ordinary LK5."""
    def __init__(self, ident, start):
        self.ident, self.start = ident, start
        self.pending = self.chosen = self.line = None
        self.last = self.support = -math.inf
        self.support_pose = None
        self.cue = False

    def observe(self, s, packet, merging):
        f = packet.get('road') or {}
        stamp = f.get('ns',0)*1e-9
        if (f.get('goal_id') != self.ident or stamp <= self.last or stamp < self.start
                or not -.05 <= s.t-stamp <= .35):
            return
        self.last = stamp
        if not merging and not self.chosen:
            right = _dash_row(f['dashes'],-1)
            if right and right[2] <= .325 and _dash_row(f['dashes'],1):
                # Pause rather than continuing straight through an ambiguous fork.
                self.cue = True
        sample = curb(f) if merging else opening(f)
        if not merging and sample is None:
            # A visible inner curb can also prove a right turn if the
            # opening has independently been identified by broken paint.
            if _dash_row(f['dashes'],-1) and f.get('mouth'):
                sample = curb(f)
        if self.chosen:
            if sample and sample.matches(self.chosen) and stamp > self.support:
                self.support, self.support_pose = stamp, s.odom
            return
        if sample is None:
            return
        self.cue = True
        prev, self.pending = self.pending, sample
        if not prev or not 0.04 <= stamp-prev.t <= .48 or not sample.matches(prev):
            return
        self.chosen, self.line = sample, Polyline(sample.points)
        self.support, self.support_pose = stamp, s.odom

    def local(self, s):
        target = self.chosen
        if not target:
            return
        if s.lane_t > self.support and _matches_lane(s,self.line,target.width):
            self.support, self.support_pose = s.lane_t, s.odom
        age = max(0., s.t-self.support)
        blind = math.dist(s.odom[:2],self.support_pose[:2])
        if age > 2.3 or blind > .085:
            return
        path = Polyline(apply_all(inverse(s.odom),target.points))
        at, off = path.project((0.,0.))
        if abs(off) > .067 or abs(path.at(at)[2]) > .48:
            raise ValueError('outside camera connector')
        remaining = path.length-at
        if remaining < .033:
            return
        return path, at, age, blind, target.src
