"""G3 right turns. All runtime points are in wheel odometry or the car frame.

The one-time hints limit which paint can belong to this junction. A hint alone
cannot select a path. Each new stage starts with empty observation buffers.
"""
from dataclasses import replace
import math
from statistics import median

from amode_drive.geometry import apply, apply_all, compose, inverse, wrap


R = .2475
HALF = .0975
QUARTER = math.pi / 2
EAST = 'turn_e_to_right'
NORTH = 'turn_n_to_top'
MERGES = (EAST, NORTH)
WEST = 'turn_left_to_w'
BR, BL = 'br_in', 'bl_in'


def turn_windows(odom_from_board):
    # Tangent stations on the registered G3 print, not the planner polyline.
    return {key: compose(odom_from_board, pose) for key, pose in {
        EAST: (1.860, .820, 0.),
        NORTH: (1.3175, 1.645, QUARTER),
        BR: (2.1075, .385, -QUARTER),
        BL: (.580, .1375, math.pi),
        WEST: (.3325, .5725, QUARTER),
    }.items()}


def clip(x, bound):
    return max(-bound, min(bound, x))


def quarter(tangent, tail):
    # Straight approach, tangent-continuous clockwise curve, short exit.
    samples = [(-.40, 0.)]
    for i in range(31):
        a = QUARTER * i / 30
        samples.append((R * math.sin(a), R * (math.cos(a) - 1)))
    samples.extend((R, -R - tail * i / 8) for i in range(1, 9))
    return apply_all(tangent, samples)


def crosswise(pts, pose):
    """Reject a transverse stripe BEFORE LaneChoice remembers it.

    Only consider the near segment. The far end of a valid bend can be
    perpendicular. Input is the raw observation, without LK5's rear extension.
    """
    if not pts or len(pts) < 3:
        return False
    near = [(x, y) for x, y in apply_all(inverse(pose), pts)
            if .015 < x < .36 and abs(y) < .20]
    if len(near) < 3:
        return False
    xs, ys = zip(*near)
    width = max(ys) - min(ys)
    return width >= .070 and max(xs) - min(xs) < .42 * width


def forward(pts, pose):
    """The saved *near* segment must extend ahead, without a lateral hook."""
    local = apply_all(inverse(pose), pts)
    ahead = [(x, y) for x, y in local if .025 < x < .24]
    if len(ahead) < 2 or max(x for x, _ in ahead) < .095:
        return False
    if any(abs(y) > .055 + .36*x for x, y in ahead[:6]):
        return False
    return not crosswise(pts, pose)


class RightTurn:
    def __init__(self, key, window, token, start):
        self.key, self.ref = key, window
        self.token, self.start = token, start
        self.line = self.arc = self.vote = None
        self.curb_vote = None
        self.last_stamp = -math.inf
        self.near = False
        self.noted = set()

    def position(self, pose):
        return compose(inverse(self.ref), pose)

    def frame(self, road, now):
        t = road.get('ns', 0) * 1e-9
        return (road.get('goal_id') == self.token and road.get('pose') is not None
                and t >= self.start and -.05 <= now-t < .35)

    def filter(self, s):
        if crosswise(s.edge, s.odom):
            s = replace(s, edge=None, edge_t=-math.inf)
        if crosswise(s.lane, s.odom):
            s = replace(s, lane=None, lane_t=-math.inf)
        return s

    def observe_line(self, s, distance):
        """Refresh a short approach tangent only from fresh longitudinal paint."""
        rx, ry, heading = self.position(s.odom)
        if abs(heading) > .38:
            return
        inv = inverse(self.ref)
        for pts, stamp in ((s.lane, s.lane_t), (s.edge, s.edge_t)):
            if not pts or not -.05 <= s.t-stamp <= .30 or stamp < self.start:
                continue
            if self.line and stamp <= self.line[0]:
                continue
            near = [(x-rx, y) for x, y in apply_all(inv, pts)
                    if .035 < x-rx < .36 and abs(y-ry) <= .080]
            if len(near) < 3:
                continue
            x0, y0 = min(near)
            x1, y1 = max(near)
            if x1-x0 < .09 or abs(y1-y0) > .24*(x1-x0):
                continue
            slope = (y1-y0)/(x1-x0)
            centre = median(y - x*slope for x, y in near)
            if (abs(centre-ry) > .046 or
                    max(abs(y-centre-x*slope) for x,y in near) > .017):
                continue
            # Smooth the lateral estimate. Do not integrate heading noise from
            # the zebra bars or steer into the depot opening.
            if self.line and stamp-self.line[0] < .70:
                centre = .7*self.line[2] + .3*centre
            self.line = (stamp, distance, centre)
            return

    def tangent(self, s, distance):
        if not self.line:
            return None
        t, d, y = self.line
        x, lateral, heading = self.position(s.odom)
        # Cross the gap at the depot using only this stage's last measured
        # longitudinal line. Repeated observations do not refresh its age.
        depot = self.key == BL and -.50 < x < 0.
        if (s.t-t > (7.5 if depot else 6.) or distance-d > (.35 if depot else .245) or abs(heading) > .39
                or abs(y-lateral) > .060):
            return None
        return apply_all(self.ref, [(x+.04*i, y) for i in range(-2, 10)])

    def curb(self, s, road, distance):
        """Independent second source when the dashed guide is clipped."""
        if self.arc or not self.frame(road, s.t):
            return
        c = road.get('curb') or {}
        if (c.get('side') != 'right' or c['span_deg'] < 36 or c['rms'] > .004
                or abs(c['radius'] - c['lane_offset'] + HALF - R) > .045):
            return
        centre = apply(road['pose'], (c['cx'], c['cy']))
        x, y = apply(inverse(self.ref), centre)
        rx, ry, heading = self.position(s.odom)
        if not (-.34 < rx < .10 and abs(ry) < .09 and abs(heading) < .55
                and abs(x) <= .080 and abs(y+R) <= .060):
            return
        # Separate the curb and dash votes. Two detections from the same
        # image cannot corroborate one another.
        stamp = road['ns'] * 1e-9
        old = self.curb_vote
        if old and stamp <= old[0]:
            return
        self.curb_vote = (stamp, x, y)
        if (old and .025 <= stamp-old[0] <= .42
                and math.dist(old[1:], (x, y)) < .035):
            self.lock(s.t, distance, .5*(old[1]+x), .5*(old[2]+y)+R, 'curb')

    def confirm(self, stamp, now, distance, along, side, label):
        """Two distinct camera frames with matching tangent estimates."""
        if self.arc or stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        prev = self.vote
        self.vote = (stamp, along, side, label)
        if (not prev or not .025 <= stamp-prev[0] <= .42 or label != prev[3]
                or abs(prev[1]-along) > .055 or abs(prev[2]-side) > .045):
            return
        self.lock(now, distance, .5*(prev[1]+along), .5*(prev[2]+side), label)

    def lock(self, now, distance, along, side, label):
        # A noisy far edge can move the measured station. Regularise its
        # longitudinal error against the start-time hint, keep camera lateral.
        dx = clip(.5*along, .030)
        dy = clip(side, .045)
        ref = compose(self.ref, (dx, dy, 0.))
        tail = .18 if self.key == BR else .12
        self.arc = (quarter(ref, tail), now, distance, label)

    def corner(self, s, road, distance):
        """Camera support for a bottom turn, projected onto the incoming axis.

        BR uses the camera's centre estimates. BL uses the divider on the left
        of lane 2. Ignore parking stripes outside the radius and tangent sector.
        """
        rx, ry, heading = self.position(s.odom)
        if self.arc or not -.25 < rx < .08 or abs(ry) > .09 or abs(heading) > .45:
            return
        if self.key == BL:
            if not self.frame(road, s.t):
                return
            obs = apply_all(road['pose'], [p[:2] for p in road.get('dashes', ())])
            sets = [(obs, road['ns']*1e-9, R+HALF, 'divider')]
        else:
            sets = [(s.edge, s.edge_t, R, 'edge'), (s.lane, s.lane_t, R, 'lane')]
        for pts, stamp, radius, name in sets:
            if not pts or stamp < self.start or not -.05 <= s.t-stamp < .35:
                continue
            # From a point on the arc, solve for its tangent station. A frame
            # of paint across the road does not supply an arc by itself.
            votes = []
            for x, y in apply_all(inverse(self.ref), pts):
                h = y-ry+R
                if not (.045 < x < radius+.11 and -.03 < h < .98*radius):
                    continue
                if abs(math.hypot(x, h)-radius) > .093:
                    continue
                lead = x-math.sqrt(max(0., radius*radius-h*h))
                if abs(lead) <= .11:
                    votes.append((lead, math.atan2(x,h)))
            if len(votes) < 3:
                continue
            station = median(v[0] for v in votes)
            span = [a for lead,a in votes if abs(lead-station) < .044]
            if len(span) >= 3 and max(span)-min(span) >= .19:
                self.confirm(stamp, s.t, distance, station, ry, name)
                return

    def west(self, s, road, distance, centre, radius):
        """Validate the measured guide circle before the preceding yaw can bias it."""
        if not self.frame(road, s.t) or self.arc:
            return
        x, y = apply(inverse(self.ref), centre)
        # Reject the unrelated circle visible from the depot aisle.
        if abs(x) > .135 or abs(y+radius) > .09:
            return
        self.confirm(road['ns']*1e-9, s.t, distance, x, y+radius, 'guide')
