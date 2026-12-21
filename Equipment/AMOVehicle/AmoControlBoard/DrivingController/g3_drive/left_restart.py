"""Short-lived evidence of a physically observed V2L stop at the current pose."""

import math
from dataclasses import dataclass
from statistics import median

from amode_drive.geometry import apply, inverse, wrap
from amode_drive.linememory import LineMemory


def _profile(points):
    """Body-frame lidar fingerprint. Lifting Pinky need not move the encoders."""
    bins = {}
    for x, y in points:
        r = math.hypot(x, y)
        if .05 < r < 3.:
            sector = math.floor(math.atan2(y, x)*18/math.pi) % 36
            bins.setdefault(sector, []).append(r)
    return {k: median(rs) for k, rs in bins.items() if len(rs) >= 2}


def _same_scene(first, second):
    overlap = first.keys() & second.keys()
    if len(overlap) < max(18, .75*len(first)):
        return False
    delta = [abs(first[k]-second[k]) for k in overlap]
    return median(delta) <= .018 and sum(d <= .04 for d in delta) >= .75*len(delta)


@dataclass(frozen=True)
class _Stop:
    time: float
    pose: tuple
    line: tuple
    scene: dict


class LeftRestart:
    """Never retain a steering command, signal decision, path or permission to move."""

    def __init__(self):
        self.proof = self.goal = None
        self.scene, self.seen_goals = {}, set()
        self.speed = math.inf
        self.pose = None
        self.odom_t = self.scan_t = self.odom_stamp = self.scan_stamp = -math.inf
        self.confirm = LineMemory()
        self.borrowed = False
        self.started = self.spot_t = -math.inf

    def odom(self, pose, speed, stamp, now):
        invalid = (not all(math.isfinite(v) for v in (*pose, speed, stamp, now))
                   or stamp <= self.odom_stamp)
        if invalid or not 0 <= now-self.odom_t <= .30:
            self.proof = None
            self.confirm.clear()
            if invalid:
                self.speed = math.inf
                return
        self.pose, self.speed, self.odom_stamp, self.odom_t = pose, abs(speed), stamp, now
        if self.proof and not self._stationary(now):
            self.proof = None

    def scan(self, points, stamp, now):
        if not math.isfinite(stamp) or stamp <= self.scan_stamp:
            self.proof, self.scene = None, {}
            return
        if not 0 <= now-self.scan_t <= .55:
            self.proof = None
        self.scan_stamp, self.scan_t = stamp, now
        self.scene = _profile(points)
        if self.proof and not _same_scene(self.proof.scene, self.scene):
            self.proof = None

    def _stationary(self, now):
        p = self.proof
        return (p is not None and 0 <= now-p.time <= 45.
                and 0 <= now-self.odom_t <= .30 and 0 <= now-self.scan_t <= .55
                and self.speed <= .01 and math.dist(self.pose[:2], p.pose[:2]) <= .012
                and abs(wrap(self.pose[2]-p.pose[2])) <= math.radians(3))

    def start(self, goal, now):
        """Called for every accepted start or cancellation, after driver.reset()."""
        self.confirm.clear()
        self.goal, self.started = goal, now
        self.borrowed = False
        if not goal or not self._stationary(now):
            self.proof = None
            self.seen_goals.clear()
            return None
        if goal in self.seen_goals:
            self.proof = None
            return None
        self.seen_goals.add(goal)
        self.borrowed = True
        return self.proof.line

    def spot(self, xy, stamp, now):
        # Independent corroboration from distinct camera frames. A controller
        # polling the same camera observation repeatedly cannot create a retry.
        if (self.goal and not self.borrowed and not self.proof and self.pose
                and isinstance(stamp, (int, float))
                and self.started <= stamp and self.spot_t < stamp
                and -.05 <= now-stamp <= .40 and 0 <= now-self.odom_t <= .30
                and all(math.isfinite(a) for a in xy)):
            self.spot_t = stamp
            if 0 < apply(inverse(self.pose), xy)[0] <= .65:
                self.confirm.add(xy, self.pose[:2])

    def capture(self, driver, now):
        j, line = driver.junction, driver.junction.lines.line
        if (not self.goal or self.borrowed or self.proof or j.passed or driver.held
                or line is None or self.confirm.line is None
                or math.dist(self.confirm.line, line) > self.confirm.agree_m
                or not 0 <= now-self.odom_t <= .30 or not 0 <= now-self.scan_t <= .35
                or not self.speed <= .01 or len(self.scene) < 18
                or driver.at_line_t is None or now-driver.at_line_t < .25):
            return
        ahead, side = apply(inverse(self.pose), line)
        gap = ahead-driver.config.limits.half_length-j.config.gap_m
        if -.015 <= gap <= .004 and abs(side) <= .06:
            self.proof = _Stop(now, self.pose, tuple(line), self.scene)
            self.seen_goals = {self.goal}
            self.confirm.clear()

    def valid(self, now):
        return self.borrowed and self._stationary(now)

    def depart(self):
        self.proof = self.goal = None
        self.borrowed = False
        self.confirm.clear()
