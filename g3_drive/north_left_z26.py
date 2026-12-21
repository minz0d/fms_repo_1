"""Observe TL-N left paint without calling any junction or motion method."""
from collections import deque
from dataclasses import dataclass, replace
import math
import time

from amode_drive.geometry import apply, inverse, wrap
from amode_live_turns import _left3_geometry, _left_route_from_fit
from left_paint import LeftPaint, fit_left_paint

LIVE_NS = 300_000_000
FRAME_GAP_NS = 400_000_000
REFERENCE_NS = 9_500_000_000  # same bounded approach interval as WestMemory


@dataclass(frozen=True)
class _Row:
    capture: int
    pose: tuple
    points: tuple
    fit: LeftPaint
    half: float
    reference_ns: int | None


def _agrees(a, b):
    return (a.half == b.half and abs(a.fit.radius-b.fit.radius) <= .020
            and math.dist(a.fit.center, b.fit.center) <= .020
            and math.dist(a.fit.exit_xy, b.fit.exit_xy) <= .020)


def _recheck_short(ref, pose, points, tangents, half):
    """Verify three live marks against a longer, independently fitted approach row.

    Never estimate radius from a short chord. The older circle is fixed, and
    all forward knots, including the last, must be supported by this image.
    """
    along, side = apply(inverse(ref.pose), pose[:2])
    fit = ref.fit
    if not (half == ref.half and -.006 <= along <= .10 and abs(side) <= .015
            and abs(wrap(pose[2]-ref.pose[2])) <= math.radians(4)
            and .20 <= fit.radius <= .32):
        return None, 'approach alignment changed'
    # Match the same consecutive, ordered marks. No subset search over
    # disconnected dots, predicted points or neighbouring rows.
    if not any(all(math.dist(points[k], ref.points[i+k]) <= .012 for k in range(3))
               for i in range(len(ref.points)-2)):
        return None, 'three current marks do not match approach'
    cx, cy = fit.center
    residuals = [math.dist(q, fit.center)-(fit.radius-half) for q in points]
    rms = math.sqrt(sum(d*d for d in residuals)/3)
    if rms > .0025 or max(map(abs, residuals)) > .004:
        return None, 'approach circle residual too large'
    yaw = pose[2]
    angles = [wrap(math.atan2(x-cx, cy-y)-yaw) for x, y in points]
    if (angles[0] < math.radians(-4) or angles[-1] > math.pi/2
            or angles[-1]-angles[0] < math.radians(15)
            or any(not 0 < b-a <= math.radians(54) for a, b in zip(angles, angles[1:]))
            or any(abs(wrap(math.atan2(v,u)-yaw-a)) > math.radians(18)
                   for (u,v), a in zip(tangents, angles))):
        return None, 'current tangents or sweep disagree with approach'
    return replace(fit, entry_yaw=yaw, start_yaw=yaw+angles[0], end_yaw=yaw+angles[-1],
                   indices=(0,1,2), rms=rms), 'approach rechecked'


class NorthLeft:
    """One stage, one camera epoch, one stop. This object has no command output."""

    def __init__(self, stage, start):
        self.stage, self.start = stage, int(start*1e9)
        self.epoch = self.line = self.token = None
        self.previous = self.reference = self.ready = None
        self.matches = deque(maxlen=3)
        self.info = {}

    def invalidate(self, reason):
        self.ready = self.previous = None
        self.matches.clear()
        self.info.update(ready=False, matches=0, reason=reason)

    def observe(self, m, pose, line, gap, half):
        """Run even while the signal gate is holding at zero. Never count a tick twice."""
        now = time.time_ns()
        if line is None or m.get('left_goal_id') != self.stage:
            self.reference = None
            self.invalidate('waiting for confirmed line and stage')
            return
        epoch = m.get('north_epoch')
        token = m.get('seq'), m.get('frame_time_ns'), m.get('north_capture_ns')
        seq, stamp, capture = token
        if not (type(epoch) is int and all(type(v) is int for v in token)
                and self.start <= capture <= now and self.start <= stamp <= now
                and now-min(stamp,capture) <= LIVE_NS):
            self.invalidate('no fresh north camera image')
            return
        ahead, side = apply(inverse(pose), line)
        room = ahead-gap
        if not (-.015 <= room <= .10 and abs(side) <= .06):
            self.reference = None
            self.invalidate('outside final approach')
            return
        if epoch != self.epoch or self.line is None or math.dist(line,self.line) > .025:
            self.epoch, self.line = epoch, tuple(line)
            self.token = self.previous = self.reference = None
            self.invalidate('new camera epoch or stop line')
        if token == self.token:
            return
        if self.token and not all(a > b for a,b in zip(token,self.token)):
            self.invalidate('out-of-order image')
            return
        if self.token and (seq != self.token[0]+1 or capture-self.token[2] > FRAME_GAP_NS):
            self.matches.clear()
            self.previous = None
        self.token, self.ready = token, None
        self.info = dict(seq=seq, ready=False, room_m=round(room,4))
        g = m.get('left_inner') or {}
        n = g.get('n_inner',0)
        p, t, c = (g.get(key) or () for key in ('inner_odom','tangents_odom','points_odom'))
        view = m.get('dash_view') or {}
        if (m.get('inner_reason') != 'observed inner boundary' or g.get('seq') != seq
                or g.get('frame_time_ns') != stamp or view.get('state') != 'confirmed'
                or view.get('live') != n or not 3 <= len(p) == len(t) == len(c) == n <= 12
                or any(len(q) != 2 or not all(map(math.isfinite,q)) for q in (*p,*t,*c))
                or any(math.hypot(*q) < .5 for q in t)):
            self.invalidate(m.get('inner_reason','missing current row') if not g else 'incomplete current marks')
            return
        p = tuple(map(tuple,p))
        reference_ns = None
        self.info.update(live=n, chord_mm=round(math.dist(p[0],p[-1])*1000,1))
        if n >= 4:
            fit = fit_left_paint(p, pose[2], half, tangents_odom=t)
            why = 'full row failed bend validation'
        else:
            fit, why = _left3_geometry(p,t,pose[2],half)
            self.info['three_geometry'] = why
            if why == 'chord below 90 mm':
                ref = self.reference
                if not ref or not 0 < now-ref.capture <= REFERENCE_NS:
                    self.invalidate('short chord without a recent verified approach')
                    return
                self.info['reference_ns'] = reference_ns = ref.capture
                fit, why = _recheck_short(ref,pose,p,t,half)
        if fit is None:
            self.invalidate(why)
            return
        solution, why = _left_route_from_fit(pose,pose[2],p,fit,None,half)
        if solution is None:
            self.invalidate(why)
            return
        row = _Row(capture, tuple(pose), tuple(p[i] for i in fit.indices), fit, half, reference_ns)
        self.info.update(radius_m=round(fit.radius,4), rms_mm=round(1000*fit.rms,2))
        if n >= 4:
            # Never refresh the approach timestamp with short or cached support.
            if (self.previous and 0 < capture-self.previous.capture <= FRAME_GAP_NS
                    and _agrees(row, self.previous)):
                self.reference = row
            else:
                self.reference = None
            self.previous = row
            self.matches.clear()
            self.info.update(ready=True, reason='full row validated')
            return
        self.previous = None
        if (room > .004 or any(not _agrees(row,old) or old.reference_ns != reference_ns
                or math.dist(row.pose[:2],old.pose[:2]) > .006
                or abs(wrap(row.pose[2]-old.pose[2])) > math.radians(2)
                for old in self.matches)):
            self.matches.clear()
        self.matches.append(row)
        self.info['matches'] = len(self.matches)
        if len(self.matches) < 3 or room > .004:
            self.info['reason'] = 'confirming three distinct images at line'
            return
        self.ready = row
        self.info.update(ready=True, reason='current row and path confirmed')

    def fresh(self, now):
        return (self.ready is not None and len(self.matches) == 3
                and 0 <= now-self.matches[0].capture <= 1_000_000_000
                and 0 <= now-self.ready.capture <= LIVE_NS
                and 0 <= now-self.token[1] <= LIVE_NS
                and (self.ready.reference_ns is None or 0 <= now-self.ready.reference_ns <= REFERENCE_NS))

    def proposal(self, m, pose, entry_yaw, line, gap, half):
        """Rebuild at the current pose, only after the normal green start."""
        if (not self.fresh(time.time_ns()) or m.get('left_goal_id') != self.stage
                or m.get('north_epoch') != self.epoch
                or (m.get('seq'),m.get('frame_time_ns'),m.get('north_capture_ns')) != self.token
                or line is None or math.dist(line,self.line) > .025
                or not -.015 <= apply(inverse(pose),line)[0]-gap <= .004
                or self.ready.half != half or math.dist(pose[:2],self.ready.pose[:2]) > .006
                or abs(wrap(entry_yaw-self.ready.pose[2])) > math.radians(2)
                or abs(wrap(pose[2]-entry_yaw)) > math.radians(2)
                or tuple(map(tuple,(m.get('left_inner') or {}).get('inner_odom',()))) != self.ready.points):
            return None, 'north: no matching fresh stop observation'
        fit = replace(self.ready.fit, entry_yaw=entry_yaw)
        return _left_route_from_fit(pose,entry_yaw,self.ready.points,fit,None,half)
