"""Measure the G3 right inner curb and hand the turn to a measured exit lane."""

from dataclasses import dataclass
import math
import numpy as np


MAX_AGE_S = 0.40
MIN_CENTRE_SPAN_M = 0.12
MIN_BOUNDARY_SPAN_M = 0.10
MAX_EXIT_ERROR = math.radians(18)
MAX_ROBOT_ERROR = math.radians(25)

# The surveyed inner white corner is about 0.14 m in radius. Allow paint,
# calibration and pose variation. The dashed arc across it belongs to V2L.
CURB_MIN_M, CURB_MAX_M = 0.11, 0.18
ENTRY_MAX_M = 0.19
SURVEY_MAX_S = 14.0


def approach_rail(finder, half_width):
    """Fit the nearby longitudinal right stripe using its two observed edges.

    A stop bar merges with this stripe and is too wide in that row. Crosswalk
    blocks have inadequate longitudinal extent or no continuous approach.
    """
    samples = []
    for row in range(finder.h - 1, -1, -2):
        x = finder.X1 - row * finder.RES
        if x > .57:
            break
        indices = np.flatnonzero(finder.floor_white[row])
        if not len(indices):
            continue
        for run in np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1):
            lo, hi = int(run[0]), int(run[-1])
            if not .010 <= (hi-lo+1)*finder.RES <= .038:
                continue
            if lo < 2 or hi+2 >= finder.w or not finder.floor_visible[row, lo-2:hi+3].all():
                continue
            y = finder.Y1 - (lo+hi)*.5*finder.RES
            if -.23 < y < -.02:
                samples.append((x, y))
    if len(samples) < 10:
        return None
    pts = np.asarray(samples)
    x, y = pts.T
    # Hough vote for the incoming right stripe. The span includes the near
    # part of the camera view; a distant painted arm cannot set this heading.
    slopes = np.tan(np.deg2rad(np.arange(-18., 19., 2.)))
    offsets = np.arange(-half_width-.045, -half_width+.046, .005)
    m, b = np.meshgrid(slopes, offsets)
    near = x <= .30
    residual = abs(y - (m[...,None]*x + b[...,None]))
    support = residual <= .008
    count = support.sum(axis=2)
    eligible = (count >= 10) & (support[...,near].sum(axis=2) >= 3)
    if not np.any(eligible):
        return None
    ranking = count - .1 * (np.minimum(residual,.008)*support).sum(axis=2)/.008
    idx = np.unravel_index(np.argmax(np.where(eligible,ranking,-np.inf)),ranking.shape)
    keep = support[idx]
    # Keep only the contiguous section leading away from the near camera view.
    # A transverse stop bar can hide up to a few rows of either stripe edge.
    hits = pts[keep]
    gaps = np.flatnonzero(np.diff(hits[:,0]) > .045)
    if len(gaps):
        hits = hits[:gaps[0]+1]
    if len(hits) < 10 or np.ptp(hits[:,0]) < .10 or hits[0,0] > .30:
        return None
    slope, offset = np.polyfit(hits[:,0],hits[:,1],1)
    if abs(offset+half_width) > .05 or abs(slope) > math.tan(math.radians(20)):
        return None
    return float(slope), float(offset), float(hits[0,0]), float(hits[-1,0])


def fit_right_curb(finder, half_width, prior=None, approach_angle=0.0, diagnostics=None):
    """Fit a continuous white quarter-arc in the metric floor image.

    Positions are in camera-time base coordinates. A prior restricts the
    search neighbourhood but contributes no pixels to the result.
    """
    def reject(reason):
        if diagnostics is not None:
            diagnostics['reason'] = reason
        return None

    if prior is None:
        rail = approach_rail(finder, half_width)
        if rail is None:
            return reject("near incoming right stripe missing")
        slope, intercept, start, end = rail
        approach_angle = math.atan(slope)
        # Anchor each tested radius at a tangent to the measured line. Its
        # last rows can already include the beginning of the shallow bend.
        tangent, inner_r = np.meshgrid(np.arange(max(start+.06,end-.095),end+.065,.005),
                                       np.arange(CURB_MIN_M,CURB_MAX_M+.001,.005))
        tangent, inner_r = tangent.ravel(), inner_r.ravel()
        cx = tangent + inner_r*math.sin(approach_angle)
        cy = intercept + tangent*slope - inner_r*math.cos(approach_angle)
        radius = inner_r + half_width
    else:
        px, py, pr = prior
        dx, dy, dr = np.meshgrid(np.arange(-.03, .031, .01), np.arange(-.03, .031, .01),
                                 [-.02, -.01, 0., .01, .02])
        radius = pr+dr.ravel()
        valid = (radius >= CURB_MIN_M+half_width) & (radius <= CURB_MAX_M+half_width)
        cx, cy, radius = (px+dx.ravel())[valid], (py+dy.ravel())[valid], radius[valid]
        if not radius.size:
            return reject("curb radius outside G3 range")
    angle = np.deg2rad(np.arange(0, 91, 3))
    nx, ny = np.sin(angle-approach_angle), np.cos(angle-approach_angle)
    curb = radius[:, None]-half_width
    def white(offset):
        x = cx[:, None] + (curb+offset)*nx
        y = cy[:, None] + (curb+offset)*ny
        i = np.floor((finder.X1-x)/finder.RES).astype(int)
        j = np.floor((finder.Y1-y)/finder.RES).astype(int)
        h, w = finder.floor_white.shape
        inside = (i>=0) & (i<h) & (j>=0) & (j<w)
        i, j = i.clip(0,h-1), j.clip(0,w-1)
        return inside & finder.floor_visible[i,j], finder.floor_white[i,j] != 0
    # Check both flanks: a white crosswalk interior is not a thin curb.
    inner_ok, inner = white(-.027)
    outer_ok, outer = white(.027)
    centre_ok, centre = white(0.)
    good = inner_ok & outer_ok & centre_ok & ~inner & ~outer & centre
    # Bridge isolated single-pixel sampling gaps and find the longest actual
    # sweep per candidate. Isolated dashes cannot accumulate angular span.
    joined = good.copy()
    joined[:, 1:-1] |= good[:, :-2] & good[:, 2:]
    length = np.zeros(len(cx), int)
    longest, last = length.copy(), length.copy()
    for k in range(len(angle)):
        length = np.where(joined[:, k], length+1, 0)
        better = length > longest
        last[better], longest[better] = k, length[better]
    first = last-longest+1
    in_span = (np.arange(len(angle)) >= first[:, None]) & (np.arange(len(angle)) <= last[:, None])
    # Initial acquisition needs a substantial bend. When tracking, require a
    # shorter still-contiguous piece of the *same* curb in the new image.
    eligible = (longest >= (17 if prior is None else 11)) & (
        np.sum(good & in_span, axis=1) >= np.ceil(.87*longest))
    if prior is None:
        eligible &= first <= 9  # arc must adjoin the surveyed incoming stripe
    # Reject a straight stripe tangent to a hypothesized circle. The actual
    # pigment centre must bow away from its own endpoint chord.
    offsets = np.array([-.012, -.006, 0., .006, .012])
    band = np.array([valid & pigment for valid,pigment in (white(v) for v in offsets)])
    shift = np.sum(band*offsets[:, None, None], axis=0)/np.maximum(1,band.sum(axis=0))
    rows = np.arange(len(cx))
    lo = np.clip(first,0,len(angle)-1)
    mid = (lo+last)//2
    def point(index):
        r = curb[:,0]+shift[rows,index]
        return np.stack((r*nx[index],r*ny[index]),axis=1)
    a, b, m = point(lo), point(last), point(mid)
    vx, vy = (b-a).T
    wx, wy = (m-a).T
    bow = (vx*wy-vy*wx)/np.maximum(.001,np.hypot(vx,vy))
    # Clockwise curvature: the pigment midpoint is left of the directed chord.
    eligible &= bow >= (.007 if prior is None else .003)
    if not np.any(eligible):
        return reject("no continuous curved paint at incoming stripe" if prior is None
                      else "no curved paint at surveyed corner")
    rms = np.sqrt(np.sum(shift**2 * good*in_span,axis=1)/np.maximum(1,(good*in_span).sum(axis=1)))
    score = longest-220*rms
    if prior is not None:
        score -= 65*(np.hypot(cx-prior[0],cy-prior[1])+abs(radius-prior[2]))
    n = int(np.argmax(np.where(eligible,score,-np.inf)))
    ambiguous = (np.hypot(cx-cx[n],cy-cy[n])>.07) | (abs(radius-radius[n])>.05)
    if np.any(eligible & ambiguous & (score>=score[n]-1)):
        return reject("ambiguous corner geometry")
    seen = good[n] & in_span[n]
    edge = curb[n,0]+shift[n,seen]
    def samples(radial):
        return np.stack((cx[n]+radial*nx[seen],cy[n]+radial*ny[seen]),axis=1).tolist()
    return dict(cx=float(cx[n]), cy=float(cy[n]), r=float(radius[n]), rms=float(rms[n]),
                mode='G3 solid inner curb', rail_angle=float(approach_angle), observed_to=float(angle[last[n]]),
                curb_span_deg=int(3*(longest[n]-1)),paint=samples(edge),centre=samples(edge+half_width))


def entry_rejection(guide, anchor, now, half_width):
    """Place an independently observed incoming lane and its right curb at a stop."""
    if not guide or not guide.get('rail_confirmed'):
        return 'incoming stripe and corner need a second frame'
    age = now-guide['t']
    if not 0 <= age <= SURVEY_MAX_S:
        return f'curb observation age {age:.2f} s'
    heading = guide['entry_yaw']
    forward, side = _relative([anchor[:2]], guide['capture_odom'], heading)[0]
    if not -.025 <= forward <= .60 or abs(side) > .55*half_width:
        return f'stop displaced from surveyed approach ({forward:.2f}, {side:.2f} m)'
    # The chassis can already be pointing partly into the right turn at the
    # line. Preserve the measured incoming tangent as the route reference.
    yaw = math.degrees(_wrap(anchor[2]-heading))
    if not -22 <= yaw <= 12:
        return f'stop heading {yaw:.1f} deg from incoming stripe'
    lead, lateral = _relative([(guide['cx_odom'],guide['cy_odom'])], anchor, heading)[0]
    if not -.03 <= lead <= ENTRY_MAX_M:
        return f'curb tangent {lead:.2f} m from stop'
    if abs(lateral+guide['r']) > .65*half_width:
        return f'curb entry offset {lateral+guide["r"]:.2f} m'
    return ''


def entry_survey(guide, anchor, now, half_width):
    return not entry_rejection(guide,anchor,now,half_width)


class RightCurbSurvey:
    def __init__(self):
        self.epoch = None
        self.track = None
        self.landmark = None
        self.reason = 'waiting for incoming stripe'

    def observe(self, epoch, finder, half_width, pose, seq, stamp, crossing):
        if self.epoch != epoch:
            self.epoch, self.track, self.landmark = epoch, None, None
        # Keep the identity of the confirmed curb through occlusion. Always
        # search around the fixed landmark, not a moving chain of local fits.
        ref = self.landmark or self.track
        if self.landmark is None and ref and (seq != ref['seq']+1 or not 0 < stamp-ref['t'] <= .6):
            ref = self.track = None
        if crossing and ref is None:
            self.reason = 'crossing without a surveyed incoming stripe'
            return None
        prior = None
        heading = pose[2]
        if ref:
            heading = ref['entry_yaw']
            xy = _relative([(ref['cx_odom'],ref['cy_odom'])],pose,pose[2])[0]
            prior = (*xy,ref['r'])
        diagnostics = {}
        measurement = fit_right_curb(finder,half_width,prior,heading-pose[2],diagnostics)
        if measurement is None:
            self.reason = diagnostics['reason']
            return None
        if ref is None:
            heading = _wrap(pose[2]+measurement['rail_angle'])
        fx, fy = measurement['cx'], measurement['cy']
        cs, sn = math.cos(pose[2]), math.sin(pose[2])
        measurement.update(cx_odom=pose[0]+cs*fx-sn*fy, cy_odom=pose[1]+sn*fx+cs*fy,
                           entry_yaw=heading, capture_odom=pose, right_goal=epoch[0],
                           rail_confirmed=ref is not None, t=stamp, seq=seq)
        if self.landmark is None and ref is not None:
            self.landmark = ref
        self.track = measurement
        self.reason = 'surveyed right corner' if ref else 'waiting for second corner frame'
        return measurement


def tag_observation(lane, msg, odom, base_frame, odom_frame):
    """Keep measurement provenance through the existing conversion into odometry."""
    frame = msg.header.frame_id.lstrip('/')
    lane.final_observation = msg
    if frame in ('', odom_frame):
        lane.final_observation_pose = (0.0, 0.0, 0.0)
    elif frame == 'base' or frame.endswith(base_frame):
        lane.final_observation_pose = odom.at(lane.frame_ns * 1e-9)
    else:
        lane.final_observation_pose = None


def _observed(curve, pose):
    # A fitted centre or a predicted/width-inferred boundary can have many
    # model points. Count only points the V6 producer marks OBSERVED.
    if not curve.valid or len(curve.point_sources) != len(curve.points):
        return []
    ages = curve.point_age_s
    if len(ages) not in (0, len(curve.points)):
        return []
    x, y, yaw = pose
    cs, sn = math.cos(yaw), math.sin(yaw)
    points = []
    for i, (point, source) in enumerate(zip(curve.points, curve.point_sources)):
        if source != curve.OBSERVED or (len(ages) and not 0 <= ages[i] <= MAX_AGE_S):
            continue
        if math.isfinite(point.x) and math.isfinite(point.y):
            points.append((x + cs * point.x - sn * point.y, y + sn * point.x + cs * point.y))
    return points


def observed_boundary_points(lane):
    """Return the fresh measured left and right boundary points in odometry."""
    obs = getattr(lane, 'final_observation', None)
    pose = getattr(lane, 'final_observation_pose', None)
    if obs is None or not obs.valid or pose is None or not all(map(math.isfinite, pose)):
        return [], []
    return _observed(obs.left_boundary, pose), _observed(obs.right_boundary, pose)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _relative(points, origin, yaw):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(cs*(x-origin[0]) + sn*(y-origin[1]), -sn*(x-origin[0]) + cs*(y-origin[1]))
            for x, y in points]


def _boundary_strip(points, start, heading, length, side):
    # A crosswalk stripe seen across the lane provides little longitudinal span.
    return sorted((along, side*off) for along, off in _relative(points, start, heading)
                  if 0 <= along <= length)


def _boundary_fits(strip, half_width, single=False):
    span = 0.18 if single else MIN_BOUNDARY_SPAN_M
    if len(strip) < (4 if single else 3) or strip[-1][0]-strip[0][0] < span:
        return False
    low, high, spread = (0.65, 1.35, 0.30) if single else (0.40, 1.60, 0.45)
    offsets = [off for _, off in strip]
    return (min(offsets) >= low*half_width and max(offsets) <= high*half_width
            and max(offsets)-min(offsets) <= spread*half_width)


@dataclass
class RightExit:
    count: int = 0
    both_count: int = 0
    support_mask: int = 0
    sequence: int | None = None
    stamp: int = 0
    reference: tuple | None = None
    reason: str = 'approaching right exit'
    terminal: str = ''

    def reject(self, reason):
        self.count, self.both_count, self.reference, self.support_mask = 0, 0, None, 0
        self.reason = reason
        return False

    def confirm(self, junction, sense, lane, half_width):
        if self.terminal:
            return self.reject(self.terminal)
        x, y, yaw = sense.odom
        desired = junction.anchor[2] - math.pi/2
        if not all(map(math.isfinite, (x, y, yaw, desired, sense.t))):
            return self.reject('invalid exit pose or time')
        if abs(_wrap(desired-yaw)) > MAX_ROBOT_ERROR:
            return self.reject('robot still turning towards right exit')

        if lane is None or lane is not sense.lane or not getattr(lane, 'has_centre', False):
            return self.reject('no selected V6 centreline')
        obs = getattr(lane, 'final_observation', None)
        stamp = getattr(lane, 'frame_ns', 0)
        if (obs is None or not obs.valid or not stamp or not 0 <= sense.t-sense.lane_t <= MAX_AGE_S
                or not -0.05 <= sense.t-stamp*1e-9 <= MAX_AGE_S):
            return self.reject('stale exit measurement')
        seq = int(obs.frame_seq)
        if self.sequence == seq and self.stamp == stamp:
            return False
        if stamp <= self.stamp or (self.sequence is not None and seq <= self.sequence):
            return self.reject('out-of-order exit measurement')
        if self.sequence != seq-1 or (stamp-self.stamp)*1e-9 > MAX_AGE_S:
            self.count, self.both_count, self.reference, self.support_mask = 0, 0, None, 0
        self.stamp, self.sequence = stamp, seq

        # Keep point ordering from the camera; a reversed centreline must not
        # become a valid exit simply because its fitted axis is parallel.
        if not all(math.isfinite(v) for p in lane for v in p):
            return self.reject('invalid V6 centreline')
        local = _relative(lane, (x, y), yaw)
        near = [p for p, (ahead, _) in zip(lane, local) if 0.02 <= ahead <= 0.55]
        if len(near) < 4:
            return self.reject('short visible exit centre')
        start, end = near[0], near[-1]
        dx, dy = end[0]-start[0], end[1]-start[1]
        length = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        if length < MIN_CENTRE_SPAN_M or abs(_wrap(heading-desired)) > MAX_EXIT_ERROR:
            return self.reject('centre does not follow the right exit direction')
        if abs(_wrap(heading-yaw)) > MAX_ROBOT_ERROR:
            return self.reject('exit centre not aligned with robot')
        strip = _relative(near, start, heading)
        if (any(b[0] < a[0]-0.005 for a, b in zip(strip, strip[1:]))
                or max(abs(off) for _, off in strip) > 0.025):
            return self.reject('exit centre bends across the lane')
        along, off = _relative([(x, y)], start, heading)[0]
        if abs(off) > min(junction.config.agree_m, half_width) or along < -0.35:
            return self.reject('robot too far from the observed exit centre')
        # The original steering path must also agree locally; otherwise a
        # parallel neighbouring lane could satisfy the heading check.
        at, error = junction.line.project(start, junction.at, junction.line.length)
        if (abs(error) > junction.config.agree_m
                or abs(_wrap(junction.line.at(at)[2]-heading)) > MAX_ROBOT_ERROR):
            return self.reject('camera exit disconnected from turn path')

        strips = [_boundary_strip(points, start, heading, length, side)
                  for points, side in zip(observed_boundary_points(lane), (1, -1))]
        support = sum((1 << i) for i, strip in enumerate(strips) if _boundary_fits(strip, half_width))
        if support == 0:
            return self.reject('no measured boundary supporting right exit')
        if support != 3:
            # With only one rail, a wrong or width-inferred centre is easier to
            # accept. Require a longer measured rail, tighter centre/heading,
            # and reject a substantial contradictory observation on the other side.
            good, other = (0, 1) if support == 1 else (1, 0)
            other_strip = strips[other]
            if (not _boundary_fits(strips[good], half_width, single=True)
                    or abs(off) > 0.55*half_width or abs(error) > 0.55*half_width
                    or abs(_wrap(heading-desired)) > math.radians(12)
                    or abs(_wrap(heading-yaw)) > math.radians(18)
                    or (len(other_strip) >= 3 and other_strip[-1][0]-other_strip[0][0] >= 0.06)):
                return self.reject('one-sided right exit lacks strong alignment or support')
        if self.reference is not None:
            previous, old_heading = self.reference
            _, shift = _relative([start], previous, old_heading)[0]
            if abs(shift) > 0.45 * half_width or abs(_wrap(heading-old_heading)) > math.radians(10):
                self.count, self.both_count, self.support_mask = 0, 0, 0
        if self.support_mask and not (self.support_mask & support):
            self.count, self.both_count = 0, 0
        self.reference = (start, heading)
        # Keep at least one common rail for the longer confirmation; frames
        # alternating between unrelated left/right candidates do not accumulate.
        self.support_mask = (self.support_mask & support) or support
        self.count += 1
        self.both_count = self.both_count + 1 if support == 3 else 0
        confirmed = self.both_count >= 3 or self.count >= 5
        self.reason = ('right exit confirmed' if confirmed else
                       'confirming two-sided right exit' if support == 3 else
                       'confirming one-sided right exit')
        return confirmed

    def status(self):
        return {'right_exit_frames': self.count, 'right_exit_reason': self.terminal or self.reason}
