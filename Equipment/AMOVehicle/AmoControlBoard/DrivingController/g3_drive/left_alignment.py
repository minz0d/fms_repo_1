"""Bound V2L approach steering using the near, camera-supported lane in odometry."""

import math
from collections import deque
from dataclasses import replace
from statistics import median

from amode_drive.geometry import apply, apply_all, inverse, wrap
from right_final_map import observed_boundary_points


# Only the end of an already observed straight can use the extra time.
# This is a steering reference, never permission to move on an unseen lane.
FINAL_ROOM_M = .10
EXTRA_ALIGN_S = 5.


def steering_bound(limits, speed):
    return min(limits.yaw_rate, speed*limits.k_heading*math.sin(math.radians(4)))


def _near_centre(s, half_width, confirmed_line):
    """Use the visible lane itself, not its noisy extrapolation back to the axle."""
    base = inverse(s.odom)
    lane = [(x, y) for x, y in apply_all(base, s.lane) if .15 <= x <= .40]
    if (len(lane) < 3 or not all(math.isfinite(y) for x, y in lane)
            or lane[0][0] > .28 or lane[-1][0] - lane[0][0] < .06
            or any(b[0] <= a[0] for a, b in zip(lane, lane[1:]))):
        return None
    # The camera cannot see under the chassis. Its near field usually starts
    # at 20–23 cm. Only interpolate between actual samples in that field.
    target = min(max(.25, lane[0][0]), lane[-1][0])
    line = confirmed_line
    if line is None and 0 <= s.t-s.stop_t <= .4:
        line = s.stop
    if line is not None and apply(base, line)[0] < target:
        return None
    x0, y0 = lane[0]
    x1, y1 = lane[-1]
    slope = (y1-y0)/(x1-x0)
    if (abs(slope) > math.tan(math.radians(18))
            or any(abs(y-y0-slope*(x-x0)) > .15*half_width for x, y in lane)):
        return None
    (ax, ay), (bx, by) = next((a, b) for a, b in zip(lane, lane[1:])
                               if a[0] <= target <= b[0])
    centre = ay+(by-ay)*(target-ax)/(bx-ax)
    if abs(centre) > .5*half_width:
        return None
    # At least one measured longitudinal border must support this centre.
    # Inferred boundaries and transverse bars cannot seed the straight.
    for sign, border in zip((1, -1), observed_boundary_points(s.lane)):
        hits = [(x, sign*(y-y0-slope*(x-x0))) for x, y in apply_all(base, border)
                if x0 <= x <= x1 and abs(x-target) <= .10]
        if len(hits) >= 3:
            stations, gaps = zip(*hits)
            if (max(stations)-min(stations) >= .04 and
                    .45*half_width <= min(gaps) <= max(gaps) <= 1.55*half_width and
                    max(gaps)-min(gaps) <= .40*half_width):
                return target, centre
    return None


class LeftAlignment:
    """A finite, goal-local heading reference. It can change only moving commands."""

    def __init__(self):
        self.pending = deque(maxlen=3)
        self.axis = None
        self.stamp = self.seq = -1
        self.support_t = -math.inf
        self.end = 0.
        self.finish_line = None

    def _observe(self, s, half_width, age_limit, confirmed_line):
        stamp = getattr(s.lane, 'frame_ns', 0)
        seq = getattr(getattr(s.lane, 'final_observation', None), 'frame_seq', None)
        if (not stamp or seq is None or stamp <= self.stamp or seq <= self.seq
                or not 0 <= s.t-s.lane_t <= age_limit
                or not -.05 <= s.t-stamp*1e-9 <= age_limit):
            return
        if (stamp-self.stamp)*1e-9 > age_limit:
            self.pending.clear()
        self.stamp, self.seq = stamp, seq
        near = _near_centre(s, half_width, confirmed_line)
        if near is None:
            self.pending.clear()
            return
        point = apply(s.odom, near)
        if self.axis is None:
            # Bearings from three different frames must agree in odometry,
            # including when crossing the ±pi branch cut.
            bearing = wrap(s.odom[2]+math.atan2(near[1], near[0]))
            self.pending.append(bearing)
            if len(self.pending) < self.pending.maxlen:
                return
            deltas = [wrap(h-bearing) for h in self.pending]
            if max(deltas)-min(deltas) > math.radians(4):
                return
            self.axis = (*s.odom[:2], wrap(bearing+median(deltas)))
        # Later paint can extend visibility along that same straight, never
        # rotate it onto a crosswalk as the approaching line fills the frame.
        along, side = apply(inverse(self.axis), point)
        if abs(side) <= .30*half_width and along > 0:
            self.end = max(self.end, along)
            self.support_t = min(s.lane_t, stamp*1e-9)

    def apply(self, driver, s, output, half_width, room):
        src = output.info.get('src')
        if (not getattr(driver, 'final_map_left', False) or driver.junction.passed
                or driver.junction.path is not None or driver.held or output.estop
                or output.v <= 0 or src not in ('vision', 'edge', 'none')
                or not all(map(math.isfinite, (*s.odom, s.t, output.v, output.w, half_width)))
                or half_width <= 0):
            return output
        cfg = driver.config
        line = driver.junction.lines.line
        final = line is not None and 0 < room <= min(FINAL_ROOM_M, cfg.blind_m)
        # Freeze only a verified straight, before its normal timeout. Do not
        # re-fit it to transverse paint, extend the measured endpoint or reset
        # the evidence clock. A different stop cannot inherit this reference.
        if self.finish_line is not None:
            if (not final or math.dist(line, self.finish_line) > driver.junction.lines.agree_m
                    or not 0 <= s.t-self.support_t <= cfg.memory_s + EXTRA_ALIGN_S):
                return output
        elif self.axis is not None and not 0 <= s.t-self.support_t <= cfg.memory_s:
            self.axis, self.end = None, 0.
            self.pending.clear()
        if src == 'vision' and self.finish_line is None:
            self._observe(s, half_width, cfg.vision_age_s, line)
        if self.axis is None:
            return output
        along, side = apply(inverse(self.axis), s.odom[:2])
        error = wrap(self.axis[2]-s.odom[2])
        if not (-.01 <= along < self.end and abs(side) <= .5*half_width
                and abs(error) <= math.radians(15)):
            return output
        if final and self.finish_line is None and 0 <= s.t-self.support_t <= cfg.memory_s:
            self.finish_line = tuple(line)
        # Keep the lane keeper's braking, blind-distance stop and all guards.
        # Same 4-degree bound used by the fallback edge limiter in left_final_map.
        lim = cfg.limits
        bound = steering_bound(lim, output.v)
        yaw = output.v*(lim.k_heading*math.sin(error)-lim.k_offset*side)
        return replace(output, w=max(-bound, min(bound, yaw)), route_odom=[],
                       info={**output.info, 'left_alignment': ('final straight' if self.finish_line
                                                              else 'observed approach'),
                             'align_heading_deg': round(math.degrees(self.axis[2]), 2),
                             'align_error_deg': round(math.degrees(error), 2),
                             'align_offset_m': round(side, 4),
                             'align_age_s': round(s.t-self.support_t, 3),
                             'align_requested_w': round(output.w, 3)})
