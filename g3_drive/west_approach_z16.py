"""One V2L approach after the west feeder. No map, crossing or gate decisions."""
import math
import time
from dataclasses import replace

from amode_drive.follow import stop_cap
from amode_drive.geometry import apply, apply_all, inverse, wrap
from left_alignment import steering_bound
from right_final_map import observed_boundary_points


def _parallel(points, frame, offset, tolerance):
    """Check longitudinal span and heading. A transverse bar is not a lane."""
    local = sorted((x, y - offset) for x, y in apply_all(frame, points)
                   if .07 <= x <= .38 and abs(y-offset) <= tolerance)
    if len(local) < 3:
        return False
    x0, y0 = local[0]
    x1, y1 = local[-1]
    dx = x1-x0
    return (x0 <= .29 and dx >= .055 and abs(y1-y0) <= .22*dx
            and all(abs(y-y0-(y1-y0)*(x-x0)/dx) <= .014 for x,y in local))


class WestApproach:
    """Hold a tangent from this camera turn, never a prior velocity or goal."""

    def __init__(self, goal, end, now, odom):
        self.goal, self.axis, self.start, self.origin = goal, tuple(end), now, tuple(odom[:2])
        self.spot, self.spot_t, self.count = None, -math.inf, 0
        self.support_t, self.support_pos = -math.inf, self.origin
        self.support = None
        self.gap = False
        self.recheck = None
        self.recovered = False
        self.reason = 'awaiting left marks'

    def observe(self, s, half_width):
        # Use capture times even if the same frame is seen on several control ticks.
        frame = inverse((*s.odom[:2], self.axis[2]))
        if (s.stop is not None and self.start <= s.stop_t and self.spot_t < s.stop_t
                and 0 <= s.t-s.stop_t <= .30):
            x, y = apply(frame, s.stop)
            if .06 < x < .36 and abs(y) < .045:
                same = (self.spot is not None and s.stop_t-self.spot_t <= .35
                        and math.dist(self.spot, s.stop) <= .018)
                self.count = self.count+1 if same else 1
                self.spot, self.spot_t = tuple(s.stop), s.stop_t
        views = []
        if s.lane is not None and self.start <= s.lane_t and 0 <= s.t-s.lane_t <= .30:
            for sign, pts in zip((1,-1), observed_boundary_points(s.lane)):
                if _parallel(pts, frame, sign*half_width, .040):
                    views.append((s.lane_t, 'border'))
                    break
        if (s.edge and self.start <= s.edge_t and 0 <= s.t-s.edge_t <= .30
                and _parallel(s.edge, frame, 0., .042)):
            views.append((s.edge_t, 'edge'))
        # A repeat sighting can corroborate a short approach while the zebra
        # obscures the border. It never sets junction.lines or authorizes a turn.
        if self.count >= 2 and 0 <= s.t-self.spot_t <= .30:
            views.append((self.spot_t, 'stop observations'))
        if views:
            stamp, label = max(views)
            if stamp > self.support_t:
                self.support_t, self.support_pos, self.support = stamp, tuple(s.odom[:2]), label

    def limit(self, driver, s, listener, evidence, room, out, half_width, recheck_s):
        # Called inside the existing positive-speed approach only. The original
        # stop rule, lights, no-lane state and crossing driver remain in charge.
        if (driver.final_map_left_goal_id != self.goal or driver.fm_retry is not None
                or driver.junction.passed
                or driver.junction.path is not None or driver.held or out.estop
                or out.v <= 0 or out.info.get('requires_new_goal')):
            return None
        self.observe(s, half_width)
        if evidence in ('left', 'visible'):
            self.gap = False
            return None
        if not (self.gap or evidence == 'lost' or driver.fm_watch_edge):
            return None
        self.gap = True
        self.reason = 'no current goal frame'
        packet = listener.inner_packet if listener else None
        if not packet or driver.fm_last_marks_ns is None:
            return None
        arrived, msg = packet
        ns, seq = msg.get('frame_time_ns'), msg.get('seq')
        reason = msg.get('inner_reason')
        if not (msg.get('left_goal_id') == self.goal and type(ns) is int and type(seq) is int
                and ns > driver.fm_last_marks_ns and seq > driver.fm_last_marks_seq
                and 0 <= time.monotonic()-arrived <= .30
                and 0 <= time.time_ns()-ns <= 300_000_000
                and isinstance(reason, str) and reason and not reason.startswith(('invalid', 'stale'))):
            return None
        wait = driver.fm_guide_wait
        if wait is not None:
            # Only our first interrupted approach may recover on a *new*
            # frame plus new paint, within the original recheck deadline.
            since, after_ns, after_seq = wait
            self.reason = 'waiting for new approach evidence'
            if not (wait is self.recheck and not self.recovered
                    and 0 <= time.monotonic()-since < recheck_s
                    and ns > after_ns and seq > after_seq
                    and self.support_t > after_ns*1e-9 and 0 <= s.t-self.support_t <= .30):
                return None
        self.reason = 'outlet alignment or distance'
        cfg, j = driver.config, driver.junction
        lim = cfg.limits
        moved = math.dist(self.origin, s.odom[:2])
        _, side = apply(inverse(self.axis), s.odom[:2])
        error = wrap(self.axis[2]-s.odom[2])
        if not (0 <= s.t-self.start <= 9. and moved <= .16 and
                abs(side) <= .030 and abs(error) <= math.radians(8)):
            return None
        confirmed = j.lines.line is not None
        age = s.t-self.support_t
        self.reason = 'no fresh approach paint'
        if not confirmed:
            # Enough travel for LineMemory's 4 cm baseline, with no renewal.
            if moved > .065 or s.t-self.start > 4. or not 0 <= age <= .30:
                return None
            if self.spot is not None:
                room = min(room, apply(inverse(s.odom), self.spot)[0]
                           - lim.half_length - j.config.gap_m)
        else:
            # Once under the camera, close only on the same measured stop.
            if not .004 < room <= .15:
                return None
            if self.spot is not None and math.dist(j.lines.line, self.spot) > j.lines.agree_m:
                self.reason = 'different stop line'
                return None
            if not (0 <= age <= .30 or
                    (room <= .08 and 0 <= age <= min(4., cfg.memory_s)
                     and math.dist(self.support_pos, s.odom[:2]) <= min(.08, cfg.blind_m))):
                return None
        self.reason = 'stop margin'
        if not room > .004:
            return None
        speed = min(out.v, .025, stop_cap(lim, room))
        bound = steering_bound(lim, speed)
        yaw = speed*(lim.k_heading*math.sin(error)-lim.k_offset*side)
        if wait is not None:
            self.recovered = True
            driver.fm_guide_wait = None
        driver.v = min(driver.v, speed)
        self.reason = 'following outlet'
        return replace(out, v=speed, w=max(-bound, min(bound, yaw)), source='west_camera_approach', route_odom=[],
                       info={**out.info, 'src': 'west_camera_approach', 'z16_guided': True,
                             'z16_recovered': self.recovered,
                             'left_marks': evidence, 'z16_support': self.support,
                             'z16_age_s': round(age, 3), 'z16_move_m': round(moved, 4),
                             'z16_offset_m': round(side, 4), 'z16_yaw_deg': round(math.degrees(error), 2),
                             'z16_stop_confirmed': confirmed,
                             'line_room_m': round(room, 4) if confirmed else None})
