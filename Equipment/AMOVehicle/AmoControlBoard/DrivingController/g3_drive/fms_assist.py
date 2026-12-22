"""AMCL assists for the G3 camera driver, used by fms_link.py.

The camera stays the driver. With AMCL running the link knows the board pose at any
time (AMCL map -> odom times wheel odometry) and uses it to:
- monitor (always): lane-centre offset, in the status and 0.30 m before corners;
- ENTRY (AMODE_FMS_ENTRY=1): before a corner, steer back onto the lane centre with
  regulated pure pursuit when more than 3 cm or 8 deg off;
- RPP (AMODE_FMS_RPP=1): while the camera has no lane (vision_wait), drive the
  planned path by regulated pure pursuit, at most 0.6 m per wait and 2 m per run,
  never in a junction or the depot.
Both need a fresh settled fix (std 4 cm, 6 deg), the car within 10 cm and 35 deg
of the path and G3 not holding it (signals); otherwise G3's output stands.
"""

from __future__ import annotations

import math
import os
from dataclasses import replace

from amode_drive.geometry import compose, wrap


def _f(name, default):
    return float(os.environ.get(name, default))


RPP = os.environ.get('AMODE_FMS_RPP', '0') == '1'
ENTRY = os.environ.get('AMODE_FMS_ENTRY', '0') == '1'
START_CHECK = os.environ.get('AMODE_FMS_START_CHECK', '0') == '1'
TF_FRESH_S = 0.85
STD_XY = _f('AMODE_FMS_AMCL_STD_M', '0.04')
STD_YAW = math.radians(_f('AMODE_FMS_AMCL_STD_DEG', '6'))
OFF_MAX, HEAD_MAX = 0.10, math.radians(35)
RPP_V, RPP_V_MIN, RPP_R_MIN, RPP_W_MAX = _f('AMODE_FMS_RPP_V', '0.05'), 0.025, 0.3, 0.8
LOOK = 0.10  # Look-ahead, metres.
RPP_MAX_M, RPP_RUN_MAX_M = _f('AMODE_FMS_RPP_MAX_M', '0.6'), 2.0
ENTRY_FROM, ENTRY_TO = 0.35, 0.05  # Window before a corner's planned start.
ENTRY_LAT = _f('AMODE_FMS_ENTRY_LAT_M', '0.03')
ENTRY_HEAD = math.radians(_f('AMODE_FMS_ENTRY_DEG', '8'))
REPORT_AT, NO_DRIVE_ROADS = 0.30, ('junction', 'depot')
LEAVE_ALONE = ('fms_gap', 'held', 'stuck', 'park_step', 'park_turned', 'stop_line')
HOLDS = ('signal', 'line', 'turn_locked', 'waiting_camera', 'paused')  # G3 holds.


class LivePose:
    """Board pose from AMCL map -> odom and the wheel odometry (arrival times)."""

    def __init__(self):
        self.wheel = self.board_odom = None
        self.tf_t = -math.inf
        self.std_xy = self.std_yaw = math.inf

    def board(self, now):
        if None in (self.board_odom, self.wheel) or now - self.tf_t > TF_FRESH_S:
            return None
        return compose(self.board_odom, self.wheel)

    def settled(self):
        return self.std_xy <= STD_XY and self.std_yaw <= STD_YAW


def lane_error(path, pose, hint, window=0.4):
    """(s, lateral offset left positive, heading error) near the expected s."""
    s, off = path.project(pose[:2], hint - window, hint + window)
    return s, off, wrap(pose[2] - path.at(s)[2])


def rpp(path, pose, s, v_max=RPP_V):
    """Regulated pure pursuit: (v, w) toward the path LOOK ahead of s."""
    if s >= path.length - 0.01:
        return 0.0, 0.0
    tx, ty, _ = path.at(min(s + LOOK, path.length))
    x, y, yaw = pose
    dx, dy = tx - x, ty - y
    fx = dx * math.cos(yaw) + dy * math.sin(yaw)
    fy = -dx * math.sin(yaw) + dy * math.cos(yaw)
    k = 2.0 * fy / max(fx * fx + fy * fy, 1e-6)
    if fx <= 0.0:  # Target behind: turn toward it on the tightest arc.
        k = math.copysign(1.0 / 0.1, fy or 1.0)
    v = v_max
    if k and 1.0 / abs(k) < RPP_R_MIN:  # Slow down on tight arcs (the regulation).
        v = max(RPP_V_MIN, v_max * (1.0 / abs(k)) / RPP_R_MIN)
    return v, max(-RPP_W_MAX, min(RPP_W_MAX, v * k))


class Assist:
    def __init__(self, link, live, log, rpp_on=RPP, entry_on=ENTRY):
        self.link, self.live, self.log = link, live, log
        self.rpp_on, self.entry_on = rpp_on, entry_on
        self.reset()

    def reset(self):
        """Per run."""
        self.mode, self.err, self.reported = '', None, set()
        self.used = self.run_used = 0.0
        self.last_wheel = None

    def start_refusal(self):
        """Why a run may not start yet (AMODE_FMS_START_CHECK), or ''."""
        if not START_CHECK:
            return ''
        if self.live.board(self.link.now()) is None or not self.live.settled():
            xy, yaw = self.live.std_xy * 100, math.degrees(self.live.std_yaw)
            return f'AMCL not fresh or settled ({xy:.1f} cm, {yaw:.1f} deg)'
        return ''

    def roads(self, s0, s1):
        g, run = self.link.g3.g, self.link.run
        return {
            g.lanes[sec.lane].road
            for sec in run.sections
            if sec.end >= s0 and sec.start <= s1
        }

    def apply(self, sense, out):
        link, g3 = self.link, self.link.g3
        if g3.trip is None or link.mission is None or link.run is None:
            self.mode, self.err = '', None
            return out
        pose = self.live.board(link.now())
        if pose is None:
            self.err = None
            return self.release(out, 'AMCL fix lost')
        hint = link.s(g3.d) if self.err is None else self.err[0]  # Last match.
        s, off, head = self.err = lane_error(link.run.path, pose, hint)
        self.report(s, off, head)
        wheel = self.live.wheel
        if self.mode and self.last_wheel is not None:
            step = math.dist(wheel[:2], self.last_wheel[:2])
            self.used += step
            self.run_used += step
        self.last_wheel = wheel
        held = out.state in LEAVE_ALONE or str(out.state).startswith(HOLDS)
        if out.estop or held or link.paused:  # Never move a car G3 holds (signals).
            return self.release(out, '')
        sane = self.live.settled() and abs(off) <= OFF_MAX and abs(head) <= HEAD_MAX
        if self.rpp_on and out.state == 'vision_wait':
            return self.fallback(sense, out, pose, s, off, sane)
        if self.entry_on and out.v > 0 and self.before_corner(s) and sane:
            far = abs(off) > ENTRY_LAT or abs(head) > ENTRY_HEAD
            near = abs(off) < ENTRY_LAT / 2 and abs(head) < ENTRY_HEAD / 2
            if (far or (self.mode == 'entry' and not near)) and not (
                set(NO_DRIVE_ROADS) & self.roads(s, s + 0.1)
            ):
                return self.drive('entry', out, pose, s, off, head)
        return self.release(out, 'on the lane centre' if self.mode == 'entry' else '')

    def fallback(self, sense, out, pose, s, off, sane):
        g3 = self.link.g3
        why = ''
        if not sane:
            why = f'AMCL not trusted here ({off * 100:+.1f} cm off)'
        elif set(NO_DRIVE_ROADS) & self.roads(s, s + RPP_MAX_M):
            why = 'junction or depot ahead'
        elif self.used >= RPP_MAX_M or self.run_used >= RPP_RUN_MAX_M:
            why = f'pure pursuit limit reached ({self.used:.2f} m)'
        if why:
            return self.release(out, why)
        if hasattr(g3, 'wait_since'):
            g3.wait_since = sense.t  # Still searching; not a timeout while we drive.
        g3.progress_at = sense.t
        return self.drive('rpp', out, pose, s, off, 0.0)

    def drive(self, mode, out, pose, s, off, head):
        if self.mode != mode:
            self.used = 0.0 if mode == 'rpp' else self.used
            text = 'camera has no lane' if mode == 'rpp' else 'off the lane centre'
            self.log(
                f'FMS assist: {mode} on at {s:.2f} m ({text}; '
                f'{off * 100:+.1f} cm, {math.degrees(head):+.0f} deg)'
            )
            self.mode = mode
        v, w = rpp(self.link.run.path, pose, s)
        return replace(out, v=v, w=w, state=f'fms_{mode}', source='amcl')

    def release(self, out, why):
        if self.mode:
            self.log(f'FMS assist: {self.mode} off after {self.used:.2f} m ({why})')
            self.mode = ''
        return out

    def before_corner(self, s):
        return any(g - ENTRY_FROM <= s <= g - ENTRY_TO for g in self.link.bend_gates)

    def report(self, s, off, head):
        for n, gate in enumerate(self.link.bend_gates):
            if n not in self.reported and gate - REPORT_AT <= s <= gate:
                self.reported.add(n)
                self.log(
                    f'FMS: corner {n + 1} in {gate - s:.2f} m | AMCL lane offset '
                    f'{off * 100:+.1f} cm, heading {math.degrees(head):+.1f} deg'
                )

    def status(self):
        doc = {'assist': self.mode or 'off'}
        if self.err is not None:
            doc['lane_off_cm'] = round(self.err[1] * 100, 1)
            doc['head_off_deg'] = round(math.degrees(self.err[2]), 1)
        return doc
