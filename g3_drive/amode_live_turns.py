"""r6b intersection guidance with final-map approach and outlet checks."""


from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np

from right_final_map import (CURB_MAX_M, CURB_MIN_M, ENTRY_MAX_M, RightCurbSurvey,
                             RightExit, entry_rejection, entry_survey, tag_observation)
from entry_r3_vision import InnerDashTracker
from entry_r3_support import MeasuredSupport
from entry_r4_view import DashView, draw_view
from entry_r4_reacquire import Reacquire
from entry_r4_stop import MissionStop, install_brain_interlock
from entry_r4_path import guide_route, exit_proposal, same_exit, aligned_exit
from left_paint import fit_left_paint

_LEFT_STOP=MissionStop()  # one per running brain, survives replacement of a Junction
HALF_W = float(os.environ.get('AMODE_GUIDE_HALF_W', '0.0875'))  # guide line to turning-lane centre
FRESH_S = 3.0  # a measurement older than this is not used to start the turn
STEER_S = 0.6  # inside the junction: a measurement this fresh replaces the path
# with no guide seen the robot keeps going on the last seen curve (prediction) for this far
BLIND_M = float(os.environ.get('AMODE_GUIDE_BLIND_M', '1.00'))
LEFT_BLIND_M = min(0.40, BLIND_M)  # upper ceiling for left, irrespective of r1 default
RATE_S = 0.12  # measure at most this often in the camera process
DEBUG_TOPIC = os.environ.get('AMODE_GUIDE_DEBUG_TOPIC', '/pinky_1/amode/guide_debug')
ENTER_M = float(os.environ.get('AMODE_GUIDE_ENTER_M', '0.30'))  # no stop line: enter when the guides start this close


def _log(msg: str) -> None:
    print(f'[amode live turns] {msg}', file=sys.stderr, flush=True)


# --- entry-r6: lane width measured live by the camera (no fixed board value) ---------
# Every LaneObservation with both lane lines on a straight-ish stretch gives one width
# (distance from each left-line point to the right line). The median of the recent
# widths / 2 replaces HALF_W (guide line -> lane centre) for the run. The env/default
# value is only kept if the camera has not seen both lines yet, and that is logged.
_R6_W = deque(maxlen=25)  # (monotonic time, lane width m)
_R6_HALF_SET = [None]
R6_LIVE_WIDTH = os.environ.get('AMODE_R6_LIVE_WIDTH', '0') == '1'  # 0: keep HALF_W (0.0875)


def _r6_xy(seq):
    out = []
    for q in seq:
        x, y = (q.x, q.y) if hasattr(q, 'x') else (q[0], q[1])
        out.append((float(x), float(y)))
    return out


def _r6_width_from_obs(msg):
    try:
        lb, rb = msg.left_boundary, msg.right_boundary
        if not (lb.valid and rb.valid) or len(lb.points) < 3 or len(rb.points) < 3:
            return None
        L, R = _r6_xy(lb.points), _r6_xy(rb.points)
    except (AttributeError, TypeError, ValueError):
        return None
    def head(P):
        return math.atan2(P[-1][1] - P[0][1], P[-1][0] - P[0][0])
    def bend(P):
        h0 = math.atan2(P[1][1] - P[0][1], P[1][0] - P[0][0])
        h1 = math.atan2(P[-1][1] - P[-2][1], P[-1][0] - P[-2][0])
        return abs(_wrap(h1 - h0))
    if bend(L) > math.radians(15) or bend(R) > math.radians(15):
        return None  # a corner or the junction: not a width sample
    if abs(_wrap(head(L) - head(R))) > math.radians(12):
        return None  # the two lines are not parallel here
    ds = []
    for px, py in L:
        best = None
        for (ax, ay), (bx, by) in zip(R, R[1:]):
            ux, uy = bx - ax, by - ay
            l2 = ux * ux + uy * uy
            if l2 < 1e-8:
                continue
            t = ((px - ax) * ux + (py - ay) * uy) / l2
            if not 0.0 <= t <= 1.0:
                continue
            d = abs((px - ax) * uy - (py - ay) * ux) / math.sqrt(l2)
            best = d if best is None else min(best, d)
        if best is not None:
            ds.append(best)
    if len(ds) < 3:
        return None
    ds.sort()
    w = ds[len(ds) // 2]
    return w if 0.10 <= w <= 0.40 else None


def _r6_note_width(msg):
    try:
        w = _r6_width_from_obs(msg)
    except Exception:  # noqa: BLE001  never break the lane input
        w = None
    if w is not None:
        _R6_W.append((time.monotonic(), w))


def _r6_live_half(max_age=30.0):
    now = time.monotonic()
    v = sorted(w for t, w in tuple(_R6_W) if now - t <= max_age)
    if len(v) < 5:
        return None, len(v)
    return v[len(v) // 2] / 2.0, len(v)


def _r6_set_half(where):
    """Use the live half lane width from now on (module global, read at call time)."""
    global HALF_W
    h, n = _r6_live_half()
    if not R6_LIVE_WIDTH:
        # Fixed half width in use (AMODE_R6_LIVE_WIDTH=0, default). Only report the live value.
        key = ('fixed', where, None if h is None else round(h * 200))
        if _R6_HALF_SET[0] != key:
            live = 'not measured yet' if h is None else f'{2 * h:.3f} m (half {h:.4f} m, {n} frames)'
            _log(f'r6 {where}: fixed half width {HALF_W:.4f} m in use; live lane width {live} (not used)')
            _R6_HALF_SET[0] = key
        return HALF_W
    if h is None:
        if _R6_HALF_SET[0] != ('none', where):
            _log(f'r6 {where}: lane width not measured yet (both lane lines seen in {n} frames); '
                 f'half width stays {HALF_W:.4f} m')
            _R6_HALF_SET[0] = ('none', where)
        return HALF_W
    if _R6_HALF_SET[0] is None or not isinstance(_R6_HALF_SET[0], float) or abs(h - _R6_HALF_SET[0]) > 0.002:
        _log(f'r6 {where}: live lane width {2 * h:.3f} m (half {h:.4f} m, {n} frames), '
             f'replacing {HALF_W:.4f} m')
        _R6_HALF_SET[0] = h
    HALF_W = h
    return h


# --------------------------------------------------------------------------- #
# Measurement (pure numpy / OpenCV; base frame)
# --------------------------------------------------------------------------- #
class GuideFinder:
    """Guide dashes in one camera image -> lane-centre turn circles (base frame)."""

    RES = 0.005  # bird's-eye pixel (m)
    X0, X1, Y0, Y1 = 0.15, 0.85, -0.65, 0.65  # floor area kept (m)

    def __init__(self, ground) -> None:
        import cv2

        self.cv2 = cv2
        self.w = int(round((self.Y1 - self.Y0) / self.RES))
        self.h = int(round((self.X1 - self.X0) / self.RES))
        src, dst = [], []
        for x, y in ((0.25, -0.30), (0.25, 0.30), (0.80, -0.55), (0.80, 0.55)):
            px = ground.pixel(x, y)
            if px is None:
                raise ValueError('calibration: floor corner behind the camera')
            src.append(px)
            dst.append(((self.Y1 - y) / self.RES, (self.X1 - x) / self.RES))
        self.hm = cv2.getPerspectiveTransform(np.float32(src), np.float32(dst))
        self.horizon = ground.horizon
        # hypothesis grid: lane-centre radius R, turn start x0 (base frame)
        rs = np.arange(0.22, 0.801, 0.01)
        xs = np.arange(-0.10, 0.451, 0.01)  # turn start; <= 0 once the robot is on the arc
        self.grid = np.array([(r, x) for r in rs for x in xs])

    def dash_points(self, img: np.ndarray) -> np.ndarray:
        """(N, 2) floor points (x, y) of short thin white pieces."""
        cv2 = self.cv2
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = ((hsv[:, :, 1] < 60) & (hsv[:, :, 2] > 170)).astype(np.uint8) * 255
        mask[: min(self.horizon + 10, mask.shape[0])] = 0
        bev = cv2.warpPerspective(mask, self.hm, (self.w, self.h), flags=cv2.INTER_NEAREST)
        self.floor_white = bev
        if getattr(self,'visible_shape',None) != mask.shape:
            visible = np.ones(mask.shape,np.uint8)
            visible[:min(self.horizon+10,mask.shape[0])] = 0
            self.floor_visible = cv2.warpPerspective(visible,self.hm,(self.w,self.h),
                                                     flags=cv2.INTER_NEAREST).astype(bool)
            self.visible_shape = mask.shape
        n, lab, st, _ = cv2.connectedComponentsWithStats((bev > 0).astype(np.uint8), 8)
        keep = np.zeros(n, bool)
        self.dash_shapes = []  # centre and major axis of each distinct printed mark, in base
        self.dash_len = []  # lc2.13: length (m) of each mark in dash_shapes, same order
        self.dash_round = []  # lc2.13c: short near-round marks (length/width 1.15-1.5), centre only
        for k in range(1, n):
            x, y, w, h, a = st[k]
            if not 6 <= a <= 160:  # a dash is ~45 x 15 mm (27 px); arrows, stop lines are bigger
                continue
            ys, xs = np.nonzero(lab[y:y + h, x:x + w] == k)
            pts = np.c_[xs, ys].astype(float)
            if len(pts) < 5:
                continue
            ev, axes = np.linalg.eigh(np.cov(pts.T))
            length, width = 4 * math.sqrt(max(ev[1], 0)), 4 * math.sqrt(max(ev[0], 0))
            if length * self.RES <= 0.075 and width * self.RES <= 0.03 and length >= 1.5 * width:
                keep[k] = True
                self.dash_len.append(float(length * self.RES))
                self.dash_shapes.append((self.X1 - (y + float(ys.mean()) + .5) * self.RES,
                                         self.Y1 - (x + float(xs.mean()) + .5) * self.RES,
                                         -float(axes[1, 1]), -float(axes[0, 1])))
            elif length * self.RES <= 0.075 and width * self.RES <= 0.03 and length >= 1.15 * width:
                self.dash_round.append((self.X1 - (y + float(ys.mean()) + .5) * self.RES,
                                        self.Y1 - (x + float(xs.mean()) + .5) * self.RES))
        rr, cc = np.nonzero(keep[lab])
        x = self.X1 - (rr + 0.5) * self.RES
        y = self.Y1 - (cc + 0.5) * self.RES
        pts = np.c_[x, y]
        if len(pts) > 700:  # keep the fit cheap
            pts = pts[:: math.ceil(len(pts) / 700)]
        return pts

    def supported(self, f, side, narrow):
        """Require separate marks along the candidate and directions tangent to the same circle."""
        if f is None:
            return None
        cx, cy, r = f['cx'], f['cy'], f['r']
        if not all(math.isfinite(v) for v in (cx, cy, r)) or cy * side <= 0:
            return None
        stations, outer, inner = [], 0, 0
        for x, y, ux, uy in self.dash_shapes:
            dx, dy = x - cx, y - cy
            d = math.hypot(dx, dy)
            if d < 1e-4 or side * dy > .25 * r or x < .12:
                continue
            # The long direction of a guide dash is tangent, up to segmentation noise.
            if abs((ux * dx + uy * dy) / d) > math.sin(math.radians(34)):
                continue
            e_out, e_in = abs(d - r - HALF_W), abs(d - r + HALF_W)
            if min(e_out, e_in) > .017:
                continue
            stations.append(math.atan2(dx, -side * dy))
            if e_out < e_in:
                outer += 1
            else:
                inner += 1
        # One long blob must not by itself manufacture both a radius and a centre.
        # The range comparison below is circular, including near the angle wrap.
        span = max((abs(math.atan2(math.sin(a - b), math.cos(a - b)))
                    for a in stations for b in stations), default=0.0) * r
        if len(stations) < 2 or span < (.045 if narrow else .06):
            return None
        f['dash_outer'], f['dash_inner'] = outer, inner
        f['dash_span_m'] = round(span, 3)
        return f

    def track(self, pts: np.ndarray, side: float, prior: tuple) -> dict | None:
        """Refit near a circle already found (base frame cx, cy, R): the T1-curve way.

        No assumption that the circle touches the robot's heading, so a robot that
        has turned a little too much or too little still gets the guide's real curve."""
        if len(pts) < 15:
            return None
        pcx, pcy, pr = prior
        offs = np.arange(-0.06, 0.0601, 0.015)
        hyp = np.array([(pcx + a, pcy + b, pr + c) for a in offs for b in offs for c in offs])
        x, y = pts[:, 0][None, :], pts[:, 1][None, :]
        d = np.hypot(x - hyp[:, 0:1], y - hyp[:, 1:2])
        r = hyp[:, 2:3]
        outer = np.abs(d - (r + HALF_W)) < 0.012
        inner = np.abs(d - (r - HALF_W)) < 0.012
        # only the part of the circle ahead of the robot on the turn side
        ahead = (x > 0.12) & (side * (y - hyp[:, 1:2]) < 0)
        n_out, n_in = (outer & ahead).sum(axis=1), (inner & ahead).sum(axis=1)
        # Prefer similar fits near the measured prior. A single noisy blob must
        # not drag the local optimum to the edge of the search box frame after frame.
        shift_m = np.hypot(hyp[:, 0] - pcx, hyp[:, 1] - pcy) + np.abs(hyp[:, 2] - pr)
        score = n_out + n_in - 90.0 * shift_m
        best = int(np.argmax(score))
        if n_out[best] + n_in[best] < 15:
            return None
        cx, cyy, R = hyp[best]
        po, pi = pts[outer[best] & ahead[best]], pts[inner[best] & ahead[best]]
        res = np.zeros(1)
        for _ in range(8):
            res, jac = [], []
            for p, off in ((po, HALF_W), (pi, -HALF_W)):
                if len(p) == 0:
                    continue
                dx, dy = p[:, 0] - cx, p[:, 1] - cyy
                dd = np.hypot(dx, dy) + 1e-9
                res.append(dd - (R + off))
                jac.append(np.c_[-dx / dd, -dy / dd, -np.ones(len(p))])
            res, jac = np.concatenate(res), np.vstack(jac)
            step, *_ = np.linalg.lstsq(jac, -res, rcond=None)
            step = np.clip(step, -0.03, 0.03)
            cx, cyy, R = cx + step[0], cyy + step[1], R + step[2]
            if np.abs(step).max() < 1e-5:
                break
        rms = float(np.sqrt(np.mean(res ** 2))) if len(res) else 1.0
        if not (0.20 <= R <= 0.85) or rms > 0.010 or abs(R - pr) > 0.25 * pr:
            return None
        mode = 'both' if len(po) and len(pi) else ('outer only' if len(po) else 'inner only')
        return {'cx': float(cx), 'cy': float(cyy), 'r': float(R), 'n_out': int(len(po)), 'n_in': int(len(pi)),
                'rms': round(rms, 4), 'max_err': round(float(np.abs(res).max()), 4), 'mode': mode + ', tracked'}

    def fit(self, pts: np.ndarray, side: float) -> dict | None:
        """Lane-centre circle for one turn; side +1 left, -1 right."""
        if len(pts) < 30:
            return None
        x, y = pts[:, 0][None, :], pts[:, 1][None, :]
        r = self.grid[:, 0:1]
        x0 = self.grid[:, 1:2]
        cy = side * r
        d = np.hypot(x - x0, y - cy)
        # only points past the first 12 degrees of the arc (the straight lane
        # lines touch every circle at its start) and in its first 100 degrees
        along = (x - x0) / np.maximum(r, 1e-6)  # sin of the turned angle on the circle
        past = along > math.sin(math.radians(12))
        on_side = side * (y - cy) < 0.25 * r  # not beyond ~ the arc's far end
        outer = np.abs(d - (r + HALF_W)) < 0.012
        inner = np.abs(d - (r - HALF_W)) < 0.012
        ok = past & on_side
        n_out = (outer & ok).sum(axis=1)
        n_in = (inner & ok).sum(axis=1)
        score = np.where((n_out >= 12) & (n_in >= 5), n_out + n_in, 0)
        best = int(np.argmax(score))
        mode = 'both'
        if score[best] == 0:  # one guide line only: the better of outer-only / inner-only
            s_out = np.where(n_out >= 18, n_out, 0)
            s_in = np.where(n_in >= 18, n_in, 0)
            bo, bi = int(np.argmax(s_out)), int(np.argmax(s_in))
            if s_out[bo] == 0 and s_in[bi] == 0:
                return None
            if s_out[bo] >= s_in[bi]:
                best, mode = bo, 'outer only'
            else:
                best, mode = bi, 'inner only'
        rb, xb = self.grid[best]
        # refine on the inliers (same centre, radii R +- HALF_W)
        sel_o = (outer[best] & ok[best]) if mode != 'inner only' else np.zeros(len(pts), bool)
        sel_i = (inner[best] & ok[best]) if mode != 'outer only' else np.zeros(len(pts), bool)
        po, pi = pts[sel_o], pts[sel_i]
        cx, cyy, R = float(xb), float(side * rb), float(rb)
        res = np.zeros(1)
        for _ in range(10):  # Gauss-Newton on (cx, cy, R)
            res, jac = [], []
            for p, off in ((po, HALF_W), (pi, -HALF_W)):
                if len(p) == 0:
                    continue
                dx, dy = p[:, 0] - cx, p[:, 1] - cyy
                dd = np.hypot(dx, dy) + 1e-9
                res.append(dd - (R + off))
                jac.append(np.c_[-dx / dd, -dy / dd, -np.ones(len(p))])
            res, jac = np.concatenate(res), np.vstack(jac)
            step, *_ = np.linalg.lstsq(jac, -res, rcond=None)
            cx, cyy, R = cx + step[0], cyy + step[1], R + step[2]
            if np.abs(step).max() < 1e-5:
                break
        err = float(np.abs(res).max()) if len(res) else 1.0
        rms = float(np.sqrt(np.mean(res ** 2))) if len(res) else 1.0
        if not (0.20 <= R <= 0.85) or rms > 0.010:
            return None
        # the guides must leave our lane: dashes within the first 40 degrees of the turn
        allp = np.vstack([p for p in (po, pi) if len(p)])
        turned = np.arctan2(allp[:, 0] - cx, -side * (allp[:, 1] - cyy))
        if float(np.min(turned)) > math.radians(40):
            return None
        if mode != 'both':  # one line: it must run over a real stretch of arc, not one dash
            used = po if mode == 'outer only' else pi
            a = np.arctan2(used[:, 1] - cyy, used[:, 0] - cx)
            span = float(np.ptp(np.unwrap(np.sort(a))))
            if span < math.radians(15):
                return None
        return {'cx': cx, 'cy': cyy, 'r': R, 'n_out': int(len(po)), 'n_in': int(len(pi)),
                'rms': round(rms, 4), 'max_err': round(err, 4), 'mode': mode}


# --------------------------------------------------------------------------- #
# Camera process: wrap amode_drive.edgeline.centre_guess
# --------------------------------------------------------------------------- #
class _CameraSide:
    def __init__(self) -> None:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.exceptions import InvalidTopicNameException
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage, Image
        from std_msgs.msg import Header, String

        self.String, self.Image = String, Image
        self.Header, self.CompressedImage = Header, CompressedImage
        self.node = rclpy.create_node('amode_turn_guides')
        self.pub = self.node.create_publisher(String, '/amode/turn_guides', 10)
        self.dbg = self.dbg_jpeg = None
        try:
            self.dbg = self.node.create_publisher(Image, DEBUG_TOPIC, qos_profile_sensor_data)
            self.dbg_jpeg = self.node.create_publisher(CompressedImage, DEBUG_TOPIC + '/compressed',
                                                       qos_profile_sensor_data)
        except (InvalidTopicNameException, RuntimeError, ValueError) as exc:
            _log(f'debug image publisher unavailable on {DEBUG_TOPIC}: {exc}')
        self.ground = None
        self.pose = None
        self.pose_time = -math.inf
        self.inner_tracker = InnerDashTracker(HALF_W)
        self.support = MeasuredSupport()
        self.view = DashView()
        self.left_run = (0, False, 0)  # (mission generation, active V2L, PC receipt time ns)
        self.left_goal_id = None
        self.right_epoch = (None, 0)
        self.right_curb = RightCurbSurvey()
        self.processed_run = 0
        self.suspended_left = False
        self.armed_seen = None
        self.node.create_subscription(String, '/amode/guard_status', self._guard_epoch, 10)
        self.node.create_subscription(String, '/amode/g3_vision_event', self._mission, 10)
        self.phase_info = ('', -math.inf)
        self.road_id = None
        self.north_id = None
        self.road_control = (None, (), '', -math.inf)
        self.control_hint = ('', -math.inf)
        self.approved = ((), -math.inf)
        from nav_msgs.msg import Path as RosPath
        self.node.create_subscription(RosPath, '/pinky_1/v6/planning/approved_odom_route',
                                      self._approved_route, 1)
        self.node.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)
        try:
            from amode_vision_msgs.msg import LaneObservation
            topic = os.environ.get('AMODE_LANE_OBS_TOPIC', '/pinky_1/v6/vision/lane')
            self.node.create_subscription(LaneObservation, topic, _r6_note_width, qos_profile_sensor_data)
            _log(f'r6 camera: measuring the lane width live on {topic}')
        except Exception as e:  # noqa: BLE001
            _log(f'r6 camera: lane width input unavailable ({e!r})')
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        self.finder = None
        self.last = 0.0
        self.count = 0
        self.frame_seq = 0
        self.crossing = False
        self.node.create_subscription(String, '/amode/drive_status', self._phase, 10)
        self.proposals = {}
        self.busy = False
        self.tracks: dict[str, tuple] = {}  # turn -> (time, cx_odom, cy_odom, r), smoothed
        _log('entry-r4 camera ready: /amode/turn_guides')

    def _mission(self, m):
        try:
            command = json.loads(m.data)
            cmd = command.get('cmd')
            if cmd in ('start', 'stop', 'cancel', 'resume'):
                self.z20_outlet_id = (command.get('goal_id') if cmd == 'start'
                                      and command.get('z20_outlet') is True else None)
                self.z20_short_id = (command.get('goal_id') if cmd == 'start'
                                     and command.get('z20_short') is True else None)
                self.z20_bar_id = (command.get('goal_id') if cmd == 'start'
                                   and command.get('z20_bar') is True else None)
                self.z20_west_id = (command.get('goal_id') if cmd == 'start'
                                    and command.get('z20_west') is True else None)
                self.z19_west_id = (command.get('goal_id') if cmd == 'start'
                                    and command.get('z19_west') is True else None)
                self.north_id = (command.get('goal_id') if cmd == 'start'
                                 and command.get('z18_north') is True else None)
                self.road_id = (command.get('goal_id') if cmd == 'start'
                                and command.get('scenario') == 'G3' else None)
                ident = command.get('goal_id') if cmd == 'start' and command.get('scenario') == 'V2R' else None
                self.right_epoch = (ident,time.time_ns())
                e,active,_ = self.left_run
                if cmd=='stop':
                    self.suspended_left = active
                    active=False
                elif cmd=='resume':
                    active=active or self.suspended_left
                    self.suspended_left=False
                else:
                    active=cmd=='start' and command.get('scenario')=='V2L'
                    self.left_goal_id = command.get('goal_id') if active else None
                    self.sw_id = self.left_goal_id if command.get('sw_left') is True else None
                    self.suspended_left=False
                self.left_run = (e+1,active,time.time_ns())
        except (ValueError, AttributeError, TypeError):
            pass

    def _guard_epoch(self, m):
        try:
            armed = json.loads(m.data).get('armed')
            if type(armed) is not bool:
                return
            if self.armed_seen is not None and armed != self.armed_seen:
                self.right_epoch = (self.right_epoch[0],time.time_ns())
                e,active,_ = self.left_run
                self.left_run = (e+1,active,time.time_ns())
            self.armed_seen = armed
        except (ValueError, TypeError, AttributeError):
            pass

    def _approved_route(self, m):
        if m.header.frame_id.lstrip('/') == 'odom':
            self.approved = ([(z.pose.position.x, z.pose.position.y) for z in m.poses],
                             time.monotonic())

    def _debug(self, img, pts, out) -> None:
        raw = self.dbg is not None and self.dbg.get_subscription_count() > 0
        jpeg = self.dbg_jpeg is not None and self.dbg_jpeg.get_subscription_count() > 0
        if not (raw or jpeg):
            return
        im = _draw_debug(self, img, pts, out)
        header = self.Header(frame_id='camera_optical_frame')
        header.stamp.sec, header.stamp.nanosec = divmod(out['frame_time_ns'], 1_000_000_000)
        if raw:
            self.dbg.publish(self.Image(header=header, height=im.shape[0], width=im.shape[1],
                                        encoding='bgr8', step=im.shape[1] * 3, data=im.tobytes()))
        if jpeg:
            import cv2
            ok, data = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                self.dbg_jpeg.publish(self.CompressedImage(header=header,
                                      format='bgr8; jpeg compressed bgr8', data=data.tobytes()))

    def _phase(self, m) -> None:
        try:
            d = json.loads(m.data)
            if (self.right_epoch[1] == 0 and d.get('turn_scenario') == 'V2R'
                    and d.get('goal_id') and d.get('state') not in ('hold','turn_locked','idle')):
                self.right_epoch = (d['goal_id'],time.time_ns())
            self.road_control = (d.get('vision_id'), d.get('vision_path_odom', ()),
                                 d.get('vision_src', ''), time.monotonic())
            following = d.get('src') in ('guide', 'guide_predict', 'exit_join')
            self.phase_info = (d.get('guide_mode', '') if following else '', time.monotonic())
            tag=d.get('guide_mode',''); hint=''
            if tag=='r4_locked':
                hint='STOP / new goal required: '+str(d.get('why',''))[:40]
            elif tag=='r4_reacquire' or d.get('src')=='reacquire':
                rr=d.get('reacquire') or {}
                hint=f"LOOK {rr.get('reframe_state','')}  yaw {rr.get('reframe_yaw_deg',0):.1f}/{rr.get('reframe_target_deg',0):.1f} deg"
            self.control_hint=(hint,time.monotonic())
            self.crossing = (d.get('state') in ('turn', 'no_guide','reacquire','exit_verify') or
                             d.get('src') in ('guide', 'guide_predict', 'turn', 'exit_join', 'guide_hold'))
        except (ValueError, TypeError, AttributeError):
            pass

    def _odom(self, m) -> None:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.pose_time = time.monotonic()

    def on_image(self, img, ground) -> None:
        """Called from the team's image callback: hand the frame to a worker thread."""
        now = time.monotonic()
        if self.busy or now - self.last < RATE_S or self.pose is None:
            return
        self.last = now
        self.frame_seq += 1
        frame_time_ns = time.time_ns()
        if self.finder is None:
            self.finder = GuideFinder(ground)
            self.ground = ground
        args = (img.copy(), self.pose, self.frame_seq, frame_time_ns, self.crossing,
                now - self.pose_time <= .30, (self.road_id, getattr(ground,'road_stamp_ns',0),
                                             getattr(ground,'road_pose',None)))
        self.busy = True
        try:
            threading.Thread(target=self._measure, args=args, daemon=True).start()
        except RuntimeError:
            self.busy = False
            _log('guide worker unavailable; retrying on the next frame')

    def _measure(self, img, pose, seq, frame_time_ns, crossing, pose_fresh, road_capture) -> None:
        try:
            self._measure_one(img, pose, seq, frame_time_ns, crossing, pose_fresh, road_capture)
        except Exception as e:  # noqa: BLE001
            # Do not leave an earlier successful measurement looking current when
            # processing fails. Explicitly mark this distinct frame as unavailable.
            try:
                lost = {'seq': seq, 'frame_time_ns': frame_time_ns, 't': frame_time_ns * 1e-9,
                        'n_pts': 0, 'left_lost': True, 'right_lost': True, 'error': type(e).__name__}
                self.pub.publish(self.String(data=json.dumps(lost)))
            except Exception:
                pass
            _log(f'measurement failed: {e!r}')
        finally:
            self.busy = False

    def _measure_one(self, img, pose, seq, frame_time_ns, crossing, pose_fresh, road_capture) -> None:
        pts = self.finder.dash_points(img)
        out = {'seq': seq, 'frame_time_ns': frame_time_ns, 't': frame_time_ns * 1e-9,
               'n_pts': int(len(pts)), 'left_lost': True, 'right_lost': True}
        ident, ns, capture = road_capture
        north = self.north_id
        if (north and north in (ident, self.left_goal_id) and capture
                and -.05 <= (frame_time_ns-ns)*1e-9 <= .30):
            from north_entry_z18 import divider
            strip = divider(self.finder, img)
            if strip is not None and north == self.north_id:
                out['north_divider'] = dict(id=north, ns=ns, pose=capture, strip=strip)
        if ident and ident == self.road_id and capture and -.05 <= (frame_time_ns-ns)*1e-9 <= .35:
            import link_paint
            live, _ = _r6_live_half(.65)
            half = live if live and .075 <= live <= .11 else HALF_W
            outer = []
            out['road'] = dict(outer=outer, goal_id=ident, ns=ns, pose=capture,
                               curb=link_paint.measure(self.finder, half, outer=outer),
                               mouth=link_paint.mouth(self.finder),
                               dashes=self.finder.dash_shapes[:80],
                               dash_len=self.finder.dash_len[:80],
                               dash_round=self.finder.dash_round[:80])
            if ident == getattr(self,'z20_outlet_id',None) and pose_fresh:
                try:
                    from short_right_z20 import tangent
                    out['z20_outlet'] = tangent(self.finder,capture,ns,ident)
                except (ArithmeticError,ValueError,TypeError,AttributeError,IndexError,RuntimeError) as exc:
                    out['z20_outlet_reason'] = type(exc).__name__
            if ident == getattr(self,'z20_bar_id',None) and pose_fresh:
                from station_bar_z20 import stripe
                try:
                    out['road']['station_bar'] = stripe(self.finder)
                except (IndexError,ValueError,TypeError,ArithmeticError):
                    out['road']['station_bar'] = None
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        now = time.monotonic()
        # Associate the left dashes before estimating their centreline. A G3
        # right goal selects the separate solid-curb detector below.
        out['pose_odom'] = pose
        try:
            epoch, is_left, start_ns = self.left_run
            left_goal = self.left_goal_id if is_left else None
            if is_left and frame_time_ns >= start_ns:
                out['left_goal_id'] = left_goal
                if (left_goal and left_goal == getattr(self,'z19_west_id',None)
                        and pose_fresh and capture is not None and ns >= start_ns
                        and -.05 <= (frame_time_ns-ns)*1e-9 <= .30):
                    from left_z19 import spots
                    try:
                        out['z19_spots'] = spots(self.finder, capture)
                        out['z19_capture'] = ns
                    except (ValueError, TypeError, ArithmeticError, self.finder.cv2.error):
                        out['z19_spots'] = []
                if (left_goal and left_goal == getattr(self,'z20_west_id',None)
                        and pose_fresh and capture is not None and ns >= start_ns
                        and -.05 <= (frame_time_ns-ns)*1e-9 <= .30):
                    from west_rows_z20 import west_spots
                    try:
                        out['z20_west_spots'] = west_spots(self.finder, capture)
                        out['z19_capture'] = ns
                    except (ValueError, TypeError, ArithmeticError, self.finder.cv2.error):
                        out['z20_west_spots'] = []
            if self.processed_run != epoch:
                self.inner_tracker = InnerDashTracker(_r6_set_half('camera'))
                self.support.reset()
                self.view.reset()
                self.processed_run = epoch
            shapes = self.finder.dash_shapes
            if left_goal and left_goal == getattr(self, 'sw_id', None):
                shapes = sw_dashes(img, self.ground)
                if pose_fresh and capture is not None and ns >= start_ns:
                    out['north_capture_ns'] = ns
                    out['north_epoch'] = epoch
            if left_goal:
                shapes, out['zebra_xy'] = split_zebra(self.finder, shapes)
            inner = self.inner_tracker.observe(shapes, pose, seq, frame_time_ns,
                                               crossing=crossing) if pose_fresh else None
            out['inner_reason'] = self.inner_tracker.last_reason if pose_fresh else 'stale camera odometry'
            out['inner_tracking'] = dict(self.inner_tracker.diagnostics) if pose_fresh else {}
            # No cross-goal memory. A lost frame cannot publish cached points alone.
            extra = (self.support.observe(inner, pose, seq, frame_time_ns)
                     if pose_fresh and is_left and frame_time_ns >= start_ns else None)
            if inner is not None and frame_time_ns >= start_ns and epoch == self.left_run[0]:
                if extra is not None:
                    inner['measured_support'] = extra
                out['left_inner'] = inner
                out['left_lost'] = False
        except (ValueError, TypeError, ArithmeticError) as exc:
            out['inner_reason'] = 'invalid inner observation: ' + type(exc).__name__
        try:
            out['dash_view'] = self.view.inspect(out.get('left_inner'),pose,frame_time_ns,
                                                ground=self.ground,image_shape=img.shape,pose_fresh=pose_fresh)
        except (ValueError,TypeError,ArithmeticError,IndexError,AttributeError) as exc:
            out['dash_view']={'state':'projection_unavailable','error':type(exc).__name__}
        right_epoch = self.right_epoch
        out['right_goal']=right_epoch[0]
        if right_epoch[0]:
            out['right_reason'] = 'waiting for a fresh camera pose'
        if right_epoch[0] and pose_fresh and frame_time_ns >= right_epoch[1]:
            curb = self.right_curb.observe(right_epoch,self.finder,HALF_W,pose,seq,out['t'],crossing)
            out['right_reason'] = self.right_curb.reason
            if curb is not None and self.right_epoch == right_epoch:
                out['right'], out['right_lost'] = curb, False
        short_id = getattr(self, 'z20_short_id', None)
        if (short_id and short_id in (right_epoch[0],self.left_goal_id)
                and pose_fresh and capture and not crossing and -.05 <= (frame_time_ns-ns)*1e-9 <= .30):
            try:
                from short_right_z20 import ShortRight, tangent
                axis = tangent(self.finder,capture,ns,short_id)
                if axis and self.z20_short_id == short_id:
                    out['z20_tangent'] = axis
                if (short_id == right_epoch[0] and ns >= right_epoch[1]
                        and self.right_epoch == right_epoch):
                    if not hasattr(self,'short_right'):
                        self.short_right = ShortRight()
                    survey = self.short_right.observe(right_epoch,self.finder,.0975,capture,
                                                      seq,ns*1e-9,crossing)
                    out['z20_right_reason'] = self.short_right.reason
                    if survey and survey['rail_confirmed'] and self.right_epoch == right_epoch:
                        out['z20_right_survey'] = survey
            except (ValueError,TypeError,AttributeError,IndexError,ArithmeticError,RuntimeError) as exc:
                out['z20_right_reason'] = 'short survey unavailable: '+type(exc).__name__
        # Legacy right-turn scenarios still use their original dashed guide.
        for name, side in (() if right_epoch[0] or ident else (('right', -1.0),)):
            tr = self.tracks.get(name)
            # A short loss in the intersection does not erase the identity of the
            # turn. On a new approach, discard old hypotheses with no recent support.
            if tr is not None and not crossing and now - tr[0] > 1.2:
                tr = None
                self.tracks.pop(name, None)
            prior = None
            if tr is not None:
                dx, dy = tr[1] - x, tr[2] - y
                prior = (c * dx + s * dy, -s * dx + c * dy, tr[3])
            def compatible(f):
                if f is None or prior is None:
                    return False
                delta_c = math.hypot(f['cx'] - prior[0], f['cy'] - prior[1])
                # Gate the centre as well as the radius, in a common coordinate frame.
                return delta_c <= .75 * HALF_W and abs(f['r'] - prior[2]) <= min(.65 * HALF_W, .20 * prior[2])
            def full():
                return self.finder.supported(self.finder.fit(pts, side), side, False)
            def local():
                z = self.finder.supported(self.finder.track(pts, side, prior), side, True)
                return z if compatible(z) else None
            f = None
            if prior is not None and not crossing:
                # Tangency to the approach lane is informative before entry. A
                # disagreeing global proposal needs confirmation on separate frames.
                candidate = full()
                f = candidate if compatible(candidate) else None
                if candidate is None and f is None:
                    f = local()
            elif prior is not None:
                # On the turn, cx>0 does not mean "approaching". Prefer physical
                # continuity in odom over a new circle tangent to today's heading.
                f = local()
                candidate = full() if f is None else None
                if f is None and compatible(candidate):
                    f = candidate
                # The controller deals with temporary loss. Never reset a live
                # crossing to an unrelated circle simply because a frame fits it.
                if f is None:
                    candidate = None
            else:
                candidate = full()
            if f is None and candidate is not None:
                zx = x + c * candidate['cx'] - s * candidate['cy']
                zy = y + s * candidate['cx'] + c * candidate['cy']
                zr = candidate['r']
                old = self.proposals.get(name)
                agree = (old is not None and old[0] == seq - 1 and
                         math.hypot(zx - old[1], zy - old[2]) <= .65 * HALF_W and
                         abs(zr - old[3]) <= .5 * HALF_W)
                n = old[4] + 1 if agree else 1
                self.proposals[name] = seq, zx, zy, zr, n
                if n >= (2 if tr is None else 3):
                    f, tr = candidate, None
            else:
                self.proposals.pop(name, None)
            if f:
                bx, by = f['cx'], f['cy']
                cxo, cyo, rr = x + c * bx - s * by, y + s * bx + c * by, f['r']
                if tr is not None:
                    cxo, cyo, rr = 0.6 * cxo + 0.4 * tr[1], 0.6 * cyo + 0.4 * tr[2], 0.6 * rr + 0.4 * tr[3]
                f = dict(f, r=rr, cx=c * (cxo - x) + s * (cyo - y), cy=-s * (cxo - x) + c * (cyo - y),
                         cx_odom=cxo, cy_odom=cyo, seq=seq, t=out['t'])
                self.tracks[name] = now, cxo, cyo, rr
                out[name], out[name + '_lost'] = f, False
        if 'left_inner' in out:
            if epoch != self.left_run[0]:
                out.pop('left_inner',None)
                out['left_lost'] = True
            else:
                out['left_run_ns'] = start_ns
        self.pub.publish(self.String(data=json.dumps(out)))
        try:
            self._debug(img, pts, out)
        except Exception as e:  # noqa: BLE001
            _log(f'debug image failed: {e!r}')
        if 'left' in out or 'right' in out:
            self.count += 1
            if self.count % 10 == 1:
                msg = ', '.join(f"{k} r={out[k]['r']:.3f} centre ({out[k]['cx']:.2f},{out[k]['cy']:+.2f}) "
                                f"rms {out[k]['rms'] * 1000:.0f} mm" for k in ('left', 'right') if k in out)
                _log(f'guides seen: {msg}')


def _draw_debug(side, img, pts, out):
    import cv2

    g = side.ground
    for x, y in (() if out.get('right_goal') else pts[::2]):
        q = g.pixel(float(x), float(y))
        if q and 0 <= q[0] < img.shape[1] and 0 <= q[1] < img.shape[0]:
            cv2.circle(img, q, 2, (255, 255, 255), -1)
            cv2.circle(img, q, 2, (0, 0, 0), 1)
    colours = {'left': (255, 255, 0), 'right': (255, 0, 255)}
    lines = []
    # For V2L the displayed points come from this exact image; green is the
    # last separately published controller route (2 Hz), never a detector guess.
    road = out.get('road') or {}
    pose = road.get('pose') or out.get('pose_odom')
    inner = None if out.get('right_goal') or side.road_id else out.get('left_inner')
    if pose is not None:
        px, py, th = pose
        co, si = math.cos(th), math.sin(th)
        def pixel(pt):
            x, y = pt[0] - px, pt[1] - py
            fx, fy = co*x + si*y, -si*x + co*y
            if fx < .12:
                return None
            q = g.pixel(fx, fy)
            return q if q and -500 < q[0] < img.shape[1]+500 and -500 < q[1] < img.shape[0]+500 else None
        def draw_obs(pts, colour, line):
            prev = None
            for pt in pts:
                q = pixel(pt)
                if q is not None:
                    if line and prev is not None: cv2.line(img, prev, q, colour, 3)
                    if not line: cv2.circle(img, q, 5, colour, -1)
                prev = q
        if inner:
            draw_obs(inner['inner_odom'], (0,170,255), False)
            support = inner.get('measured_support')
            if support:
                k = support['knots']; i = support['before']; j = i+support['live']
                # Blue circles only for earlier observations visible in this image.
                draw_obs(k[:i]+k[j:], (255,110,65), False)
            draw_obs(inner['points_odom'], (255,255,0), True)
        if side.road_id:
            ident, selected, label, when = side.road_control
            if ident == side.road_id and time.monotonic() - when < .32:
                draw_obs(selected, (95,235,95), True)
                lines.append('G3 ' + label + ' / green: steering path')
            else:
                lines.append('G3 waiting for visual steering')
        phase, pt = side.phase_info
        route, rt = side.approved
        if not side.road_id and (phase.startswith('r4_') or phase=='g3_right') and time.monotonic()-pt < .5 and time.monotonic()-rt < .75:
            draw_obs(route, (95,235,95), True)
    if inner:
        sup=inner.get('measured_support') or {}
        lines.append(f"left live {inner['n_inner']}  previous {sup.get('before',0)}+{sup.get('after',0)}")
        lines.append("centre: cyan  previous: blue  command: green")
    elif not side.road_id and not out.get('right_goal'):
        lines.append("left: " + str(out.get('inner_reason', 'not seen'))[:50])
    for name in (() if side.road_id else ('right',)):
        f = out.get(name)
        if not f:
            reason = out.get('right_reason', 'no fresh curb') if out.get('right_goal') else '-'
            lines.append(f'{name}: {reason}')
            continue
        if f.get('right_goal'):
            # Only mark the exact interval supported by pixels in this image.
            # The independently published green line is the actual steering path.
            for key, colour in (('paint',(0,165,255)),('centre',(255,255,0))):
                for fx,fy in f[key]:
                    q=g.pixel(fx,fy)
                    if q and 0<=q[0]<img.shape[1] and 0<=q[1]<img.shape[0]:
                        cv2.circle(img,q,3,colour,-1)
            lines.append(f"right curb orange, centre cyan; r={f['r']:.2f} m, seen {f['curb_span_deg']} deg")
            continue
        side_sign = 1.0 if name == 'left' else -1.0
        for rr, thick in ((f['r'] + HALF_W, 1), (f['r'], 3), (f['r'] - HALF_W, 1)):
            poly = []
            for k in range(0, 101, 4):
                a = math.radians(k)
                x = f['cx'] + rr * math.sin(a)
                y = f['cy'] - side_sign * rr * math.cos(a)
                q = g.pixel(x, y)
                if q and -50 < q[0] < img.shape[1] + 50 and g.horizon <= q[1] < img.shape[0] + 50:
                    poly.append(q)
            if len(poly) >= 2:
                cv2.polylines(img, [np.array(poly, np.int32)], False, colours[name], thick)
        lines.append(f"{name}: r {f['r']:.2f} start {f['cx']:+.2f} {f.get('mode', 'both')} rms {f['rms'] * 1000:.0f}mm")
    if not out.get('right_goal'):
        try:
            lines.append(draw_view(img,out.get('dash_view',{})))
        except (ValueError,TypeError,ArithmeticError,IndexError,AttributeError):
            pass
    if 'zebra_xy' in out:
        lines.append("zebra excluded %d" % len(out['zebra_xy']))
        for a,b in out['zebra_xy']:
            q = g.pixel(a,b)
            if q is not None:
                cv2.drawMarker(img,q,(0,100,255),cv2.MARKER_TILTED_CROSS,10,2)
    hint,ht=side.control_hint
    if hint and time.monotonic()-ht<.7:lines.append(hint)
    if not out.get('right_goal'):
        lines.append(f"dash px {out.get('n_pts', 0)}")
    for i, t in enumerate(lines):
        y = img.shape[0] - 12 - 22 * (len(lines) - 1 - i)
        cv2.putText(img, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 4)
        cv2.putText(img, t, (8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return img


def install_camera_side() -> None:
    from amode_drive import edgeline

    orig = edgeline.centre_guess
    state = {'side': None, 'failed': False}

    def centre_guess(img, ground, *a, **k):
        if not state['failed']:
            try:
                if state['side'] is None:
                    state['side'] = _CameraSide()
                state['side'].on_image(img, ground)
            except Exception as e:  # noqa: BLE001  never break the team's node
                state['failed'] = True
                _log(f'camera side off: {e!r}')
        return orig(img, ground, *a, **k)

    edgeline.centre_guess = centre_guess


# --------------------------------------------------------------------------- #
# Brain process: use the latest guides when the turn begins
# --------------------------------------------------------------------------- #
class _BrainSide:
    def __init__(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.latest: dict[str, tuple[float, dict]] = {}
        self.inner_packet = None
        self.left_not_before = 0
        self.right_goal = None
        self.right_surveys = deque(maxlen=120)
        self.armed_seen = None
        self.hist: dict[str, list[dict]] = {'left': [], 'right': []}
        self.node = rclpy.create_node('amode_turn_guides_listener')
        self.node.create_subscription(String, '/amode/turn_guides', self._on, 10)
        self.node.create_subscription(String, '/amode/g3_vision_event', self._reset_event, 10)
        self.node.create_subscription(String, '/amode/guard_status', self._guard_event, 10)
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        _log('brain side listening on /amode/turn_guides')

    def _reset_event(self, m):
        try:
            command = json.loads(m.data)
            if command.get('cmd') in ('start','stop','cancel','resume'):
                self.left_not_before = time.time_ns()
                self.inner_packet = None
                self.right_goal = (command.get('goal_id') if command.get('cmd') == 'start'
                                   and command.get('scenario') == 'V2R' else None)
                self.right_surveys.clear()
                self.hist['right'] = []
                self.latest.pop('right',None)
        except (ValueError, TypeError, AttributeError):
            pass

    def _guard_event(self, m):
        try:
            armed = json.loads(m.data).get('armed')
            if type(armed) is bool:
                if self.armed_seen is not None and self.armed_seen != armed:
                    self.left_not_before = time.time_ns()
                    self.inner_packet = None
                    self.right_surveys.clear()
                    self.hist['right'] = []
                    self.latest.pop('right',None)
                self.armed_seen=armed
        except (ValueError,TypeError,AttributeError):
            pass

    def _on(self, m) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        now = time.monotonic()
        # A lost packet replaces the previous observation immediately.
        ns = d.get('frame_time_ns', 0)
        old = self.inner_packet
        # Camera and controller share the PC clock. Late or out-of-order packets
        # cannot renew the blind travel budget at a new, unrelated robot pose.
        if isinstance(ns, int) and ns >= self.left_not_before and (old is None or ns > old[1].get('frame_time_ns', 0)):
            self.inner_packet = (now, d)
            extra = d.get('z20_right_survey')
            if (self.right_goal and d.get('right_goal') == self.right_goal and isinstance(extra,dict)
                    and extra.get('right_goal') == self.right_goal and extra.get('rail_confirmed') is True
                    and extra.get('z20_outlet_to') and extra.get('seq') == d.get('seq')
                    and self.left_not_before <= extra['t']*1e9 and 0 <= time.time()-extra['t'] <= .4):
                self.right_surveys.append(extra)
        for k in ('right',):
            g = d.get(k)
            if g and (g.get('right_goal') != self.right_goal or
                      ns < self.left_not_before or not 0 <= time.time_ns()-ns <= STEER_S*1e9):
                g = None
            h = self.hist[k]
            if not g:
                self.hist[k] = []
                self.latest.pop(k, None)
                continue
            if h and g['seq'] == h[-1]['seq'] and g['t'] == h[-1]['t']:
                continue
            prev = h[-1] if h else None
            self.hist[k] = [g]
            if (prev and prev['seq']+1 == g['seq'] and 0 < g['t']-prev['t'] <= STEER_S
                    and math.dist((prev['cx_odom'],prev['cy_odom']),(g['cx_odom'],g['cy_odom'])) <= .05
                    and abs(prev['r']-g['r']) <= .04):
                self.latest[k] = (now,g)
                if self.right_goal:
                    self.right_surveys.append(g)
            else:
                self.latest.pop(k,None)

    def get(self, turn: str):
        got = self.latest.get(turn)
        if got and time.monotonic() - got[0] <= FRESH_S:
            return got[1]
        return None


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _lane_heading(points):
    """Estimate the direction of the near section. Reject a short or visibly bending section."""
    if not points or len(points) < 4:
        return None
    x, y = points[0]
    near = [(x, y)]
    for p in points[1:]:
        if not all(math.isfinite(v) for v in p[:2]):
            return None
        if math.dist(near[-1], p[:2]) > 1e-4:
            near.append(p[:2])
        if math.hypot(p[0]-x, p[1]-y) >= 0.12:
            break
    bx, by = near[-1]
    span = math.hypot(bx-x, by-y)
    if len(near) < 3 or span < 0.05 or not math.isfinite(span):
        return None
    # Compare the two halves, so paint/edge noise in a single short segment has little weight.
    m = min(near[1:-1], key=lambda p: abs(math.hypot(p[0]-x, p[1]-y) - span/2))
    h1, h2 = math.atan2(m[1]-y, m[0]-x), math.atan2(by-m[1], bx-m[0])
    if abs(_wrap(h2-h1)) > math.radians(14):
        return None
    return math.atan2(by-y, bx-x)


class TurnHeadingGuard:
    """One instance per crossing. A latched fault requires a new begin and instance.

    update(yaw, time_s) returns False on fault. allow_exit(junction, sense, lane)
    both updates and checks for a fresh, consistent outgoing lane. info() returns
    JSON-serializable drive-status fields. The caller must command zero on fault.
    """
    def __init__(self, turn, entry_yaw):
        if turn not in ("left", "right"):
            raise ValueError(f"unsupported junction turn {turn!r}")
        self.side = 1 if turn == "left" else -1
        self.yaw = entry_yaw
        self.progress = self.peak = 0.  # radians, positive in requested direction
        self.fault = "" if math.isfinite(entry_yaw) else "invalid entry yaw"
        self.bad_since = None
        self.good = 0
        self.last_good = None
        self.last_sample = None

    def update(self, yaw, time_s):
        if self.fault:
            return False
        if not math.isfinite(yaw) or not math.isfinite(time_s):
            self.fault = "invalid odometry yaw or time"
            return False
        # Per-observation wrapping preserves cumulative sign across +/- pi. Calling this
        # twice for the same pose (leave then drive in one tick) adds exactly zero.
        delta = _wrap(yaw - self.yaw)
        self.yaw = yaw
        if abs(delta) > math.radians(60):
            self.fault = "discontinuous odometry yaw"
            return False
        self.progress += self.side * delta
        self.peak = max(self.peak, self.progress)
        deg = math.degrees(self.progress)
        retreat = math.degrees(self.peak - self.progress)
        if deg <= -18 or retreat >= 32:
            self.fault = "wrong-way turn"
        elif deg <= -11 or retreat >= 22:
            if self.bad_since is None or time_s < self.bad_since:
                self.bad_since = time_s
            elif time_s - self.bad_since >= 0.30:
                self.fault = "sustained wrong-way turn"
        else:
            self.bad_since = None
        return not self.fault

    def allow_exit(self, junction, s, lane):
        """Replace Junction.leave entirely, including its unconditional path-end branch."""
        yaw, now = s.odom[2], s.t
        if not self.update(yaw, now) or self.bad_since is not None:
            return False
        # A brief gap does not erase independent sightings. No unseen lane can take over.
        if self.last_good and not 0 <= now - self.last_good[0] <= 0.65:
            self.good, self.last_good = 0, None
        if lane is None:
            return False
        h = _lane_heading(lane)
        cfg, line = junction.config, junction.line
        if h is None or line is None:
            self.good, self.last_good = 0, None
            return False
        # Compare the observed **outgoing** lane with the planned path where that lane
        # starts. This supports oblique exits without giving a nearby transverse lane control.
        s0, off = line.project(lane[0], junction.at, line.length)
        path_h = line.at(s0)[2]
        lane_rel = _wrap(h - yaw)
        lane_turn = self.progress + self.side * lane_rel
        agree = math.radians(cfg.agree_deg)
        required = max(math.radians(25.), min(math.radians(cfg.handover_deg), 0.75*lane_turn))
        ok = (self.progress >= required and math.radians(35.) <= lane_turn < math.pi
              and abs(off) <= cfg.agree_m and abs(_wrap(h-path_h)) <= agree
              and abs(lane_rel) <= agree)
        if not ok:
            self.good, self.last_good = 0, None
            return False
        # LaneChoice.pick returns the original vision/edge list. Use its observation
        # timestamp, never the 20 Hz controller tick, to count distinct camera updates.
        if lane is s.lane:
            token = ("vision", s.lane_t)
        elif lane is s.edge:
            token = ("edge", s.edge_t)
        else:
            return False
        if token != self.last_sample:
            consistent = self.last_good is not None and abs(_wrap(h-self.last_good[1])) <= math.radians(12)
            if consistent:
                # Origins move along the lane as the robot drives. Compare the transverse shift.
                a = self.last_good[2]
                lateral = -(lane[0][0]-a[0])*math.sin(h) + (lane[0][1]-a[1])*math.cos(h)
                consistent = abs(lateral) <= cfg.agree_m
            self.good = self.good + 1 if consistent else 1
            self.last_good = (now, h, tuple(lane[0]))
            self.last_sample = token
        return self.good >= 2

    def info(self):
        return {"turn_progress_deg": round(math.degrees(self.progress), 2),
                "turn_peak_deg": round(math.degrees(self.peak), 2),
                "turn_fault": self.fault, "exit_lane_samples": self.good}


class _ObservedLane(list):
    """Preserve V6 observation identity and boundary evidence through the ROS adapter."""


def _tag_observed_lanes():
    from amode_drive.ros import convert
    original = convert.lane_points
    if getattr(original, '_r2_lane_tag', False):
        return

    def lane_points(msg, odom, base_frame, odom_frame):
        if hasattr(msg, 'centerline'):
            _r6_note_width(msg)
        pts = original(msg, odom, base_frame, odom_frame)
        if pts is None or not hasattr(msg, 'centerline'):
            return pts
        lane = _ObservedLane(pts)
        st = msg.header.stamp
        lane.frame_ns = int(st.sec)*1_000_000_000 + int(st.nanosec)
        tag_observation(lane, msg, odom, base_frame, odom_frame)
        # A reported boundary is supporting camera evidence, not ground truth.
        from right_final_map import observed_boundary_points
        lane.observed_sides = sum(len(b) >= 3 for b in observed_boundary_points(lane))
        lane.has_centre = bool(msg.centerline.valid and len(msg.centerline.points) >= 3)
        return lane

    lane_points._r2_lane_tag = True
    convert.lane_points = lane_points




# --- entry-r5: the inner guide leaves the camera's view on the turn side long before the
# outlet lane comes into view. Instead of stopping at the end of the observed pieces, the
# measured centre route is continued on its own measured curvature (the T1 way) round to
# the outlet heading, then straight. Fresh paint keeps replacing it; the outlet lane, once
# seen, takes over (exit_proposal now has a future part of the route to agree with).
R5_MIN_R, R5_MAX_R = 0.20, 0.75
R5_EXIT_STRAIGHT = 0.45
R5_BLIND_CAP = 1.30
# entry-r6
R6_FRAMES = 3                      # fresh outlet-lane frames in a row before lane keeping takes over
R6_MIN_TURN = math.radians(45)     # turned at least this far (heading check, not steering)
R6_LANE_DEG = math.radians(30)     # outlet lane direction vs the robot, and vs entry + 90 deg
R6_PREDICT_SHARE = float(os.environ.get('AMODE_R6_PREDICT_SHARE', '0.85'))  # r5 used 0.55, r6 0.80
R6_TURN_SPEED = min(0.10, max(0.03, float(os.environ.get('AMODE_R6_TURN_SPEED', '0.07'))))  # left crossing speed (team default 0.05; team v_max 0.10)
R6_LEAD_M = 0.03                   # curvature looked up this far ahead (camera/command delay)


def _r5_heading(pts, i0, i1):
    (x0, y0), (x1, y1) = pts[i0][:2], pts[i1][:2]
    return math.atan2(y1 - y0, x1 - x0)


def _r5_extend_left(route, entry_yaw, *, final_map=False):
    """route: [(x, y), ...] measured centre -> (extended route, curvature used, added length)."""
    pts = [tuple(p[:2]) for p in route]
    if len(pts) < 3:
        return route, None, 0.0
    # arc length along the route
    acc = [0.0]
    for a, b in zip(pts, pts[1:]):
        acc.append(acc[-1] + math.dist(a, b))
    total = acc[-1]
    if total < 0.05:
        return route, None, 0.0
    end_start = max(0, len(pts) - 3)
    end_h = _r5_heading(pts, end_start, len(pts) - 1)
    # measured curvature: heading change over the last 0.25 m of the measured centre
    j = next((i for i in range(len(pts) - 1, -1, -1) if total - acc[i] >= 0.25), 0)
    start_end = min(j + 2, len(pts) - 1)
    start_h = _r5_heading(pts, j, start_end)
    span = max(0.05, total - acc[j])
    k = _wrap(end_h - start_h) / span
    if final_map:
        # A chord measures the tangent at its midpoint on a circular arc.
        # Using endpoint separation for these two headings widens the fitted
        # radius and the last chord points behind the real endpoint tangent.
        end_lag = (total - acc[end_start]) / 2
        midpoint_span = total - end_lag - (acc[j] + acc[start_end]) / 2
        if midpoint_span >= 0.05:
            k = _wrap(end_h - start_h) / midpoint_span
            if k >= 1.0 / R5_MAX_R:
                end_h = _wrap(end_h + min(k, 1.0 / R5_MIN_R) * end_lag)
    turned = _wrap(end_h - entry_yaw)
    if k < 1.0 / R5_MAX_R:  # too little bend measured yet: use the whole bend from the entry heading
        k = max(k, turned / max(total, 0.05))
    k = min(max(k, 1.0 / R5_MAX_R), 1.0 / R5_MIN_R)
    target = entry_yaw + math.pi / 2
    left = _wrap(target - end_h)
    out = list(pts)
    x, y = pts[-1]
    h = end_h
    added = 0.0
    if left > math.radians(2):
        ds = 0.02
        n = int(math.ceil(left / (k * ds)))
        for _ in range(n):
            dh = min(k * ds, _wrap(target - h))
            h += dh
            step = dh / k if final_map else ds
            x += step * math.cos(h - dh / 2)
            y += step * math.sin(h - dh / 2)
            out.append((x, y))
            added += step
        h = target
    straight_steps = int(R5_EXIT_STRAIGHT / 0.02)
    for i in range(1, straight_steps + 1):
        out.append((x + 0.02 * i * math.cos(h), y + 0.02 * i * math.sin(h)))
    added += straight_steps * 0.02 if final_map else R5_EXIT_STRAIGHT
    return out, k, added

LEFT3 = os.environ.get('AMODE_G3_LEFT3', '1') == '1'  # c2.27v
_LEFT3_HIST = deque(maxlen=6)
BLIND = os.environ.get('AMODE_G3_BLINDPATH', '1') == '1'  # c2.27x (c2.27z5 rename)
_LEFT_RELAX = [False]


def _left2_fit(inner, tangents, entry_yaw, half_width):
    """c2.27x: two current inner marks. Circle tangent to the first mark's dash
    direction through the second mark; the second dash direction must agree."""
    from left_paint import LeftPaint, _angle
    (x0, y0), (x1, y1) = [(float(x), float(y)) for x, y in inner]
    u, v = tangents[0]
    n = math.hypot(u, v)
    if n < .5:
        return None
    u, v = u/n, v/n
    if u*math.cos(entry_yaw) + v*math.sin(entry_yaw) < 0:
        u, v = -u, -v
    nx, ny = -v, u  # left normal
    dx, dy = x1-x0, y1-y0
    den = 2*(nx*dx + ny*dy)
    if den <= 1e-4 or not .03 <= math.hypot(dx, dy) <= .175:
        return None
    inner_r = (dx*dx + dy*dy)/den
    radius = inner_r + half_width
    if not .20 <= radius <= .32:
        return None
    center = (x0 + inner_r*nx, y0 + inner_r*ny)
    a0 = _angle(math.atan2(x0-center[0], center[1]-y0) - entry_yaw)
    a1 = _angle(math.atan2(x1-center[0], center[1]-y1) - entry_yaw)
    if not (a0 >= math.radians(-18) and a1 <= math.radians(100) and 0 < a1-a0 <= math.radians(54)):
        return None
    u1, v1 = tangents[1]
    if abs(_angle(math.atan2(v1, u1) - entry_yaw - a1)) > math.radians(25) and \
       abs(_angle(math.atan2(-v1, -u1) - entry_yaw - a1)) > math.radians(25):
        return None
    am = (a0+a1)/2
    mid = (center[0] + inner_r*math.sin(entry_yaw+am), center[1] - inner_r*math.cos(entry_yaw+am))
    fit = LeftPaint(center, radius, entry_yaw+a0, entry_yaw+a1, 0., entry_yaw, (0, 1, 2))
    return fit, [(x0, y0), mid, (x1, y1)]


def _left3_geometry(inner, tangents, entry_yaw, half_width):
    """Geometry alone. A three-mark circle still needs independent frames."""
    from left_paint import LeftPaint, _circle, _angle
    pts = [(float(x), float(y)) for x, y in inner]
    gaps = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    if any(not .030 <= d <= .175 for d in gaps):
        return None, 'mark spacing outside 30-175 mm'
    if math.dist(pts[0], pts[-1]) < .09:
        return None, 'chord below 90 mm'
    fit = _circle(pts)
    if fit is None:
        return None, 'degenerate circle'
    center, inner_r = fit
    radius = inner_r + half_width
    if not .20 <= radius <= .32:
        return None, 'radius outside 200-320 mm'
    angles = [_angle(math.atan2(x-center[0], center[1]-y) - entry_yaw) for x, y in pts]
    if (angles[0] < math.radians(-18) or angles[-1] > math.radians(100)
            or angles[-1]-angles[0] < math.radians(15)
            or any(not 0 < b-a <= math.radians(54) for a, b in zip(angles, angles[1:]))):
        return None, 'invalid left sweep or order'
    for (u, v), a in zip(tangents, angles):
        if abs(_angle(math.atan2(v, u) - entry_yaw - a)) > math.radians(18):
            return None, 'tangent differs by more than 18 degrees'
    return LeftPaint(center, radius, entry_yaw+angles[0], entry_yaw+angles[-1],
                     0., entry_yaw, (0, 1, 2)), 'valid geometry'


def _left3_fit(inner, tangents, entry_yaw, half_width, history=None):
    """c2.27v: exactly three current inner marks. Accept only a circle that the
    same camera rows repeat over three fresh frames (this run, <=1 s)."""
    fit, _ = _left3_geometry(inner, tangents, entry_yaw, half_width)
    if fit is None:
        return None
    center, radius = fit.center, fit.radius
    if history is None:
        history = _LEFT3_HIST
    now = time.monotonic()
    history.append((now, entry_yaw, center, radius))
    same = [h for h in history if now-h[0] <= 1.0 and abs(h[1]-entry_yaw) < 1e-6
            and math.dist(h[2], center) <= .02 and abs(h[3]-radius) <= .02]
    if len(same) < (1 if (BLIND and _LEFT_RELAX[0]) else 3):
        return None
    return fit


def _measured_left_route(pose, entry_yaw, guide, prior, half_width, west=None, history=None):
    """Fit only the current confirmed inner row, before any centre interpolation.

    Return the validated join and its separate finite prediction. An old support
    knot must never become an endpoint of the measured bend.
    """
    inner = guide.get('inner_odom') or ()
    tangents = guide.get('tangents_odom') or ()
    if len(inner) != guide.get('n_inner') or len(tangents) != len(inner):
        return None, 'incomplete current inner row'
    fit = fit_left_paint(inner, entry_yaw, half_width, tangents_odom=tangents)
    if fit is None and BLIND and _LEFT_RELAX[0] and len(inner) == 2:
        got = _left2_fit(inner, tangents, entry_yaw, half_width)
        if got is None:
            return None, 'c2.27x: 2 inner marks do not form a left arc'
        fit, inner = got
        _log(f'c2.27x left: 2 inner marks + dash direction, r={fit.radius:.3f} m')
    short_west = False
    if fit is None and LEFT3 and len(inner) == 3:
        fit = _left3_fit(inner, tangents, entry_yaw, half_width, history)
        if west is not None and prior is None and (
                fit is None or fit.start_yaw < entry_yaw-math.radians(4)
                or fit.end_yaw > entry_yaw+math.pi/2):
            fit, detail = west.observe(guide, entry_yaw, half_width, pose)
            if fit is None:
                return None, 'z18 west3: '+detail
            short_west = True
        elif fit is None:
            return None, 'c2.27v: 3 inner marks, waiting for 3 matching frames'
        else:
            _log(f'c2.27v left: 3 inner marks repeated over 3 frames, r={fit.radius:.3f} m')
    if fit is None:
        return None, 'waiting for a stable bend from current inner marks'
    return _left_route_from_fit(pose, entry_yaw, inner, fit, prior, half_width, short_west)


def _left_route_from_fit(pose, entry_yaw, inner, fit, prior, half_width, short_west=False):
    """Use the same forward knots, entry join and finite tail for every proposal."""
    target = entry_yaw + math.pi/2
    knots = []
    for i in fit.indices:
        x, y = inner[i]
        yaw = entry_yaw + _wrap(math.atan2(x-fit.center[0], fit.center[1]-y)-entry_yaw)
        # Do not route backwards to a point on the approach straight.
        if entry_yaw - math.radians(4) <= yaw <= target:
            knots.append((*fit.point(yaw), yaw))
    if short_west and len(knots) == 2:
        # One mark straddles the entry or exit. Keep both forward observations
        # and interpolate only inside their measured arc, never behind entry.
        mid = (knots[0][2]+knots[1][2])/2
        knots.insert(1, (*fit.point(mid), mid))
    if len(knots) < 3:
        if short_west:
            return None, f'z18 west3: only {len(knots)} forward marks'
        return None, 'insufficient inner marks on the forward bend'
    measured, why = guide_route(pose, knots, prior, half_width)
    if measured is None:
        return None, ('z18 west3: '+why if short_west else why)
    end_yaw = knots[-1][2]
    if (math.dist(measured[-1], knots[-1][:2]) > .001
            or abs(_wrap(_r5_heading(measured, -2, -1)-end_yaw)) > math.radians(12)):
        return None, 'inner curve not continuous at last mark'
    # Finish at the actual tangent, even for an arc shorter than a sample.
    arc = (target-end_yaw)*fit.radius
    n = math.ceil(arc / .01)
    path = list(measured)
    path.extend(fit.point(end_yaw+(target-end_yaw)*i/n) for i in range(1, n+1))
    x, y = fit.exit_xy
    steps = int(R5_EXIT_STRAIGHT / .02)
    path.extend((x+.02*i*math.cos(target), y+.02*i*math.sin(target))
                for i in range(1, steps+1))
    reason = 'z18 west3: accepted current inner arc' if short_west else 'accepted current inner arc'
    return (measured, path, fit, arc+.02*steps, end_yaw), reason


class _LeftCrossing:
    """One V2L crossing. Fresh paint updates geometry; odometry never creates it."""
    def __init__(self, odom, guard):
        from left_final_map import LeftRadiusEvidence

        self.radius_evidence = LeftRadiusEvidence()
        self.north_left = None
        self.north_history = deque(maxlen=6)
        self.guard = guard
        self.entry = tuple(odom)
        self.last_xy = tuple(odom[:2])
        self.blind = 0.
        self.have_route = False
        _LEFT_RELAX[0] = False
        self.last_inner = self.inner_seen = None
        self.inner_accept_time = self.exit_accept_time = -math.inf
        self.inner_reason = 'waiting for measured inner boundary'
        self.exit_reason = 'waiting for connected exit lane'
        self.n_inner = self.n_outer = 0
        self.exit_gate = self.exit_last = self.exit_pending = None
        self.last_exit_frame = self.last_exit_result = None
        self.exit_count = 0
        self.pending_time = -math.inf
        self.support_meta = {}
        self.exit_diag = {}
        self.mode = 'r4_wait'
        self.odom_fault = False
        self.reacq = Reacquire()
        self.wait_at_entry = None
        self.blind_limit = LEFT_BLIND_M  # r5: grows to cover the predicted part of the route
        self.r5_k = None
        self.r5_added = 0.0
        self.r6_s0 = 0.0       # robot station on the route when it was measured
        self.r6_cmd = 0.0      # distance commanded since then (blind: no odometry steering)
        self.r6_frames = 0
        self.r6_token = None
        self.r6_reason = 'outlet lane not seen'
        self.r6_last = {}

    def lock(self, why):
        if self.reacq.active:self.reacq.abort(why)
        self.mode = 'r4_locked'
        return _LEFT_STOP.lock(why,blind_m=round(self.blind,3),blind_limit_m=round(self.blind_limit,3),
                               last_inner_seq=self.last_inner,guide_reason=self.inner_reason,
                               exit_reason=self.exit_reason,measured_support=self.support_meta,
                               reacquire=self.reacq.info(),**self.guard.info())

    def terminal_before_update(self):
        # leave() is evaluated BEFORE drive() by LaneKeeper. Test both paths
        # before accepting new exit/inner data or clearing a spent blind budget.
        if _LEFT_STOP.locked:
            return True
        if self.odom_fault:
            return self.lock('odometry discontinuity')
        if self.have_route and self.blind>=self.blind_limit:
            return self.lock('unobserved travel limit')
        return False

    def remember_move(self, pose):
        if not all(math.isfinite(v) for v in pose):
            self.odom_fault = True
            return
        step = math.dist(pose[:2], self.last_xy)
        if step > .18:  # unsafe odometry discontinuity between controller ticks
            self.odom_fault = True
        if step >= .003:
            self.blind += step
            self.last_xy = tuple(pose[:2])

    def approve(self, junction, s, pts, polyline):
        junction.path, junction.line = pts, polyline(pts)
        junction.at = junction.line.project(s.odom[:2])[0]
        self.have_route = True
        self.blind = 0.
        self.last_xy = tuple(s.odom[:2])
        rest = junction.line.length - junction.at
        self.blind_limit = min(R5_BLIND_CAP, max(LEFT_BLIND_M, rest + 0.10))
        self.r6_s0, self.r6_cmd = junction.at, 0.0

    def consider_exit(self, j, s, selected_lane, polyline):
        self.remember_move(s.odom)
        if self.terminal_before_update() or self.reacq.active:
            return False
        # Do not allow a late replacement outlet to reset a lost committed exit.
        if self.exit_gate is not None and s.t-self.exit_accept_time>.40:
            return False
        if not self.guard.update(s.odom[2], s.t) or self.odom_fault or self.guard.bad_since is not None:
            return False
        if not self.have_route:
            return False
        if self.exit_gate is None and self._r6_outlet(s, selected_lane):
            return True
        if self.exit_gate is None and j.line is not None:
            at_, _ = j.line.project(s.odom[:2])
            rest_ = min(j.line.length - at_, j.line.length - (self.r6_s0 + self.r6_cmd))
            if (rest_ <= 0.12 and self.guard.progress >= math.radians(65)
                    and abs(_wrap(s.odom[2] - (self.entry[2] + math.pi / 2))) <= math.radians(22)):
                _log(f'r5 handover at the end of the predicted turn: turned '
                     f'{math.degrees(self.guard.progress):.0f} deg, lane keeping from here')
                return True
        # Only transfer control to the lane the team's selector would actually
        # use. 'edge' alone can be the border of a block/island at this site.
        lane = s.lane
        lage = s.t-s.lane_t
        self.exit_diag = dict(v6_lane_age_s=round(lage,3) if math.isfinite(lage) else None,
                              v6_lane_points=len(lane) if lane is not None else 0,
                              v6_observed_sides=getattr(lane,'observed_sides',0),
                              v6_frame_ns=getattr(lane,'frame_ns',None),
                              v6_selected=lane is not None and selected_lane is lane)
        if lane is None or selected_lane is not lane or not 0 <= s.t-s.lane_t <= .40:
            self.exit_reason = 'waiting for fresh selected V6 lane'
            self.exit_pending, self.exit_count = None, 0
            self.last_exit_result = None
            return False
        token = getattr(lane, 'frame_ns', 0)
        if not token or getattr(lane, 'observed_sides', 0) < 1:
            self.exit_reason = 'no stamped V6 boundary support'
            self.exit_pending, self.exit_count = None, 0
            self.last_exit_result = None
            return False
        capture_age=s.t-token*1e-9
        if not -.05<=capture_age<=.40:
            self.exit_pending,self.exit_count,self.last_exit_result=None,0,None
            self.exit_reason='outlet camera stamp expired'
            return False
        if token != self.last_exit_frame:
            increasing = self.last_exit_frame is None or token > self.last_exit_frame
            self.last_exit_frame = token
            prop, why = exit_proposal(s.odom, self.entry[2], self.guard.progress,
                                      lane, j.path, HALF_W)
            self.exit_reason = why
            if not increasing or prop is None:
                self.exit_pending, self.exit_count = None, 0
                self.last_exit_result = None
                return False
            if self.exit_gate is not None and not same_exit(self.exit_last, prop, HALF_W):
                self.exit_reason = 'outlet moved from committed lane'
                self.last_exit_result = self.exit_pending = None
                self.exit_count = 0
                return False
            agrees = (self.exit_pending is not None and 0 <= s.t-self.pending_time <= .45
                      and same_exit(self.exit_pending, prop, HALF_W))
            self.exit_count = self.exit_count+1 if agrees else 1
            self.exit_pending, self.pending_time = prop, s.t
            # With one available boundary, require an additional fresh frame.
            need = 2 if lane.observed_sides >= 2 else 3
            if self.exit_count < need:
                self.exit_reason = 'confirming observed outlet'
                self.last_exit_result = None
                return False
            if self.exit_gate is None:
                self.exit_gate = prop  # fixed surveyed strip to reach, not a moving gate
            self.exit_last = self.last_exit_result = prop
            self.approve(j, s, prop['route'], polyline)
            self.mode, self.exit_accept_time = 'r4_exit_join', s.t
        # Never release just for elapsed time, path end, or a stale passed gate.
        return bool(self.exit_gate is not None and self.last_exit_result is not None
                    and 0 <= s.t-self.exit_accept_time <= .40
                    and aligned_exit(s.odom, self.exit_gate, HALF_W)
                    and abs(_wrap(self.exit_last['heading'] - s.odom[2])) <= math.radians(18))

    def _r6_outlet(self, s, selected_lane):
        """The outlet lane the team's selector picked, seen fresh: lane keeping takes over.

        Measured in the robot frame from the camera lane (no route agreement needed):
        the lane runs within R6_LANE_DEG of the robot and of entry + 90 deg, and its
        centre is within ~one half lane of the robot. R6_FRAMES new frames in a row."""
        lane = s.lane
        if (lane is None or selected_lane is not lane or not 0 <= s.t - s.lane_t <= .40
                or getattr(lane, 'observed_sides', 0) < 1):
            self.r6_frames, self.r6_reason = 0, 'no fresh selected lane'
            return False
        token = getattr(lane, 'frame_ns', 0)
        if not token or token == self.r6_token:
            return False
        self.r6_token = token
        x, y, th = s.odom
        c, sn = math.cos(th), math.sin(th)
        rel = []
        for q in lane:
            dx, dy = q[0] - x, q[1] - y
            rel.append((c * dx + sn * dy, -sn * dx + c * dy))
        ahead = [p for p in rel if 0.03 <= p[0] <= 0.55]
        if len(ahead) < 4:
            self.r6_frames, self.r6_reason = 0, 'outlet lane too short ahead'
            return False
        xs = np.array([p[0] for p in ahead]); ys = np.array([p[1] for p in ahead])
        if xs.max() - xs.min() < 0.10:
            self.r6_frames, self.r6_reason = 0, 'outlet lane too short ahead'
            return False
        b, a = np.polyfit(xs, ys, 1)
        rel_h = math.atan(b)
        out_err = _wrap(th + rel_h - (self.entry[2] + math.pi / 2))
        lat = float(a)
        prog = self.guard.progress
        self.r6_last = dict(r6_lane_deg=round(math.degrees(rel_h), 1),
                            r6_outlet_err_deg=round(math.degrees(out_err), 1),
                            r6_centre_cm=round(lat * 100, 1), r6_frames=self.r6_frames)
        if prog < R6_MIN_TURN:
            why = 'turned too little for the outlet'
        elif abs(rel_h) > R6_LANE_DEG:
            why = 'lane not ahead of the robot yet'
        elif abs(out_err) > R6_LANE_DEG:
            why = 'lane is not the left outlet'
        elif abs(lat) > 1.1 * HALF_W:
            why = 'lane centre too far to the side'
        else:
            why = None
        if why:
            self.r6_frames, self.r6_reason = 0, why
            return False
        self.r6_frames += 1
        self.r6_reason = 'confirming outlet lane'
        if self.r6_frames < R6_FRAMES:
            return False
        _log(f'r6 outlet lane takeover: turned {math.degrees(prog):.0f} deg, lane '
             f'{math.degrees(rel_h):+.0f} deg from the robot, centre {lat * 100:+.1f} cm, '
             f'{self.r6_frames} frames -> lane keeping (centre, stop line)')
        return True

    def _r6_k(self, line, s):
        a = line.at(max(0.0, s - 0.03))
        b = line.at(min(line.length, s + 0.03))
        span = max(0.01, min(line.length, s + 0.03) - max(0.0, s - 0.03))
        return _wrap(b[2] - a[2]) / span

    def drive(self, j, s, lim, v_now, dt, held, packet, base_drive, polyline):
        def info():
            return dict(guide_mode=self.mode, guide_reason=self.inner_reason,
                        inner_seen_seq=self.inner_seen, guide_seq=self.last_inner,
                        dash_inner=self.n_inner, dash_outer=self.n_outer,
                        blind_m=round(self.blind, 3), blind_limit_m=round(self.blind_limit, 3),
                        r5_pred_r=round(1/self.r5_k, 3) if self.r5_k else None, r5_added_m=round(self.r5_added, 3),
                        r6_half_w=round(HALF_W, 4), r6_cmd_m=round(self.r6_cmd, 3), r6_reason=self.r6_reason,
                        **self.r6_last,
                        measured_support=self.support_meta, reacquire=self.reacq.info(), **self.exit_diag,
                        exit_reason=self.exit_reason, exit_frames=self.exit_count,
                        exit_join=self.exit_gate is not None,
                        exit_point_odom=self.exit_last['point'] if self.exit_last else None,
                        exit_heading_rad=self.exit_last['heading'] if self.exit_last else None,
                        **self.guard.info())
        def halt(state, reason):
            return 0.,0.,0.,state,dict(src='guide_hold', why=reason, **info())
        def terminal(reason):
            self.lock(reason)
            return 0.,0.,0.,'turn_locked',_LEFT_STOP.status()
        self.remember_move(s.odom)
        if self.terminal_before_update():
            return terminal(_LEFT_STOP.reason)
        if not self.guard.update(s.odom[2],s.t) or self.odom_fault:
            return terminal(self.guard.fault or 'odometry discontinuity')
        if held:
            if self.reacq.active:
                return terminal('operator hold during visual alignment')
            return halt('hold','controller hold')
        now = time.monotonic()
        obs_ok = bool(packet and 0 <= now-packet[0] <= STEER_S and
                      0 <= time.time_ns()-packet[1]['frame_time_ns'] <= int(STEER_S*1e9))
        m = packet[1] if obs_ok else {}
        goal = getattr(self, 'final_map_left_goal_id', None)
        if goal and m.get('left_goal_id') != goal:
            m, obs_ok = {}, False
        g = m.get('left_inner')
        seq = m.get('seq')
        # A camera-based, no-forward reframe may start only immediately after
        # real, accepted paint was seen near the frame edge. A stale or blocked
        # scan/guard, stale odometry/camera or an already spent budget cannot start it.
        tight_obs=(obs_ok and now-packet[0]<=.30 and
                   0<=time.time_ns()-m.get('frame_time_ns',0)<=300_000_000)
        eligible=False  # r5: no in-place reframing; the measured curve is predicted instead
        safe=(tight_obs and _LEFT_STOP.pivot_ready(now) and
              not self.odom_fault and self.guard.bad_since is None and not self.guard.fault)
        mode,omega,why=self.reacq.step(s.t,s.odom,self.entry[2],j.path,HALF_W,
                                       m if tight_obs else {},last_seq=self.last_inner,
                                       eligible=eligible,safe=safe,actual_speed=_LEFT_STOP.odom_speed)
        if mode=='failed':
            return terminal(why)
        if mode=='turn':
            self.mode='r4_reacquire'
            return 0.,omega,0.,'reacquire',dict(src='reacquire',why=why,**info())
        if self.exit_gate is None or s.t-self.exit_accept_time > .40:
            if seq is not None and seq != self.inner_seen:
                self.inner_seen = seq
                self.inner_reason = m.get('inner_reason', 'no fresh inner observation')
                if g and (len(g.get('points_odom') or ()) != g.get('n_inner')
                          or len(g.get('tangents_odom') or ()) != g.get('n_inner')):
                    g = None
                    self.inner_reason = 'incomplete inner camera samples'
                if g:
                    samples = [(p[0],p[1],math.atan2(t[1],t[0]))
                               for p,t in zip(g['points_odom'],g['tangents_odom'],strict=True)]
                    previous = j.path if self.have_route else None
                    pts = None
                    final_map = getattr(self, 'final_map_left', False)
                    ext = g.get('measured_support') or {}
                    used = False
                    rechecked = False
                    if final_map:
                        solution, reason = None, 'mismatched inner camera frame'
                        if (seq == g.get('seq') and m['frame_time_ns'] == g.get('frame_time_ns')
                                and m.get('inner_reason') == 'observed inner boundary'):
                            west = getattr(self, 'west_entry', None)
                            retry = (west is not None and not self.have_route and tight_obs
                                     and self.wait_at_entry is not None and s.t-self.wait_at_entry >= .45)
                            solution, reason = _measured_left_route(
                                s.odom, self.entry[2], g, previous, HALF_W, west if retry else None,
                                self.north_history if self.north_left else None)
                            north = self.north_left
                            if (north and not self.have_route and solution is None and len(samples) == 3
                                    and tight_obs and self.guard.bad_since is None and not self.reacq.active
                                    and _LEFT_STOP.odom_speed <= .013 and j.passed and goal == north.stage
                                    and j.config.gate == 'signal' and j.config.head == 'TL-N'
                                    and 0 <= s.t-s.heads_t <= .40 and s.heads.get('TL-N') == 'GREEN'):
                                solution, reason = north.proposal(
                                    m,s.odom,self.entry[2],j.lines.line,j.config.gap_m+lim.half_length,HALF_W)
                                rechecked = solution is not None
                                if rechecked:
                                    reason = 'north: fresh row confirmed on green'
                                elif not north.ready:
                                    reason = 'north: '+str(north.info.get('reason') or reason)
                        if solution:
                            pts, pts_ext, fit, added, end_yaw = solution
                            # The two-mark fitter inserts a midpoint for interpolation only.
                            # It is not an extra observed sample or radius confirmation.
                            indices = ((0, 1) if len(samples) == 2 and
                                       os.environ.get('AMODE_G3_Z18', '1') == '1' else fit.indices)
                            samples = [samples[i] for i in indices]
                            k_used = 1/fit.radius
                            if not self.radius_evidence.accepts(
                                    1/self.r5_k if self.r5_k else None, fit.radius, pts[-1],
                                    end_yaw, samples, seq, m['frame_time_ns']):
                                reason = (f'confirming wider left radius {fit.radius:.3f} m '
                                          f'({self.radius_evidence.count}/3)')
                                pts = None
                    else:
                        if ext and ext.get('live') == len(samples):
                            pts, reason = guide_route(s.odom, ext['knots'], previous, HALF_W)
                            used = pts is not None
                        if not used:
                            pts, reason = guide_route(s.odom, samples, previous, HALF_W)
                        if pts is not None:
                            pts_ext, k_used, added = _r5_extend_left(pts, self.entry[2])
                    self.inner_reason = reason
                    if pts is not None:
                        self.support_meta = dict(live=len(samples), before=ext['before'] if used else 0,
                                                 after=ext['after'] if used else 0,
                                                 age_s=ext['memory_age_s'] if used else None,
                                                 observation_seq=seq)
                        if final_map:
                            self.support_meta.update(method='live_inner_arc', used_indices=indices,
                                                     measured_end_m=polyline(pts).length,
                                                     inner_odom=[g['inner_odom'][i] for i in indices],
                                                     rms_mm=round(1000*fit.rms, 2),
                                                     exit_xy_odom=fit.exit_xy)
                            if rechecked:
                                self.support_meta.update(source='z26_north_rechecked',
                                    capture_ns=north.ready.capture,
                                    reference_ns=north.ready.reference_ns,
                                    matched_frames=len(north.matches))
                        if k_used is not None:
                            if self.r5_k is None:
                                _log(f'r5 left: measured centre {len(pts)} pts, predicted on r '
                                     f'{1/k_used:.3f} m (+{added:.2f} m to the outlet)')
                            self.r5_k, self.r5_added = k_used, added
                            pts = pts_ext
                        self.approve(j,s,pts,polyline)
                        self.last_inner, self.inner_accept_time = seq,s.t
                        self.n_inner,self.n_outer = len(samples),g['n_outer']
                        self.mode = 'r4_inner'
                        if self.exit_gate is not None:
                            self.exit_gate = self.exit_last = self.last_exit_result = self.exit_pending = None
                            self.exit_count = 0
            if not obs_ok:
                self.inner_reason = 'no fresh camera packet'
        if mode=='recovered' and (not g or self.last_inner!=seq):
            return terminal('reframed paint did not yield a continuous centre path')
        if mode=='recovered':
            # A single control tick at zero yaw/translation after a verified recovery.
            return 0.,0.,0.,'reacquire',dict(src='reacquire',why='fresh centre confirmed',**info())
        memory = getattr(self,'z19_memory',None)
        if (not self.have_route and memory is not None and self.wait_at_entry is not None
                and .45 <= s.t-self.wait_at_entry < 5.95 and tight_obs
                and self.guard.bad_since is None and abs(self.guard.progress) < math.radians(3)
                and _LEFT_STOP.odom_speed <= .018 and not self.reacq.active
                and self.inner_reason in ('no left bend rooted at approach',
                     'fewer than two oriented dash marks','no tangent-consistent chain',
                     'one associated mark; waiting for a second distinct mark',
                     'no chain continuous with prior')):
            if memory.recover(self,j,s,m,HALF_W,polyline,R5_EXIT_STRAIGHT):
                _log('z19 west: approach curve matched to current paint')
            else:
                self.inner_reason = 'z19 west: '+memory.why
        memory = getattr(self,'z20_memory',None)
        if (not self.have_route and memory is not None and self.wait_at_entry is not None
                and .65 <= s.t-self.wait_at_entry < 5.95 and tight_obs
                and self.guard.bad_since is None and abs(self.guard.progress) < math.radians(3)
                and _LEFT_STOP.odom_speed <= .018 and not self.reacq.active
                and (self.inner_reason in ('no left bend rooted at approach',
                     'fewer than two oriented dash marks','no tangent-consistent chain',
                     'one associated mark; waiting for a second distinct mark',
                     'no chain continuous with prior')
                     or str(self.inner_reason).startswith(('z19 west:', 'z20 west:', 'z18 west3:',
                         'c2.27x:', 'c2.27v:', 'waiting for a stable bend from current inner marks',
                         'insufficient inner marks on the forward bend')))):
            if memory.recover(self,j,s,m,HALF_W,polyline,R5_EXIT_STRAIGHT):
                _log('z20 west: approach row confirmed in two current images')
            else:
                self.inner_reason = 'z20 west: '+memory.why
        if not self.have_route:
            if self.wait_at_entry is None:self.wait_at_entry=s.t
            _LEFT_RELAX[0] = BLIND and s.t-self.wait_at_entry > 2.0
            if s.t-self.wait_at_entry>(6.0 if BLIND else 3.0 if LEFT3 else 1.2):return terminal('no confirmed entry guide')
            return halt('no_guide',self.inner_reason)
        _LEFT_RELAX[0] = False  # c2.27x: relaxed fits only while waiting at the line
        if self.exit_gate is not None and s.t-self.exit_accept_time>.40:
            return terminal('fresh exit lane lost')
        if self.exit_gate is not None and self.last_exit_result is None:
            return halt('exit_verify','waiting for matching outlet image')
        if self.blind >= self.blind_limit:
            return terminal('unobserved travel limit')
        at,off = j.line.project(s.odom[:2])
        fresh_now = ((self.exit_gate is None and g is not None and self.last_inner == seq
                      and 0 <= s.t-self.inner_accept_time <= STEER_S) or
                     (self.exit_gate is not None and self.last_exit_result is not None and
                      0 <= s.t-self.exit_accept_time <= .40))
        fitted_arc = self.support_meta.get('method') == 'live_inner_arc'
        band = HALF_W if fresh_now or fitted_arc else 1.5*HALF_W
        if abs(off)>band or abs(_wrap(j.line.at(at)[2]-s.odom[2]))>math.radians(50):
            return terminal('outside measured route')
        # The original controller extrapolates geometry at the end of a polyline.
        # Stop explicitly *before* this measurement ends; never continue on that tangent.
        remaining = j.line.length-at
        if self.exit_gate is None and fitted_arc:
            extra = .08
            if (os.environ.get('AMODE_G3_LEFT_TAIL', '1') == '1'
                    and self.guard.progress >= math.radians(55)):
                extra = .25  # c2.27: finish this run's measured left arc while looking for the outlet
            end = self.support_meta['measured_end_m'] + extra
            remaining = min(remaining, end-max(at, self.r6_s0+self.r6_cmd))
            if remaining <= .025:
                return terminal('left camera support ended before observed outlet')
        if self.exit_gate is not None:
            # Require handoff on the surveyed exit strip. Never use an endless
            # succession of lane observations to drive past a missed handoff.
            h = self.exit_gate['heading']
            ex,ey = self.exit_gate['end']
            to_end = (ex-s.odom[0])*math.cos(h)+(ey-s.odom[1])*math.sin(h)
            remaining = min(remaining, max(0.,to_end))
            if remaining <= .025:
                return terminal('outlet strip ended without aligned handoff')
        if remaining <= .025 and (fresh_now or self.exit_gate is not None):
            return terminal('end of observed centre')
        fresh_inner = (self.exit_gate is None and g is not None and
                       self.last_inner == seq and 0 <= s.t-self.inner_accept_time <= STEER_S)
        fresh_exit = (self.exit_gate is not None and self.last_exit_result is not None and
                      0 <= s.t-self.exit_accept_time <= .40)
        src = 'exit_join' if fresh_exit else ('guide' if fresh_inner else 'guide_predict')
        self.mode = ('r4_exit_join' if fresh_exit else 'r4_inner' if fresh_inner
                     else 'r4_exit_hold_path' if self.exit_gate is not None else 'r4_inner_hold_path')
        # Retain the team's future-curvature and steering corrections. Apply a
        # common factor to speed and yaw rate to preserve the computed curvature.
        v,w,vr,st,details = base_drive(j,s,lim,v_now,dt,held)
        if src=='guide_predict' and self.exit_gate is None and fitted_arc:
            # Keep the team's heading/lateral feedback on the camera curve.
            # The measured and commanded distances are both independent stops.
            remaining = min(remaining, j.line.length - self.r6_s0 - self.r6_cmd)
            if remaining <= .025:
                return terminal('end of predicted centre without the outlet lane')
            details.update(steer='camera_arc_feedback', remaining_predicted_m=round(remaining, 3))
        elif src=='guide_predict' and self.exit_gate is None:
            # r6: no paint in view. Drive the last camera-measured centre shape (its own
            # curvature, then the predicted continuation) by commanded distance, like the
            # T1 curve: w = v * k(s). Odometry does not correct the steering here.
            s_cmd = self.r6_s0 + self.r6_cmd
            rem = j.line.length - s_cmd
            if rem <= .025:
                return terminal('end of predicted centre without the outlet lane')
            cap = min(j.config.speed*R6_PREDICT_SHARE, math.sqrt(2*lim.brake*max(0.,rem-.025)),
                      math.sqrt(2*lim.brake*max(0.,self.blind_limit-self.blind)))
            vv = min(vr, cap)
            k = self._r6_k(j.line, s_cmd + R6_LEAD_M)
            ww = vv*k
            if abs(ww) > lim.yaw_rate:
                ww = math.copysign(lim.yaw_rate, ww)
                vv = min(vv, lim.yaw_rate/(abs(k)+1e-6))
            self.r6_cmd += vv*max(0., dt)
            details.update(src=src, steer='r6_measured_shape', r6_k=round(k, 3),
                           remaining_predicted_m=round(rem, 3), **info())
            return vv, ww, vv, st, details
        cap = min(j.config.speed,(j.config.speed*R6_PREDICT_SHARE if src=='guide_predict' else j.config.speed),
                  math.sqrt(2*lim.brake*max(0.,remaining-.025)))
        if src=='guide_predict':
            cap=min(cap,math.sqrt(2*lim.brake*max(0.,self.blind_limit-self.blind)))
        if v > cap:
            w *= cap/v
            v = cap
        self.r6_cmd += max(0., v)*max(0., dt)  # commanded travel since the last measurement
        details.update(src=src,remaining_observed_m=round(remaining,3),**info())
        return v,w,min(vr,cap),st,details


def _left_approach_room(approach, packet, pose):
    """Use the first measured centre as a braking reference, never a go signal."""
    px, py, yaw = pose
    cs, sn = math.cos(yaw), math.sin(yaw)
    if packet and 0 <= time.monotonic() - packet[0] <= STEER_S:
        data = packet[1]
        if approach.get('left_goal') and data.get('left_goal_id') != approach['left_goal']:
            return 0. if approach.get('waiting_for_line') else None
        guide = data.get('left_inner') or {}
        points = guide.get('points_odom')
        age_ns = time.time_ns() - data.get('frame_time_ns', 0)
        if points and 0 <= age_ns <= STEER_S * 1e9:
            x, y = points[0]
            ahead = cs*(x-px) + sn*(y-py)
            lateral = -sn*(x-px) + cs*(y-py)
            if -.10 <= ahead <= ENTER_M and abs(lateral) <= HALF_W:
                approach['waiting_for_line'] = True
    return 0. if approach.get('waiting_for_line') else None


def install_brain_side() -> None:
    from amode_drive import junction as j
    from amode_drive.geometry import Polyline, apply_all, wrap

    _tag_observed_lanes()
    install_brain_interlock(_LEFT_STOP)
    orig_drive, orig_room, orig_go = j.Junction.drive, j.Junction.room, j.Junction.go
    state = {'side': None, 'failed': False}
    runs: dict[int, dict] = {}  # per Junction: guide state of the current crossing
    entering: set[int] = set()  # Junctions entering on the guides (no stop line)

    def side():
        if state['side'] is None and not state['failed']:
            try:
                state['side'] = _BrainSide()
            except Exception as e:  # noqa: BLE001
                state['failed'] = True
                _log(f'brain side off: {e!r}')
        return state['side']

    def our_guide(turn, g, odom):
        """(ahead, ok): where the guides of this turn start, and whether they start at our lane."""
        px, py, th = odom
        dx, dy = g['cx_odom'] - px, g['cy_odom'] - py
        ahead = dx * math.cos(th) + dy * math.sin(th)  # the circle touches our lane line here
        left = -dx * math.sin(th) + dy * math.cos(th)
        want = 1.0 if turn == 'left' else -1.0
        ok = left * want > 0 and abs(abs(left) - float(g['r'])) <= 0.08
        return ahead, ok

    def room(self, s, reach, lim):
        if not self.passed and self.config.turn:
            _r6_set_half('brain')
        sd = side()  # start listening while approaching the junction
        r = orig_room(self, s, reach, lim)
        entering.discard(id(self))
        approach = runs.get(id(self), {})
        if approach.get('left_approach') and not self.passed:
            # A fitted tangent can appear near while every measured point is
            # still too far to join. Keep following the lane to the real line.
            if r is not None:
                return 0. if approach.get('retry_at_line') else r
            return _left_approach_room(approach, sd.inner_packet if sd else None, s.odom)
        goal = approach.get('right_approach_goal')
        if goal and not self.passed:
            # Only LineMemory can supply a real distance and advance GateRule.
            # A surveyed corner that is now close can request a stop, never a go.
            if r is not None:
                return r
            if state.get('right_waiting_for_line') != goal and sd and sd.right_goal == goal:
                now = time.time()
                if any(g.get('right_goal') == goal and entry_survey(g, s.odom, now, HALF_W)
                       and (not g.get('z20_outlet_to') or
                            (g['cx_odom']-s.odom[0])*math.cos(g['entry_yaw'])+
                            (g['cy_odom']-s.odom[1])*math.sin(g['entry_yaw']) <= .135)
                       for g in reversed(list(sd.right_surveys))):
                    state['right_waiting_for_line'] = goal
                    _log('G3 right curb near without confirmed stop line; stopping for the line')
            # The hold survives missed frames, expired surveys and arm changes.
            return 0.0 if state.get('right_waiting_for_line') == goal else None
        if r is not None or self.passed or not self.config.turn or sd is None:
            return r  # a stop line ahead (or through the junction): the team's rule
        if s.stop is not None and s.t - s.stop_t <= 1.5:
            return r  # a stop line is in view (not confirmed yet): it decides, not the guides
        if self.config.turn == 'left':
            packet = sd.inner_packet
            if (not packet or not 0 <= time.monotonic()-packet[0] <= STEER_S or
                    not 0 <= time.time_ns()-packet[1]['frame_time_ns'] <= int(STEER_S*1e9)):
                return None
            m = packet[1]
            g = m.get('left_inner')
            if not g:
                return None
            ax, ay, a = m['pose_odom']
            lead = g.get('entry_lead_m')
            if lead is not None and math.isfinite(lead):
                x, y = ax + lead*math.cos(a), ay + lead*math.sin(a)
            else:
                # An observed near-tangent centre on our approach can also mark entry.
                x, y = g['points_odom'][0]
                tx, ty = g['tangents_odom'][0]
                if abs(_wrap(math.atan2(ty, tx)-s.odom[2])) > math.radians(35):
                    return None
            px, py, th = s.odom
            dx, dy = x-px, y-py
            if (-.10 <= dx*math.cos(th)+dy*math.sin(th) <= ENTER_M and
                    abs(-dx*math.sin(th)+dy*math.cos(th)) <= HALF_W):
                entering.add(id(self))
                return 0.0
            return None
        obs = sd.latest.get(self.config.turn)
        if not obs or time.monotonic() - obs[0] > STEER_S:
            return None
        g = obs[1]
        ahead, ok = our_guide(self.config.turn, g, s.odom)
        entry_limit = min(ENTRY_MAX_M,ENTER_M) if g.get('right_goal') else ENTER_M
        if ok and -0.10 <= ahead <= entry_limit:
            entering.add(id(self))
            return 0.0  # "at the line": the lane keeper begins the crossing now, without stopping
        return None

    def go(self, s, room_m, v, lim):
        # A guide or GateRule commitment from a previous tick is not a lamp.
        # Recheck on the very same update that calls begin().
        if self.config.gate == 'signal' and self.config.head == 'TL-N' and not self.passed:
            return bool(self.config.turn and self.lines.line is not None and
                        0. <= s.t-s.heads_t <= .40 and s.heads.get('TL-N') == 'GREEN')
        approach = runs.get(id(self), {})
        if approach.get('left_approach') and room_m > .004:
            # LaneKeeper declares the stripe stop at 4 mm. A dash recheck
            # farther upstream must not start the unsignalled 1.5 s dwell.
            gate = self.config.gate
            if gate == 'stop_and_go' or (gate == 'auto' and s.t-s.heads_t > j.STALE_S):
                self.rule.stopped_at.pop(0., None)
                return False
        if approach.get('left_approach') or approach.get('right_approach_goal'):
            return self.lines.line is not None and orig_go(self, s, room_m, v, lim)
        if id(self) in entering:
            return True
        return orig_go(self, s, room_m, v, lim)


    def begin(self, odom):
        _r6_set_half('brain, crossing')
        approach_goal = runs.get(id(self), {}).get('right_approach_goal')
        if approach_goal and state.get('right_waiting_for_line') == approach_goal:
            state.pop('right_waiting_for_line')
        # All measurements are compared in this fixed odom frame for this crossing.
        self.anchor = tuple(odom)
        pts = apply_all(self.anchor, [(-0.1, 0.0), (0.18, 0.0)])
        self.path, self.line, self.at, self.passed = pts, Polyline(pts), 0.1, True
        runs[id(self)] = dict(guard=TurnHeadingGuard(self.config.turn, odom[2]),
                              c=None, lead=None, seen=None, pending=None, count=0,
                              accepted=None, last_xy=tuple(odom[:2]), blind=0., reason='waiting',
                              entered_at_stop=id(self) not in entering)
        if self.config.turn == 'left':
            if abs(self.config.speed - R6_TURN_SPEED) > 1e-6:
                _log(f'r6b left crossing speed {self.config.speed:.3f} -> {R6_TURN_SPEED:.3f} m/s '
                     f'(predicted part x{R6_PREDICT_SHARE:.2f})')
                self.config.speed = R6_TURN_SPEED
            runs[id(self)]['r2'] = _LeftCrossing(odom, runs[id(self)]['guard'])
        elif self.config.turn == 'right':
            runs[id(self)]['right_exit'] = RightExit()
        entering.discard(id(self))

    def leave(self, s, lane):
        run = runs.get(id(self))
        if run and 'r2' in run:
            return run['r2'].consider_exit(self, s, lane, Polyline)
        if not run or run['c'] is None:
            return False
        if 'right_exit' in run:
            check, guard = run['right_exit'], run['guard']
            if not guard.update(s.odom[2], s.t) or guard.bad_since is not None:
                return check.reject(guard.fault or 'turn heading is unstable')
            if run['blind'] + math.dist(s.odom[:2], run['last_xy']) > BLIND_M:
                check.terminal = 'unobserved travel limit'
                return check.reject(check.terminal)
            if check.confirm(self, s, lane, HALF_W):
                _log(f'right exit confirmed: seq={check.sequence}, frames={check.count}, '
                     f'turned={math.degrees(guard.progress):.1f} deg')
                return True
            return False
        return run['guard'].allow_exit(self, s, lane)

    def plan(self, centre, lead, anchor):
        ax, ay, th = anchor
        cx, cy, r = centre
        sign = 1. if self.config.turn == 'left' else -1.
        dx, dy = cx-ax, cy-ay
        ahead = dx*math.cos(th)+dy*math.sin(th)
        lateral = sign*(-dx*math.sin(th)+dy*math.cos(th))
        # Keep the measured entry station fixed. A circle that departs a different
        # lane is not made reachable by attaching a new, laterally displaced straight.
        g3 = runs[id(self)].get('solid_curb')
        radius_ok = (CURB_MIN_M-.001 <= r-HALF_W <= CURB_MAX_M+.001) if g3 else (.20 <= r <= .85)
        if (abs(ahead-lead) > .75*HALF_W or abs(lateral-r) > .75*HALF_W
                or lateral <= 0 or not radius_ok):
            return None
        x0 = min(-.12, lead-.12)
        n = max(2, math.ceil((lead-x0)/.02))
        q = [(x0+(lead-x0)*i/n, 0.) for i in range(n+1)]
        # Smoothly absorb the small lateral fitting residual along the measured bend.
        # The entry tangent passes through the robot, the exit meets the measured centre.
        n = max(12, math.ceil(max(lateral,r)*math.pi/(2*.02)))
        for i in range(1,n+1):
            a = (math.pi/2)*i/n
            q.append((lead + r*math.sin(a), sign*lateral*(1-math.cos(a))))
        ex,ey=q[-1]
        q.extend((ex,ey+sign*.02*i) for i in range(1,21))
        return apply_all(anchor,q)

    def drive(self, s, lim, v_now, dt, held):
        u=runs[id(self)]
        if 'r2' in u:
            sd = side()
            return u['r2'].drive(self, s, lim, v_now, dt, held,
                                 sd.inner_packet if sd is not None else None,
                                 orig_drive, Polyline)
        guard=u['guard']
        check=u.get('right_exit')
        def halt(state, why):
            detail = check.status() if check else {}
            detail.update(u.get('curb_diagnostics', {}))
            return 0.,0.,0.,state,dict(src='guide_hold',why=why,**guard.info(),**detail)
        if check and check.terminal:
            return halt('turn_locked',check.terminal)
        if not guard.update(s.odom[2],s.t):
            return halt('wrong_way',guard.fault)
        px,py,th=s.odom
        step=math.dist((px,py),u['last_xy'])
        if step >= .006:
            u['blind']+=step
            u['last_xy']=(px,py)
        sd=side()
        obs=sd.latest.get(self.config.turn) if sd else None
        g=obs[1] if obs and time.monotonic()-obs[0] <= STEER_S else None
        g3=u.get('solid_curb')
        cached=False
        if g3:
            # Revalidate the newest image's origin even if the ROS queue only
            # just delivered it. The approach survey can seed this turn once,
            # at the regulated stop; its old image is never a fresh replan.
            if sd is None or sd.right_goal!=g3:
                return halt('no_guide','waiting for the matching V2R mission')
            now=time.time()
            if g and (g.get('right_goal')!=g3 or not 0 <= now-g['t'] <= STEER_S
                      or (u['c'] is None and not entry_survey(g,self.anchor,now,HALF_W))):
                g=None
            if u['c'] is None and u['entered_at_stop']:
                candidates=[z for z in list(sd.right_surveys) if z.get('right_goal')==g3]
                surveys=[z for z in candidates if entry_survey(z,self.anchor,now,HALF_W)]
                packet=sd.inner_packet
                camera_reason='waiting for a fresh V2R camera packet'
                if (packet and packet[1].get('right_goal')==g3
                        and 0 <= now-packet[1].get('t',0.) <= STEER_S):
                    camera_reason=packet[1].get('right_reason',camera_reason)
                u['curb_diagnostics']=dict(right_survey_frames=len(candidates),
                                           right_camera_reason=camera_reason)
                if surveys:
                    normal=[z for z in surveys if 'z20_outlet_to' not in z]
                    best=max(normal or surveys, key=lambda z:(z['observed_to'],z['t']))
                    if normal and best['observed_to'] < math.radians(65):
                        supplement=[z for z in surveys if z.get('z20_outlet_to',0.) > best['observed_to']+.12
                                    and abs(z['r']-best['r']) <= .025
                                    and math.hypot(z['cx_odom']-best['cx_odom'],z['cy_odom']-best['cy_odom']) <= .030
                                    and abs(wrap(z['entry_yaw']-best['entry_yaw'])) < .10]
                        if supplement:
                            best=max(supplement,key=lambda z:(z['observed_to'],z['t']))
                    if not g or best.get('z20_outlet_to',best['observed_to'])>g['observed_to']:
                        g=best
                        cached=now-g['t']>STEER_S
                elif candidates:
                    u['curb_diagnostics']['right_entry_reason']=entry_rejection(
                        candidates[-1],self.anchor,now,HALF_W)
        key=(g['t'],g['seq']) if g else None
        if g is None or (key != u['seen'] and u['seen'] and key[1] != u['seen'][1]+1):
            u['pending'],u['count']=None,0
        if g is not None and key!=u['seen']:
            u['seen']=key
            raw=(g['cx_odom'],g['cy_odom'],float(g['r']))
            old=u['c']
            anchor=self.anchor
            if g3 and old is None:
                anchor=(anchor[0],anchor[1],g['entry_yaw'])
                # lc2.24 B: measure turn progress from the camera's entry lane heading
                # (the plan uses it), so steering back to that lane is not "wrong way".
                if os.environ.get('AMODE_G3_TURN_REBASE', '1') == '1' and not guard.fault:
                    off = guard.side*_wrap(s.odom[2]-g['entry_yaw'])
                    if 0 < off <= math.radians(35):
                        guard.progress = off
                        guard.peak = max(guard.peak, off)
                        guard.bad_since = None
            ax,ay,head=anchor
            lead=u['lead']
            if lead is None or g3:
                lead=(raw[0]-ax)*math.cos(head)+(raw[1]-ay)*math.sin(head)
            lo,hi=(-.03,ENTRY_MAX_M) if g3 else (-.10,ENTER_M+.06)
            pts=plan(self,raw,lead,anchor) if lo <= lead <= hi else None
            allowed=pts is not None
            why='entry geometry'
            if allowed and old is not None:
                big=(abs(raw[2]-old[2])>.20*old[2] or math.dist(raw[:2],old[:2])>.65*HALF_W)
                if big:
                    p=u['pending']
                    agrees=p and math.dist(p[:2],raw[:2])<.04 and abs(p[2]-raw[2])<.035
                    u['pending'],u['count']=raw,(u['count']+1 if agrees else 1)
                    allowed=u['count']>=3
                    why='independent frame confirmation'
                else:
                    u['pending'],u['count']=None,0
            elif not allowed:
                u['pending'],u['count']=None,0
            if allowed:
                # Compare unfiltered candidate to the accepted route at the robot and ahead.
                line=Polyline(pts)
                sn,en=line.project((px,py))
                allowed=abs(en)<=.65*HALF_W and abs(wrap(line.at(sn)[2]-th))<=math.radians(28)
                why='pose or tangent mismatch'
                if allowed and old is not None:
                    so=self.line.project((px,py))[0]
                    for look in (0.,.10,.22):
                        a,b=self.line.at(so+look),line.at(sn+look)
                        if math.dist(a[:2],b[:2])>.42*HALF_W or abs(wrap(a[2]-b[2]))>math.radians(17):
                            allowed=False
                            why='disconnected path'
                            break
            if allowed:
                c=raw if old is None else tuple(.65*a+.35*b for a,b in zip(old,raw))
                if g3 and old is not None:
                    lead=.65*u['lead']+.35*lead
                pts=plan(self,c,lead,anchor)
                if pts is not None:
                    self.anchor=anchor
                    self.path,self.line=pts,Polyline(pts)
                    self.at=self.line.project((px,py))[0]
                    u.update(c=c,lead=lead,blind=0.,last_xy=(px,py),accepted=key,
                             pending=None,count=0,reason='accepted')
                    if g3:
                        # Only extend steering as far around this right turn
                        # as paint actually seen in an accepted image. A short
                        # margin bridges the camera's near blind zone to handoff.
                        angle=max(0.,min(math.pi/2,g['observed_to']+wrap(head-g['entry_yaw'])))
                        u['seen_angle']=max(angle,u.get('seen_angle',0.))
                        if g.get('z20_outlet_to') and g['rail_confirmed'] and old is None:
                            u['z20_outlet_to']=min(math.radians(79),g['z20_outlet_to']+wrap(head-g['entry_yaw']))
                            _log('z20 short right: paired curb and perpendicular outlet')
                        elif 'z20_outlet_to' in u and old and math.dist(old[:2],raw[:2])>.025:
                            u.pop('z20_outlet_to',None)
                        u['cached_seed']=cached
                    if old is None:
                        source='G3 measured inner curb' if g3 else 'entry-r1'
                        detail=(f" paint={g['curb_span_deg']} deg to={math.degrees(angle):.0f} deg"
                                f" age={time.time()-g['t']:.2f}s" if g3 else '')
                        _log(f'{source} {self.config.turn} seq={key[1]} lead={lead:.3f} r={c[2]:.3f}{detail}')
            else:
                u['reason']=why
        if u['c'] is None:
            why='waiting for measured G3 right curb' if g3 and u['reason']=='waiting' else u['reason']
            return halt('no_guide',why)
        so,off=self.line.project((px,py))
        if abs(off)>HALF_W or abs(wrap(self.line.at(so)[2]-th))>math.radians(50):
            return halt('no_guide','outside validated route')
        if u['blind']>BLIND_M:
            return halt('no_guide','unobserved travel limit')
        if g3:
            angle=max(u['seen_angle'],u.get('z20_outlet_to',0.))
            z=u['lead']+u['c'][2]*math.sin(angle)
            dx,dy=u['c'][0]-self.anchor[0],u['c'][1]-self.anchor[1]
            lateral=dx*math.sin(self.anchor[2])-dy*math.cos(self.anchor[2])
            p=apply_all(self.anchor,[(z,-lateral*(1-math.cos(angle)))])[0]
            u['observed_end']=self.line.project(p)[0]+.035
            remaining=u['observed_end']-so
            if remaining <= .005:
                return halt('no_guide','end of measured right curb; waiting for outlet or more curb')
        if check and self.line.length-so <= .025:
            check.terminal = 'end of turn path without confirmed right exit'
            _log(check.terminal)
            return halt('turn_locked',check.terminal)
        v,w,vr,st,info=orig_drive(self,s,lim,v_now,dt,held)
        if g3:
            cap=math.sqrt(2*lim.brake*max(0.,remaining-.005))
            if v>cap:
                w*=cap/v
                v,vr=cap,min(vr,cap)
            if 'z20_outlet_to' in u:
                info['z20_outlet_deg']=round(math.degrees(u['z20_outlet_to']),1)
            info.update(guide_mode='g3_right',curb_span_to_deg=round(math.degrees(u['seen_angle']),1),
                        curb_remaining_m=round(remaining,3))
        if check:
            info.update(check.status())
        info.update(src='guide' if key is not None and key==u['accepted'] and not u.get('cached_seed') else 'guide_predict',
                    guide_r=round(u['c'][2],3),guide_seq=u['accepted'][1],
                    observed_seq=key[1] if key else None,guide_reason=u['reason'],
                    blind_m=round(u['blind'],3),entry_lead_m=round(u['lead'],3),**guard.info())
        return v,w,vr,st,info

    j.Junction.begin,j.Junction.room,j.Junction.drive,j.Junction.go,j.Junction.leave=begin,room,drive,go,leave
    # The normal selector may hold an island edge while the V6 outlet is visible.
    # Keep the team's _cross bookkeeping, including its same-tick exit step, but
    # only offer fresh V6 observations to the left crossing's handoff decision.
    from dataclasses import replace
    from amode_drive.lanekeep import LaneKeeper
    original_start = LaneKeeper.start
    def approach_start(driver, stops, odom, name='LK'):
        junction_id = id(driver.junction)
        entering.discard(junction_id)
        runs.pop(junction_id, None)
        if name == 'V2L':
            runs[junction_id] = dict(left_approach=True, left_goal=getattr(driver,'final_map_left_goal_id',None))
        elif name=='V2R' and getattr(driver,'final_map_right_goal_id',None):
            runs[junction_id] = dict(right_approach_goal=driver.final_map_right_goal_id)
            listener=side()
            if listener and listener.right_goal!=driver.final_map_right_goal_id:
                listener.right_surveys.clear()
                listener.right_goal=driver.final_map_right_goal_id
        return original_start(driver,stops,odom,name)
    LaneKeeper.start=approach_start
    previous_cross = LaneKeeper._cross
    def camera_exit_cross(driver, s, dt):
        if driver.junction.config.turn == 'right' and driver.junction.path is not None:
            context = runs.get(id(driver.junction), {})
            if not getattr(driver, 'final_map_right', False):
                context.pop('right_exit', None)
            context['solid_curb']=getattr(driver,'final_map_right_goal_id',None)
            if 'right_exit' in context:
                if not context.get('reset_exit_selector'):
                    driver.choice.reset()
                    context['reset_exit_selector'] = True
                # The same-tick call to step after a successful leave must also
                # see only the vision lane accepted by the handoff.
                s = replace(s, edge=None, edge_t=-math.inf)
                if context['solid_curb']:
                    output=previous_cross(driver,s,dt)
                    if driver.junction.path is not None:
                        end=context.get('observed_end')
                        route=(driver.junction.line.slice(0.,end)
                               if end is not None and output.info.get('src')!='guide_hold' else [])
                        return replace(output,route_odom=route)
                    return output
        if driver.junction.config.turn == 'left' and driver.junction.path is not None:
            context = runs.get(id(driver.junction), {})
            if 'r2' in context:
                context['r2'].north_left = getattr(driver,'north_left',None)
                if not context.get('reset_exit_selector'):
                    driver.choice.reset()
                    context['reset_exit_selector'] = True
                s = replace(s, edge=None, edge_t=-math.inf)
                if _LEFT_STOP.locked:
                    return replace(driver._idle('turn_locked'),route_odom=[],estop=True,
                                   info=_LEFT_STOP.status())
                output = previous_cross(driver, s, dt)
                if _LEFT_STOP.locked:
                    return replace(output,v=0.,w=0.,state='turn_locked',route_odom=[],
                                   estop=True,info=_LEFT_STOP.status())
                if output.info.get('src') in ('guide_hold','reacquire'):
                    return replace(output, route_odom=[])
                return output
        return previous_cross(driver, s, dt)
    LaneKeeper._cross = camera_exit_cross
    from left_final_map import install_left
    install_left(sys.modules[__name__], LaneKeeper, side, runs)
    _log('FINAL MAP G3: V2L final straight + dash recheck + verified stop retry + live_inner_arc, V2R measured solid inner curb')


def sw_dashes(img, ground):
    import cv2
    import numpy as np

    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0,0,155), (179,75,255))
    mask[:ground.horizon+10] = 0

    n, labels, stats, centres = cv2.connectedComponentsWithStats(mask, 8)
    projection = ground.r @ np.linalg.inv(ground.k)
    result = []

    for i in range(1,n):
        x,y,w,h,area = stats[i]
        if area < 35 or x <= 0 or x+w >= img.shape[1]:
            continue

        v,u = np.where(labels[y:y+h,x:x+w] == i)
        rays = np.column_stack((u+x,v+y,np.ones(len(u)))) @ projection.T

        if np.any(rays[:,2] >= -.001):
            continue

        pts = ground.t[:2] - ground.t[2]*rays[:,:2]/rays[:,2:]
        a,b = pts.mean(axis=0)

        if not (.16 < a < .70 and .045 < b < .32):
            continue

        ev,axes = np.linalg.eigh(np.cov(pts.T))
        width,length = 4*np.sqrt(np.maximum(ev,0))

        if not (.006 <= width <= .023 and .014 <= length <= .065):
            continue
        if length < 1.20*width:
            continue

        dx,dy = axes[:,1]
        if dx < 0:
            dx,dy = -dx,-dy

        angle = math.degrees(math.atan2(dy,dx))
        if -10 <= angle <= 85:
            result.append(tuple(map(float,(a,b,dx,dy))))

    return result


def split_zebra(f, shapes):
    keep, drop = [], []
    t = np.arange(-8, 9) * f.RES
    d = np.arange(-4, 5)[:, None] * .025
    for m in shapes:
        x,y,u,v = m
        r = np.rint((f.X1-x-u*t+v*d)/f.RES-.5).astype(int)
        c = np.rint((f.Y1-y-v*t-u*d)/f.RES-.5).astype(int)
        ok = (r>=0)&(r<f.h)&(c>=0)&(c<f.w)
        r,c = r.clip(0,f.h-1),c.clip(0,f.w-1)
        ok &= f.floor_visible[r,c]
        w = (ok & (f.floor_white[r,c]>0)).sum(axis=1)
        gap = (ok.sum(axis=1)>=13) & (w<=4)
        lo = w[2]>=11 and gap[3]
        hi = w[6]>=11 and gap[5]
        if ((lo and hi) or (lo and gap[1] and w[0]>=11)
                or (hi and gap[7] and w[8]>=11)):
            drop.append([float(x),float(y)])
        else:
            keep.append(m)
    return keep, drop
