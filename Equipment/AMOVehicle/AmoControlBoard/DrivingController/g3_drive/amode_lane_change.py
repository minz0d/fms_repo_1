"""One visually verified lane change per G3 direction request.

The camera worker classifies currently visible paint and publishes side evidence.
The coordinator supplies a direction only. The driver measures the lane and
its width, then checks the dashed boundary and LiDAR clearance before moving over.
The S-curve is built from the observed approach and tracked in odom only
while fresh camera boundaries support the crossing. The handoff requires
distinct camera frames that agree with the outgoing lane.
"""

from __future__ import annotations

import json
import math
import os
LC_GAP = os.environ.get('AMODE_G3_LC_GAP', '1') == '1'  # c2.27l
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace

from lc2_vision import VERSION, SideFinder

SIDES_TOPIC = '/amode/lane_sides'
DEBUG_TOPIC = os.environ.get('AMODE_LC_DEBUG_TOPIC', '/pinky_1/amode/lane_sides_debug')


def _env(name, default):
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return float(default)


SPEED = min(0.10, max(0.03, _env('AMODE_LC_SPEED', '0.08')))  # along a change path
CHANGE_LEN = _env('AMODE_LC_LEN', '0.45')  # change for the goal's lane (m along the lane)
SAFE_BACK_M = 0.5  # LiDAR: free this far behind before any other change (traffic from behind)
FRONT_M = 0.35  # ... and this far ahead
FALLBACK_W = 2 * _env('AMODE_GUIDE_HALF_W', '0.0875')  # only until the camera has measured the width
SHIFT_LEAD_M = 0.03  # distance before the S-curve starts
ALIGN_M = 0.10  # straight distance to settle in the new lane


def _log(msg: str) -> None:
    print(f'[amode lane change {VERSION}] [{time.time():.3f}] {msg}', file=sys.stderr, flush=True)


# --------------------------------------------------------------------------- #
# Camera process: kinds of the two nearest lane lines
# --------------------------------------------------------------------------- #
class _CameraSide:
    def __init__(self, ground) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Image, CompressedImage
        from std_msgs.msg import String

        self.String, self.Image = String, Image
        self.node = rclpy.create_node('amode_lane_sides')
        self.pub = self.node.create_publisher(String, SIDES_TOPIC, 10)
        self.dbg = self.node.create_publisher(Image, DEBUG_TOPIC, qos_profile_sensor_data)
        self.CompressedImage = CompressedImage
        self.jpeg = self.node.create_publisher(CompressedImage, DEBUG_TOPIC + '/compressed',
                                               qos_profile_sensor_data)
        self.ground = ground
        self.slot = None
        self.cv = threading.Condition()
        self.last_ns = 0
        self.seq = 0
        raw_topic = os.environ.get('AMODE_LC_CAMERA_TOPIC', '/pinky_1/camera/image_raw')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node.create_subscription(Image, raw_topic, self.on_image, qos)
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        threading.Thread(target=self._work, daemon=True).start()
        _log(f'camera side ready: {raw_topic} -> {SIDES_TOPIC}, debug {DEBUG_TOPIC}')

    def on_image(self, msg) -> None:
        stamp = msg.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if ns - self.last_ns < 80_000_000 or not -.05 <= time.time() - ns * 1e-9 <= .45:
            return
        self.last_ns = ns
        with self.cv:
            self.slot = ns, msg
            self.cv.notify()

    def _work(self) -> None:
        import cv2
        import numpy as np

        finder = SideFinder(self.ground)
        while True:
            with self.cv:
                while self.slot is None:
                    self.cv.wait()
                ns, msg = self.slot
                self.slot = None
            try:
                if msg.encoding not in ('bgr8', 'rgb8') or msg.step < 3 * msg.width:
                    continue
                data = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
                img = data[:, :3 * msg.width].reshape(msg.height, msg.width, 3)
                if msg.encoding == 'rgb8':
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                res = finder.find(img)
                self.seq += 1
                res['t'], res['seq'] = ns * 1e-9, self.seq
                self.pub.publish(self.String(data=json.dumps(res)))
                raw = self.dbg.get_subscription_count() > 0
                jpg = self.jpeg.get_subscription_count() > 0
                if raw or jpg:
                    im = finder.draw(img, res)
                if raw:
                    self.dbg.publish(self.Image(header=msg.header, height=im.shape[0], width=im.shape[1],
                                                encoding='bgr8', step=im.shape[1] * 3, data=im.tobytes()))
                if jpg:
                    ok, data = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 85])
                    if ok:
                        self.jpeg.publish(self.CompressedImage(header=msg.header,
                                          format='bgr8; jpeg compressed bgr8', data=data.tobytes()))
            except Exception as exc:
                _log(f'camera side frame skipped: {exc!r}')
                time.sleep(.2)


def install_camera_side() -> None:
    from amode_drive import edgeline

    original = edgeline.centre_guess
    side = None

    def centre_guess(img, ground, *args, **kwargs):
        nonlocal side
        if side is None:
            try:
                side = _CameraSide(ground)
            except Exception as exc:
                side = False
                _log(f'camera side startup failed: {exc!r}')
        return original(img, ground, *args, **kwargs)

    edgeline.centre_guess = centre_guess


class _PaintPairLane(list):
    """Centre between two measured paint fits, in odom at the image timestamp."""
    observed_sides = 2
    has_centre = True

    def __init__(self, points, stamp_ns, anchor, width):
        super().__init__(points)
        self.frame_ns = stamp_ns
        self.anchor = anchor
        self.width = width


class _Listener:
    _one = None

    @classmethod
    def get(cls):
        if cls._one is None:
            cls._one = cls()
        return cls._one

    def __init__(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from std_msgs.msg import String

        self.lock = threading.Lock()
        self.frames: deque = deque(maxlen=60)  # (capture time in PC monotonic clock, doc)
        self.goal_ref = (None, None)  # (stage ID, 'left' or 'right'), atomically replaced
        self.last_terminal = (None, None)  # keeps a guard re-arm from restarting a closed goal
        self.node = rclpy.create_node('amode_lane_change_listener')
        self.node.create_subscription(String, SIDES_TOPIC, self._sides, 10)
        # The sole G3 coordinator binds each goal atomically at stage start.
        # Do not accept external lc_goal messages or latched previous targets.
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()
        _log(f'brain side listening on {SIDES_TOPIC}, awaiting G3 direction')

    def _sides(self, m) -> None:
        try:
            d = json.loads(m.data)
            stamp = float(d['t'])
        except (ValueError, KeyError, TypeError):
            return
        # The detector and driver run on the same PC. A queued or duplicate
        # result must not suddenly become new evidence at DDS receipt time.
        age = time.time() - stamp
        if not -.05 <= age <= .45:
            return
        observed = time.monotonic() - max(0., age)
        with self.lock:
            if self.frames and stamp <= self.frames[-1][1]['t']:
                return
            self.frames.append((observed, d))


    def recent(self, since: float, age: float):
        now = time.monotonic()
        with self.lock:
            if not self.frames or now - self.frames[-1][0] > 0.45:
                return []
            return [d for t, d in self.frames if t >= since and now - t <= age]

    def kind(self, side: str, since: float) -> str:
        """Confirm a current boundary with distinct observations from this lane."""
        frames = self.recent(since, 1.4)[-3:]
        if not frames:
            return 'unknown'
        kinds = [d.get(side, {}).get('kind', 'none') for d in frames]
        if kinds[-1] == 'solid':
            return 'solid'  # a current veto takes effect on this control tick
        if kinds == ['dashed'] * 3 and all(b['t'] - a['t'] <= 0.7 for a, b in zip(frames, frames[1:])):
            return 'dashed'
        return 'unknown'

    def width(self, since):
        samples = [d for d in self.recent(since, 1.4) if 0.12 <= d.get('width', 0) <= 0.32][-3:]
        if len(samples) < 3 or time.time() - samples[-1]['t'] > 0.45:
            return None, len(samples)
        lo, median, hi = sorted(d['width'] for d in samples)
        if hi - lo > 0.15 * median or any(b['t'] - a['t'] > 0.7 for a, b in zip(samples, samples[1:])):
            return None, len(samples)
        return median, len(samples)


def lane_width(since=-math.inf):
    """(width m, where it came from): camera lines now, else the r6 live width, else fixed."""
    w, n = _Listener.get().width(since)
    if w is not None:
        return w, f'camera {n} frames'
    try:
        import amode_live_turns as lt

        h, n = lt._r6_live_half(max_age=min(0.8, time.monotonic() - since))
        if h is not None and 0.12 <= 2 * h <= 0.32:
            return 2 * h, f'V6 lane width {n} frames'
    except Exception:  # noqa: BLE001
        pass
    return FALLBACK_W, 'fixed fallback (not measured yet)'


# --------------------------------------------------------------------------- #
# The change path and LiDAR checks (from the team's shift.py, width per change)
# --------------------------------------------------------------------------- #
def _smooth(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10 - 15 * u + 6 * u * u)


def _steps(span: float) -> list:
    n = math.ceil(span / 0.05) if span > 0 else 0
    return [span * k / n for k in range(1, n + 1)]


def extend(pts, back: float, ahead: float):
    """The seen lane (base frame) with straight ends added."""
    from amode_drive.geometry import Polyline

    line = Polyline(pts)
    s0, _ = line.project((0.0, 0.0), -0.3, 0.4)
    chord = min(0.3, line.length)
    a, b = line.points[0], line.at(chord)[:2]
    c, d = line.at(line.length - chord)[:2], line.points[-1]
    back_yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    ahead_yaw = math.atan2(d[1] - c[1], d[0] - c[0])
    pre = [(a[0] - k * math.cos(back_yaw), a[1] - k * math.sin(back_yaw))
           for k in _steps(max(back - s0, 0.0))][::-1]
    post = [(d[0] + k * math.cos(ahead_yaw), d[1] + k * math.sin(ahead_yaw))
            for k in _steps(ahead - (line.length - s0))]
    return Polyline([*pre, *line.points, *post])


def change_path(anchor, odom, side: str, width: float, length: float, lead: float = SHIFT_LEAD_M,
                tail: float = 0.5):
    from amode_drive.geometry import apply, apply_all, inverse

    x0 = apply(inverse(anchor), odom[:2])[0]
    sign = 1.0 if side == 'left' else -1.0
    start = x0 + lead
    end = start + length + tail
    local, x = [], x0 - 0.1
    while x <= end + 1e-9:
        local.append((x, sign * width * _smooth((x - start) / length)))
        x += 0.02
    return apply_all(anchor, local)


@dataclass(slots=True)
class Lead:
    """Speed of the vehicle ahead from the gap change over window_s (team shift.Lead)."""

    window_s: float = 0.6
    v: float = math.inf
    seen: deque = field(default_factory=deque)
    own: float = 0.0
    t: float | None = None

    def update(self, t: float, gap: float, v_own: float) -> float:
        if self.t is not None:
            self.own += v_own * max(t - self.t, 0.0)
        self.t = t
        if not math.isfinite(gap):
            if self.seen and t - self.seen[-1][0] < 0.5:
                return self.v
            self.seen.clear()
            self.v = math.inf
            return self.v
        self.seen.append((t, gap, self.own))
        while len(self.seen) > 2 and t - self.seen[1][0] >= self.window_s:
            self.seen.popleft()
        t0, g0, d0 = self.seen[0]
        if t - t0 < self.window_s / 2:
            self.v = v_own if not math.isfinite(self.v) else self.v
            return self.v
        raw = ((gap - g0) + (self.own - d0)) / (t - t0)
        self.v = raw if not math.isfinite(self.v) else self.v + 0.5 * (raw - self.v)
        return self.v


def side_free(scan, lane, side: str, width: float, back: float, front: float) -> bool:
    """LiDAR: nothing beside the robot on `side` from `back` behind to `front` ahead
    (further than a body half width off the own lane, up to 1.5 lanes away)."""
    if scan is None:
        return False
    own = extend(lane.points, back + 0.2, front + 0.2)
    s0, _ = own.project((0.0, 0.0), 0.0, own.length)
    sign = 1.0 if side == 'left' else -1.0
    for p in scan:
        if math.hypot(*p) > max(back, front) + 0.4:
            continue
        at, off = own.project(p, s0 - back - 0.1, s0 + front + 0.1)
        if s0 - back <= at <= s0 + front and 0.06 <= sign * off <= 1.5 * width:
            return False
    return True


# --------------------------------------------------------------------------- #
# The driver of VLC
# --------------------------------------------------------------------------- #
def _make_keeper_class():
    from amode_drive import geometry
    from amode_drive.brain import Command
    from amode_drive.curves import circle, curve_cap, seen_path
    from amode_drive.follow import ramp, stop_cap, track
    from amode_drive.geometry import Polyline, apply, apply_all, inverse, wrap
    from amode_drive.lanekeep import LaneKeeper
    from amode_drive.lidar import ahead_on_path
    from right_final_map import observed_boundary_points
    from shift_paint import capture_pose, confirm

    class VisionLaneChangeKeeper(LaneKeeper):
        """Measure the current lane, move one lane over, stop at confirmed handoff."""

        STRAIGHT = 1.2  # 1/m: change only where the lane is this straight
        REACH = 0.6  # LiDAR looks this far along the lane for a vehicle ahead
        SLOW_V = 0.025  # slower than this ahead: worth passing
        BLOCKED_S = 1.0  # behind it this long before passing
        PASS_GAP = 0.36  # bumper gap kept to it (room to swing out)
        AGREE_M, AGREE_DEG = 0.04, 15.0  # seen new lane this close to the path takes over
        SETTLE_M = 0.10  # driven in a lane before the next change is judged
        CORRIDOR = 0.065
        SHIFT_SLOW_S, SHIFT_HOLD_S, SHIFT_LOST_S = .25, .40, .80
        SHIFT_BLIND_M = .05
        SEARCH_M = .35  # limit on driving to find a safe dashed crossing, not a waypoint

        def start(self, stops, odom, name='VLC') -> None:
            super().start(stops, odom, name)
            self.L = _Listener.get()
            self.lead = Lead()
            self.blocked_since = None
            self.path = self.line = None  # odom change path while changing
            self.side, self.at, self.across_at, self.kind_of = '', 0.0, 0.0, ''
            self.idx = 0  # lanes left (+) of the start lane
            self.lane_since = time.monotonic()
            self.lane_since_d = 0.0
            self.bound_goal_id, self.bound_goal = self.L.goal_ref
            self.target_lane = None
            self.lane_votes = deque(maxlen=3)
            self.vote_frame_ns = 0
            self.vote_source = None
            self.acquire_reason = 'waiting for camera and odometry'
            self.pose_samples = deque(maxlen=64)
            self.capture_history = None
            self.acquire_t = None
            self.terminal = None
            self.previous_scan, self.scan_t = None, -math.inf
            self.why = ''
            self.last_note = ''
            w, src = lane_width()
            _log(f'VLC start: direction {self.bound_goal}, lane width {w:.3f} m ({src}); '
                 f'speed {SPEED}, change {CHANGE_LEN} m')

        # ---- helpers -------------------------------------------------------
        def _note(self, why: str) -> None:
            self.why = why
            if why != self.last_note:
                self.last_note = why
                _log(f'd {self.travelled:.2f} m, lane {self.idx:+d}: {why}')

        def _goal_idle(self, state):
            if self.terminal is not None and self.bound_goal_id is not None:
                self.L.last_terminal = ((self.bound_goal_id, self.bound_goal), self.terminal)
            return replace(self._idle(state), info={'lc': {
                'idx': self.idx, 'target_idx': self.target_lane, 'goal_xy': None,
                'direction': self.bound_goal,
                'goal_id': self.bound_goal_id,
                'goal_ready': state == 'arrived' and self.idx == self.target_lane,
                'why': self.why}})

        def _observed_frame(self, s, lane):
            stamp = getattr(lane, 'frame_ns', 0)
            if ((lane is s.lane or isinstance(lane, _PaintPairLane)) and getattr(lane, 'has_centre', False)
                    and getattr(lane, 'observed_sides', 0) >= 1
                    and -0.05 <= s.t - stamp * 1e-9 <= self.config.vision_age_s):
                return stamp
            return 0

        def _paint_pair(self, s):
            """Fit the observed road centre in odom, checking three separate captures."""
            frames = self.L.recent(self.lane_since, 1.4)[-3:]
            if len(frames) < 3:
                return None, 'waiting for three paint frames'
            lines = []
            for d in frames:
                if not -.05 <= s.t - d['t'] <= 1.4:
                    return None, 'paint frames expired'
                left, right = d['left'], d['right']
                width = d.get('width', 0.)
                if not .12 <= width <= .32:
                    return None, f'paint L={left["kind"]} R={right["kind"]}, pair width unavailable'
                if left['kind'] not in ('dashed', 'solid') or right['kind'] not in ('dashed', 'solid'):
                    return None, 'unclassified paint boundary'
                stamp, pose = min(self.pose_samples, key=lambda sample: abs(sample[0] - d['t']))
                if abs(stamp - d['t']) > .10:
                    return None, 'no odometry near paint capture'
                # Only the overlapping longitudinal support of both fitted lines counts.
                lo = max(left.get('x_min', math.inf), right.get('x_min', math.inf))
                hi = min(left.get('x_max', -math.inf), right.get('x_max', -math.inf))
                if hi - lo < .12:
                    return None, 'short overlap of measured paint lines'
                if 'reference_x' not in d or 'slope' not in d:
                    return None, 'paint measurement has no reference point or heading'
                slope = d['slope']
                mid = (left['y'] + right['y']) * .5
                y0 = mid - slope * d['reference_x']
                if not all(math.isfinite(v) for v in (slope, y0, lo, hi)):
                    return None, 'invalid paint geometry'
                anchor = geometry.compose(pose, (0., y0, math.atan(slope)))
                points = [apply(pose, (x, y0 + slope*x)) for x in
                          (lo, (3*lo+hi)/4, (lo+hi)/2, (lo+3*hi)/4, hi)]
                lines.append(_PaintPairLane(points, round(d['t'] * 1e9), anchor, width))
            newest = lines[-1]
            if s.t - newest.frame_ns * 1e-9 > self.config.vision_age_s:
                return None, 'latest paint pair expired'
            if any(b.frame_ns - a.frame_ns > 700_000_000 for a, b in zip(lines, lines[1:])):
                return None, 'gap in paint observations'
            local = inverse(newest.anchor)
            for prev in lines[:-1]:
                if (abs(prev.width / newest.width - 1.) > .15
                        or abs(wrap(prev.anchor[2] - newest.anchor[2])) > math.radians(self.AGREE_DEG)
                        or max(abs(apply(local, pt)[1]) for pt in (prev[0], prev[-1])) > self.AGREE_M):
                    return None, 'paint pair moved between captures'
            return newest, 'paint pair confirmed'

        def _acquire_lane(self, s, lane, width, measured):
            """Require three consistent captures of the approach before accepting a side."""
            stamp = self._observed_frame(s, lane)
            if s.t - self.vote_frame_ns * 1e-9 > .7 or self.source != self.vote_source:
                self.lane_votes.clear()
            if not measured or not stamp:
                self.acquire_reason = f'{self.pair_reason}; awaiting measured centre and width'
                return
            if stamp <= self.vote_frame_ns:
                return
            self.vote_frame_ns, self.vote_source = stamp, self.source
            # Check independent near-field observations, not the accumulated lane memory.
            observed = Polyline(lane)
            at = observed.project(s.odom[:2])[0]
            ax, ay, _ = observed.at(at)
            bx, by, _ = observed.at(min(at + .25, observed.length))
            dx, dy = bx - ax, by - ay
            if math.hypot(dx, dy) < .12:
                self.lane_votes.clear()
                self.acquire_reason = 'approach observation too short'
                return
            heading = math.atan2(dy, dx)
            ref = inverse((ax, ay, heading))
            if any(abs(wrap(yaw - heading)) > math.radians(self.AGREE_DEG)
                   or abs(apply(ref, xy)[1]) > self.AGREE_M or abs(w / width - 1.) > .15
                   for xy, yaw, w in self.lane_votes):
                self.lane_votes.clear()
            self.lane_votes.append(((ax, ay), heading, width))
            self.acquire_reason = f'{self.source} approach confirmations {len(self.lane_votes)}/3'
            if len(self.lane_votes) == self.lane_votes.maxlen:
                self.target_lane = 1 if self.bound_goal == 'left' else -1
                _log(f'VLC {self.bound_goal}: observed approach, width {width:.3f} m, '
                     f'{len(self.lane_votes)} fresh {self.source} observations')

        def _stop_line_near(self, s) -> bool:
            if s.stop is None or s.t - s.stop_t > 0.5:
                return False
            ahead = apply(inverse(s.odom), s.stop)[0]
            return -0.1 < ahead < 0.8

        def _vehicle_caps(self, s, path, lim, can_pass):
            if s.scan is None:
                return {}, math.inf
            straight = abs(self.bend_seen) <= self.STRAIGHT
            ext = extend(path.points, 0.0, self.REACH + 0.1) if straight else path
            gap = ahead_on_path(s.scan, ext, self.REACH)
            lead_v = self.lead.update(s.t, gap, self.v)
            if not math.isfinite(gap) and self.lead.seen:
                t0, g0, d0 = self.lead.seen[-1]
                gap = g0 - (self.lead.own - d0) + max(lead_v, 0.0) * (s.t - t0)
            limit = self.SLOW_V * (2.0 if self.blocked_since else 1.0)
            if math.isfinite(gap) and lead_v < limit:
                self.blocked_since = self.blocked_since or s.t
            else:
                self.blocked_since = None
            if not math.isfinite(gap):
                return {}, gap
            far = self.blocked_since or (can_pass and lead_v < 0.5 * lim.v_max)
            keep = self.PASS_GAP if far else lim.follow_gap
            free = gap - lim.half_length - keep
            return {'vehicle': min(stop_cap(lim, free), max(free, 0.0) / 0.8)}, gap

        def _begin(self, s, side, length, why, width, lane) -> None:
            anchor = lane.anchor if isinstance(lane, _PaintPairLane) else self.junction.anchor
            self.path = change_path(anchor, s.odom, side, width, length, lead=SHIFT_LEAD_M)
            self.line = Polyline(self.path)
            self.at = self.line.project(s.odom[:2], 0.0, 0.3)[0]
            x0 = apply(inverse(anchor), s.odom[:2])[0]
            shift = width if side == 'left' else -width
            finish = apply(anchor, (x0 + SHIFT_LEAD_M + length, shift))
            self.across_at = self.line.project(finish)[0]
            self.exit_frame = inverse((*finish, anchor[2]))
            self.exit_count, self.exit_stamp = 0, 0
            self.exit_reason = 'crossing'
            self.exit_until = math.inf
            self.shift_limit = self.travelled + self.across_at - self.at + ALIGN_M
            self.shift_width = width
            self.side, self.kind_of = side, why
            self.shift_seen_t = lane.frame_ns * 1e-9
            self.shift_seen_d = self.travelled
            self.shift_source = self.source
            self.shift_start_t = self.shift_checked_t = s.t
            self.shift_check = 'awaiting shift captures'
            self.shift_logged = set()
            self.events.append((s.t, f'{why} {side}'))
            _log(f'd {self.travelled:.2f} m, lane {self.idx:+d}: BEGIN {why} -> {side} '
                 f'(width {width:.3f} m, length {length:.2f} m)')

        def _shift_evidence(self, s):
            """Confirm any of the three longitudinal stripes of the measured lane pair.

            Use the approach tangent, not the yaw during the S. Neither a
            predicted centreline nor a repeated capture renews the time limit.
            """
            width = self.shift_width
            sign = 1 if self.side == 'left' else -1
            stripes = (-1.5 * sign * width, -.5 * width, .5 * width)
            axle_x = apply(self.exit_frame, s.odom[:2])[0]

            def matches(points, minimum):
                pts = sorted(apply(self.exit_frame, p) for p in points)
                pts = [(x, y) for x, y in pts if .01 <= x - axle_x <= .75]
                if len(pts) < minimum:
                    return False
                dx = pts[-1][0] - pts[0][0]
                dy = pts[-1][1] - pts[0][1]
                if dx < .08 or abs(dy) > .36 * dx:
                    return False
                return any(max(abs(y - ref) for _, y in pts) <= min(.05, .28 * width)
                           for ref in stripes)

            stamp = getattr(s.lane, 'frame_ns', 0) * 1e-9
            if (stamp > self.shift_seen_t and -.05 <= s.t - stamp <= self.SHIFT_HOLD_S
                    and any(matches(p, 3) for p in observed_boundary_points(s.lane))):
                self.shift_seen_t, self.shift_seen_d = stamp, self.travelled
                self.shift_source = 'v6_boundary'
            frames = self.L.recent(self.lane_since, self.SHIFT_HOLD_S)
            for d in reversed(frames):
                t = d['t']
                if t <= self.shift_seen_t:
                    break
                if not -.05 <= s.t - t <= self.SHIFT_HOLD_S:
                    continue
                pose = capture_pose(self.capture_history, t)
                if pose is None:
                    continue
                for key in ('left', 'right'):
                    line = d.get(key, {})
                    if line.get('kind') not in ('solid', 'dashed'):
                        continue
                    try:
                        lo, hi = line['x_min'], line['x_max']
                        slope, y, ref = line['slope'], line['y'], d['reference_x']
                        if not all(map(math.isfinite, (lo, hi, slope, y, ref))) or hi <= lo:
                            continue
                    except (KeyError, TypeError, ValueError):
                        continue
                    segment = [apply(pose, (x, y + slope * (x - ref))) for x in (lo, hi)]
                    if matches(segment, 2):
                        self.shift_seen_t, self.shift_seen_d = t, self.travelled
                        self.shift_source = 'paint_' + key
                        break

            # Re-evaluate only new camera observations that the ordinary
            # left/right classifier and V6 could not verify. No new steering
            # target, lane permission or handoff is produced by this check.
            fresh = [d for d in frames if d['t'] > self.shift_start_t
                     and 0 <= s.t - d['t'] < self.SHIFT_HOLD_S]
            if not fresh:
                self.shift_check = 'no current shift captures'
                return
            stamp = fresh[-1]['t']
            if stamp <= self.shift_seen_t:
                if stamp > self.shift_checked_t:
                    self.shift_check = 'primary boundary'
                return
            if stamp <= self.shift_checked_t:
                return
            source, self.shift_check = confirm(fresh, self.capture_history, self.exit_frame,
                                               axle_x, width, sign)
            if self.capture_history and self.capture_history.t and self.capture_history.t[-1] >= stamp:
                self.shift_checked_t = stamp
            if source:
                self.shift_seen_t, self.shift_seen_d = stamp, self.travelled
                self.shift_source = source
                if source not in self.shift_logged:
                    self.shift_logged.add(source)
                    _log(f'VLC {source} | {self.shift_check} | width {width*1000:.0f} mm')

        def _exit_evidence(self, s, lane):
            """Check the chassis and the selected, observed V6 lane against the destination tangent."""
            if lane is None or lane is not s.lane or not getattr(lane, 'observed_sides', 0):
                return ('V6 missing or stale' if s.lane is None or s.t - s.lane_t > .4
                        else 'V6 not selected or boundary unconfirmed')
            stamp = getattr(lane, 'frame_ns', 0)
            if not stamp or not -.05 <= s.t - stamp * 1e-9 <= .4:
                return 'awaiting current camera frame'
            _, robot_y = apply(self.exit_frame, s.odom[:2])
            angle = math.radians(self.AGREE_DEG)
            if abs(robot_y) > self.AGREE_M or abs(wrap(self.exit_frame[2] + s.odom[2])) > angle:
                return 'chassis still aligning'
            # Use the close part of the observed centreline in front of the camera.
            robot_frame = inverse(s.odom)
            ahead = [p for p in lane if .02 <= apply(robot_frame, p)[0] <= .65]
            if len(ahead) < 2:
                return 'awaiting visible centreline'
            ax, ay = apply(self.exit_frame, ahead[0])
            bx, by = apply(self.exit_frame, ahead[-1])
            if bx - ax < .06 or abs(math.atan2(by - ay, bx - ax)) > angle:
                return 'observed lane heading disagrees'
            if max(abs(ay), abs(by)) > self.AGREE_M:
                return 'observed centre outside target lane'
            return ''

        def _leave(self, s, lane) -> bool:
            if self.at < self.across_at:
                return False
            self.exit_reason = self._exit_evidence(s, lane)
            if self.exit_reason:
                self.exit_count = 0
                return False
            stamp = lane.frame_ns
            if stamp != self.exit_stamp:
                consecutive = 0 < stamp - self.exit_stamp <= 700_000_000
                self.exit_count = self.exit_count + 1 if consecutive else 1
                self.exit_stamp = stamp
            self.exit_reason = f'target lane observed in {self.exit_count} frame(s)'
            return self.exit_count >= 2

        def _change(self, s, dt):
            lim = self.config.limits
            lc = {'idx': self.idx, 'mode': self.kind_of, 'goal_xy': None, 'direction': self.bound_goal,
                  'goal_id': self.bound_goal_id, 'target_idx': self.target_lane, 'goal_ready': False}
            lane, lane_t, _ = self.choice.pick(s.t, s.lane, s.lane_t, s.edge, s.edge_t)
            self.at = self.line.project(s.odom[:2], self.at - 0.1, self.at + 0.3)[0]
            remaining = min(self.across_at + ALIGN_M - self.at, self.shift_limit - self.travelled)
            # A stalled control loop cannot revive an expired shift with just
            # one new frame when it starts receiving messages again.
            age = s.t - self.shift_seen_t
            blind = self.travelled - self.shift_seen_d
            lost_s, blind_m = (1.6, .12) if LC_GAP else (self.SHIFT_LOST_S, self.SHIFT_BLIND_M)
            if not -.05 <= age < lost_s or blind >= blind_m:
                self.terminal = 'lc_unconfirmed'
                self._note(f'lc_unconfirmed: no matching boundary for {age:.2f} s, '
                           f'{blind:.3f} m since {self.shift_source}; {self.shift_check}; new goal required')
                return self._goal_idle(self.terminal)
            if not self.held and s.t < self.exit_until and self._leave(s, lane):
                self.idx += 1 if self.side == 'left' else -1
                _log(f'd {self.travelled:.2f} m: IN LANE {self.idx:+d} after {self.kind_of} '
                     f'({self.exit_reason}, chassis aligned)')
                self.path = self.line = None
                self.events.append((s.t, 'in lane'))
                self.terminal = 'arrived' if self.idx == self.target_lane else 'lc_unconfirmed'
                self._note(f'{self.bound_goal}: {self.exit_reason}, chassis aligned')
                return self._goal_idle(self.terminal)
            if remaining <= .005 or self.exit_until < math.inf:
                self.exit_until = min(self.exit_until, s.t + .65)
                if s.t < self.exit_until:
                    self._shift_evidence(s)
                    self._note('VLC stopped: ' + self.exit_reason)
                    return self._goal_idle('lc_wait_exit')
                self.terminal = 'lc_unconfirmed'
                self._note(f'lc_unconfirmed: {self.exit_reason}; waiting for a new goal')
                return self._goal_idle(self.terminal)
            self._shift_evidence(s)
            age = s.t - self.shift_seen_t
            blind = self.travelled - self.shift_seen_d
            lc.update(visual_source=self.shift_source, visual_age_s=round(age, 3),
                      visual_blind_m=round(blind, 3), shift_check=self.shift_check,
                      width=round(self.shift_width, 4))
            if age >= (1.6 if LC_GAP else self.SHIFT_HOLD_S):
                self._note('VLC stopped: awaiting fresh matching paint or V6 boundary')
                return replace(self._idle('lc_wait_boundary'), info={'lc': lc})
            line = self.line
            piece = line.slice(max(self.at - 0.2, 0.0), min(self.at + 0.6, line.length))
            base = Polyline(apply_all(inverse(s.odom), piece))
            s0, e = base.project((0.0, 0.0), -0.3, 0.4)
            caps = {'shift': SPEED, 'curve': curve_cap(lim, base, s0, self.v),
                    'alignment_limit': stop_cap(lim, remaining)}
            if age >= self.SHIFT_SLOW_S:
                caps['paint_loss'] = min(SPEED, .03)
            gap = ahead_on_path(s.scan, base, self.REACH, self.CORRIDOR)
            if math.isfinite(gap):
                caps['vehicle'] = stop_cap(lim, gap - lim.half_length - lim.follow_gap)
            if self.held:
                caps['hold'] = 0.0
            state = min(caps, key=caps.get)
            self.v = ramp(lim, self.v, caps[state], dt)
            if 'paint_loss' in caps:
                self.v = min(self.v, caps['paint_loss'])
            v, w = track(lim, base, self.v, circle(base, s0 + lim.preview_s * self.v, 0.06))
            info = {'d': round(self.travelled, 3), 'offset': round(e, 3), 'src': 'shift',
                    'shift_s': round(self.at, 3), 'side': self.side,
                    'caps': {k: round(x, 3) for k, x in caps.items()},
                    'lc': {**lc, 'alignment': self.exit_reason, 'room': round(remaining, 3)}}
            return Command(v, w, state, 'vision', self.path, self.held, info)

        # ---- one control step ----------------------------------------------
        def step(self, s):
            dt = 0.05 if self.t is None else min(max(s.t - self.t, 0.0), 0.2)
            self.t = s.t
            cfg, lim = self.config, self.config.limits
            if self.last is None:
                return self._idle('idle')
            goal_ref = self.L.goal_ref
            if self.bound_goal is None:
                self.bound_goal_id, self.bound_goal = goal_ref
            elif (self.bound_goal_id, self.bound_goal) != goal_ref and self.terminal is None:
                self.terminal = 'lc_goal_changed'
                self._note('goal replaced or cleared: waiting for a new mission')
            if self.bound_goal_id is not None and self.L.last_terminal[0] == (self.bound_goal_id, self.bound_goal):
                self.terminal = self.L.last_terminal[1]
            if self.bound_goal is None:
                self._note('waiting for a direction from G3')
                return self._goal_idle('lc_wait_goal')
            if not self.bound_goal_id or self.bound_goal not in ('left', 'right'):
                self.terminal = 'lc_goal_uncertain'
                self._note('VLC requires a stage ID and a left or right request')
            if self.bound_goal is not None and self.target_lane is None and self.terminal is None:
                if self.acquire_t is None:
                    self.acquire_t = s.t
                elif s.t - self.acquire_t > 5.0:
                    self.terminal = 'lc_goal_uncertain'
                    self._note(f'goal lane uncertain: {self.acquire_reason}; new goal required')
            if self.terminal is not None:
                return self._goal_idle(self.terminal)
            # BrainNode replaces this list on each scan but retains it after a
            # LiDAR disconnect. Wait for a new scan on startup and expire old ones.
            if s.scan is not self.previous_scan:
                if self.previous_scan is not None:
                    self.scan_t = s.t
                self.previous_scan = s.scan
            if s.t - self.scan_t > 0.5:
                s = replace(s, scan=None)
            step = math.dist(s.odom[:2], self.last[:2])
            if self.v <= 0.001:
                self.last = s.odom
            elif step >= 0.01:
                self.travelled, self.last = self.travelled + step, s.odom
            left = self.distance - self.travelled
            if left <= 0.005:
                self.terminal = 'lc_range_end'
                self._note('mission distance limit reached before confirming the goal')
                return self._goal_idle(self.terminal)
            if not self.pose_samples or self.pose_samples[-1][0] < s.t:
                self.pose_samples.append((s.t, s.odom))
            if s.scan is None:
                self.acquire_reason = 'waiting for fresh LiDAR'
                return self._goal_idle('no_scan')
            if self.path is not None:
                return self._change(s, dt)
            j = self.junction
            tight = abs(self.bend_seen) >= cfg.tight_bend
            # Ignore model-only V6 centres when maintaining the approach or exit.
            observed = s.lane if self._observed_frame(s, s.lane) else None
            lane, lane_t, self.source = self.choice.pick(
                s.t, observed, s.lane_t, s.edge, s.edge_t, tight)
            # A pair of classified paint boundaries directly measures the lane centre,
            # including when V6 supplies only an edge-based steering estimate.
            self.pair_reason = 'paint pair only used on straight approaches'
            if (self.bound_goal is not None and self.target_lane != self.idx
                    and abs(self.bend_seen) <= self.STRAIGHT):
                pair, self.pair_reason = self._paint_pair(s)
                if pair is not None:
                    lane, lane_t, self.source = pair, pair.frame_ns * 1e-9, 'paint_pair'
            self._remember(replace(s, lane=lane, lane_t=lane_t))
            pts = seen_path(self.memory, self.seen_t, s.odom, cfg.behind_m)
            lost = s.t - self.seen_t
            blind = self.travelled - self.seen_d
            if (len(pts) < 3 or lost > min(cfg.lost_s, cfg.vision_age_s)
                    or blind >= min(cfg.blind_m, self.SHIFT_BLIND_M)):
                if not self.waiting:
                    self.steady, self.prev_y = 0, None
                self.waiting, self.v = True, 0.0
            if self.waiting and (lost > cfg.vision_age_s / 2 or self.steady < cfg.resume_frames):
                self.acquire_reason = f'{self.pair_reason}; awaiting steady approach lane'
                return self._goal_idle('no_lane')
            self.waiting = False
            if tight:
                pts = geometry.offset(pts, math.copysign(cfg.corner_in_m, self.bend_seen))
            path = Polyline(pts)
            j.keep(s.odom, path, None)
            s0, e = path.project((0.0, 0.0), -0.3, 0.4)

            # --- what the camera and LiDAR say -----------------------------
            L = self.L
            since = self.lane_since  # exclude captures before this lane was acquired
            kinds = {k: L.kind(k, since) for k in ('left', 'right')}
            width, wsrc = lane_width(since)
            if isinstance(lane, _PaintPairLane):
                width, wsrc = lane.width, 'observed paint pair'
            measured = not wsrc.startswith('fixed')
            open_ = {k: kinds[k] == 'dashed' for k in kinds}
            veh_caps, gap = self._vehicle_caps(s, path, lim, any(open_.values()))
            if self.target_lane is None:
                self._acquire_lane(s, lane, width, measured)
                if self.target_lane is None:
                    self._note(f'acquiring approach: {self.acquire_reason}')
                    return self._goal_idle('lc_goal_acquire')

            # The goal is the adjacent measured lane, not a point from the map.
            want = self.target_lane - self.idx
            reserve = SHIFT_LEAD_M + CHANGE_LEN + ALIGN_M + SPEED ** 2 / (2 * lim.brake)
            room = min(self.SEARCH_M - self.travelled, left - reserve)
            if room <= .025 or self._stop_line_near(s):
                self.terminal = 'lc_no_room'
                self._note('no safe dashed crossing before search limit or stop line')
                return self._goal_idle(self.terminal)

            # --- may a change start now? ----------------------------------
            calm = (abs(self.bend_seen) <= self.STRAIGHT and not self.held and self._observed_frame(s, lane)
                    and self.travelled - self.lane_since_d >= self.SETTLE_M)
            if not measured:
                self._note('waiting for a live camera lane width')
            elif not calm:
                self._note('no change here (bend, stop line, lane not steady, or held)')
            elif self.blocked_since is not None and s.t - self.blocked_since >= self.BLOCKED_S:
                # Do not make an unplanned pass during a routed lane change.
                self._note('G3: waiting for clear approach')
                return self._goal_idle('lc_blocked')
            elif not open_[self.bound_goal]:
                self._note(f'{self.bound_goal} line is {kinds[self.bound_goal]}, waiting for dashed')
            elif not side_free(s.scan, path, self.bound_goal, width, SAFE_BACK_M, FRONT_M):
                self._note(f'{self.bound_goal} lane not free (LiDAR)')
            else:
                self._begin(s, self.bound_goal, CHANGE_LEN, 'change', width, lane)
                return self._change(s, dt)

            caps = {'cruise': lim.v_max, 'curve': curve_cap(lim, path, s0, self.v),
                    'lc_search': min(SPEED, stop_cap(lim, room - .02))}
            if lost > cfg.vision_age_s / 2:
                caps['no_lane'] = lim.v_max * cfg.lost_share
            caps['tight'] = cfg.tight_speed if tight else lim.v_max
            caps.update(veh_caps)
            if self.held:
                caps['hold'] = 0.0
            state = min(caps, key=caps.get)
            self.v = ramp(lim, self.v, caps[state], dt)
            bend = circle(path, s0 + lim.preview_s * self.v, 0.06)
            v, w = track(lim, path, self.v, bend)
            self.bend_seen += 0.3 * (bend - self.bend_seen)
            route = apply_all(s.odom, pts)
            info = {'d': round(self.travelled, 3), 'left': round(left, 3), 'offset': round(e, 3),
                    'bend': round(bend, 2), 'src': self.source,
                    'caps': {k: round(x, 3) for k, x in caps.items()},
                    'lc': {'idx': self.idx, 'want': want, 'L': kinds['left'], 'R': kinds['right'],
                           'target_idx': self.target_lane, 'goal_xy': None, 'goal_id': self.bound_goal_id,
                           'direction': self.bound_goal, 'goal_ready': False,
                           'shift_need_m': round(reserve, 3),
                           'width': round(width, 3), 'width_src': wsrc,
                           'gap': None if not math.isfinite(gap) else round(gap, 3),
                           'lead_v': None if not math.isfinite(self.lead.v) else round(self.lead.v, 3),
                           'search_left_m': round(room, 3),
                           'why': self.why}}
            return Command(v, w, state, 'vision', route, self.held, info)

    return VisionLaneChangeKeeper


def install_brain_side() -> None:
    from amode_drive import drivers, scenarios
    from amode_drive.junction import JunctionConfig
    from amode_drive.lanekeep import KeepConfig

    sc = scenarios._test(
        'VLC', 4, 'Camera-guided single lane change in the requested direction',
        'vision:T4', (('l1', 0.05), ('r2', 0.8)), signals='none', distance=6.0)
    scenarios.SCENARIOS['VLC'] = sc
    Keeper = _make_keeper_class()
    orig = drivers.keeper_for

    def keeper_for(sc, gate):
        if sc.key != 'VLC':
            return orig(sc, gate)
        return Keeper(sc.distance, KeepConfig(stop_at_line=False),
                      JunctionConfig(turn='', head=sc.head, gate=gate))

    drivers.keeper_for = keeper_for
    _log('scenario VLC added (direction only, confirmed visual handoff)')
