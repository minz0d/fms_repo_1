"""On-board G3 route coordinator inside the *one* PC brain process.

All planning geometry uses the print's lower left corner in metres. The
registered map pose and current odometry are distinct. No queued goal survives
loss of the arm, a localization reset or a terminal result.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from signal_v2.gate import EntryLight
import json
import math
import os
GUIDE_LINKS = os.environ.get('AMODE_G3_GUIDE_LINKS', '1') == '1'  # taped guide dashes on loop<->road links
STRAIGHT_HOLD = os.environ.get('AMODE_G3_STRAIGHT_HOLD', '1') == '1'
ROUTE02 = os.environ.get('AMODE_G3_ROUTE02', '1') == '1'  # c2.27u: lc2.25 straight/merge
COAST = os.environ.get('AMODE_G3_COAST', '1') == '1'  # lc2.23
STRAIGHT_KEEP = os.environ.get('AMODE_G3_STRAIGHT_KEEP', '1') == '1'  # c2.27k
TURN_HOLD = os.environ.get('AMODE_G3_TURN_HOLD', '1') == '1'  # lc2.24 A
TURN_EXIT = os.environ.get('AMODE_G3_TURN_EXIT', '1') == '1'  # lc2.25 F
ALIGN = os.environ.get('AMODE_G3_ALIGN', '1') == '1'  # c2.26 J
VLC_ODOM_DONE = os.environ.get('AMODE_G3_VLC_ODOM_DONE', '1') == '1'  # c2.26 M
VLC_RETRY = os.environ.get('AMODE_G3_VLC_RETRY', '1') == '1'  # lc2.25 G
CURB_ONLY = os.environ.get('AMODE_G3_CURB_ONLY', '1') == '1'  # lc2.24 D
WAIT_S = float(os.environ.get('AMODE_G3_WAIT_S', '8.0'))  # lc2.24 E
TURN_APPROACH_M = float(os.environ.get('AMODE_G3_TURN_APPROACH', '0.90'))  # lc2.24 E
SIGNAL_ON = os.environ.get('AMODE_G3_SIGNAL', '1') == '1'  # lc2.21: 0 = ignore signal heads (test only)
CURVE_KINDS = ('bend', 'enter', 'merge') if GUIDE_LINKS else ('bend',)
from pathlib import Path as FilePath
import time
from uuid import uuid4

import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

from amode_drive.brain import Command
from amode_drive.commands import MissionCommand
from amode_drive.follow import Limits, stop_cap, ramp, pursue
from amode_drive.geometry import Polyline, apply, apply_all, compose, inverse, wrap
from amode_drive.lidar import ahead_on_path
from amode_drive.ros.convert import path_msg, pose_of, stamp_s, yaw_of
from amode_drive.signals import STALE_S, GREEN
import amode_lane_change as lc
from g3_plan import YIELDS, plan
from amode_drive.linememory import LineMemory
from camera_road import Connector, observed_exit
from right_turns_z15 import BR, BL, EAST, WEST, QUARTER, RightTurn, forward, turn_windows
from west_approach_z16 import WestApproach
from north_entry_z18 import NorthEntry
import amode_live_turns as live_turns
from north_left_z26 import NorthLeft
from east_merge_z18 import EastStart
from station_z20 import identify, near_terminal, EndPaint, terminal_error, reserved_bay
from station_exit_z20 import short_exit, visual_stamp
from station_paint_z20 import StationPaint, MERGE_KEYS, WEST_MERGE, WEST_WINDOW, ENTRY_WINDOWS
from right_turns_z15 import quarter

from top_z25 import top_window, diagonal_edge
Z20 = os.environ.get('AMODE_G3_Z20', '1') == '1'
Z25 = os.environ.get('AMODE_G3_Z25', '1') == '1'


def stationary(reason='idle', **info):
    return Command(0., 0., reason, 'G3', [], False, info)


def as_msg(**fields):
    return String(data=json.dumps(fields, allow_nan=False))


TURN = ('V2L', 'V2R')
RETRY = os.environ.get('AMODE_G3_RETRY', '1') == '1'  # c2.27w
BLIND = os.environ.get('AMODE_G3_BLINDPATH', '1') == '1'  # c2.27x (c2.27z5 rename)
NOSTOP = os.environ.get('AMODE_G3_NOSTOP', '1') == '1'  # c2.27z6
DASHFIRST = os.environ.get('AMODE_G3_DASHFIRST', '1') == '1'  # c2.27z8
GUIDEFIT = os.environ.get('AMODE_G3_GUIDEFIT', '1') == '1'  # c2.27z9
MERGEARC = os.environ.get('AMODE_G3_MERGEARC', '1') == '1'  # c2.27z13
NOLIDAR = os.environ.get('AMODE_G3_NOLIDAR', '1') == '1'  # c2.27y
Z15 = os.environ.get('AMODE_G3_Z15', '1') == '1'
Z16 = Z15 and os.environ.get('AMODE_G3_Z16', '1') == '1'
Z18 = os.environ.get('AMODE_G3_Z18', '1') == '1'
Z19_WEST = os.environ.get('AMODE_G3_Z19_WEST', '1') == '1'
Z19_NORTH = os.environ.get('AMODE_G3_Z19_NORTH', '1') == '1'
PARK = os.environ.get('AMODE_G3_PARK', '1') == '1'  # c2.27z
BEND_SIDE = os.environ.get('AMODE_G3_BEND_SIDE', '1') == '1'  # c2.27z (c2.33, bl_in only)
# Depot bays (board m): centre, facing the aisle. f17_features D1-D4.
BAYS = {'D1': (.5825, .5725, 0.), 'D2': (.9775, .5725, math.pi),
        'D3': (.5825, .3825, 0.), 'D4': (.9775, .3825, math.pi)}
AISLE_X = .78
_SAFETY = ('guard', 'stale', 'odometry', 'odom', 'disarm', 'armed', 'cancel', 'new goal',
           'acknowledgement', 'invalid drive output', 'invalid planned side')
TURN_LIMIT_S = 60.


@dataclass(frozen=True, slots=True)
class Action:
    kind: str
    lane: str       # diagnostic label and signal head, not a road object
    side: int = 0


@dataclass(frozen=True, slots=True)
class Instructions:
    actions: tuple
    goal: tuple     # final stopping target frozen in wheel odometry
    click: tuple
    ends_on_bend: bool
    park: tuple = ()  # c2.27z: depot exit steps in wheel odometry, fixed at the click


def instructions(trip, graph, odom_from_board, click):
    """One-time compiler. No polyline, station, intermediate pose or radius survives."""
    actions = []
    for sec in trip.sections:
        kind = sec.kind
        if kind == 'link' and sec is trip.sections[0]:
            continue  # lc2.21: the robot already stands on this link; the road after it drives on
        if graph.lanes[sec.lane].road == 'loop_corner':
            kind = 'bend'
        elif kind == 'link':
            kind = 'merge' if sec.lane in YIELDS else 'enter'
        elif kind == 'road':
            continue
        if kind not in ('bend','enter','merge','straight','VLC',*TURN):
            raise ValueError('unsupported action')
        actions.append(Action(kind,sec.lane,sec.side))
    final_bend = graph.lanes[trip.sections[-1].lane].road == 'loop_corner'
    return Instructions(tuple(actions), compose(odom_from_board,trip.goal),
                        compose(odom_from_board,click), final_bend)



ROOT = FilePath(__file__).resolve().parent
FIELD = tuple(yaml.safe_load((ROOT/'overlay/print_board.yaml').read_text())['origin'])
BOARD = inverse(FIELD)


class Coordinator:
    def __init__(self, node):
        self.n = node
        self.g = node.full.graph
        if self.g.map_id != 'amode-g3':
            raise RuntimeError('Wrong road graph')
        self.events = node.create_publisher(String, '/amode/g3_event', 20)
        self.vision = node.create_publisher(String, '/amode/g3_vision_event', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route = node.create_publisher(Path, '/amode/g3_path', qos)
        node.create_subscription(TFMessage, '/tf', self.tf, qos_profile_sensor_data)
        node.create_subscription(PoseStamped, '/goal_pose', self.goal, 1)
        node.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.reset, 1)
        node.create_subscription(Bool, '/amode/arm', self.disarm, 5)
        node.create_subscription(String, '/amode/turn_guides', self.guides, 3)
        self.trip = self.task = self.board_odom = None
        self.z20_station = self.z20_origin = ''
        self.z20_stamp = self.z20_receipt = None
        self.z25_window = self.z25_frame = self.z25_rejected = None
        self.z25_hits = 0
        self.z20_ready = node.create_publisher(String,'/amode/g3_stations_ready',1)
        node.create_timer(.25, self.station_ready)
        node.create_subscription(PoseStamped,'/amode/g3_preview',self.station_preview,1)
        self.run_id = self.stage_id = self.mode = ''
        self.d = self.v = 0.
        self.last_goal_stamp = -math.inf
        self.seen = {}
        self.stamp = {}
        self.scan_need = 0
        self.scan_deadline = -math.inf
        self.scan_floor = -math.inf
        self.guard_doc = {}
        self.packet = {}
        self.guard_enabled_at = math.inf
        self.require_false = True
        self.reset_at = -math.inf
        self.lim = Limits(v_max=.075)
        self.odom_speed = math.inf
        self.had_signal = False
        self.lamp = EntryLight()
        self.north_left = None
        self.signal_at_line = self.signal_entry = False
        self.preview_lane = {'N':'x_n_e', 'W':'x_w_e', 'E':'x_e_w'}.get(os.getenv('G3_LIGHT_PREVIEW', '').upper())
        self.preview_check = None
        node.create_timer(.25, self.report_preview)
        node.get_logger().info(f'G3 READY | c2.27z26_signal | stations={Z20} | V2 TL-N/W/E GREEN x3 | top_filter={Z25} | z18={Z18} | west19={Z19_WEST} | north19={Z19_NORTH} | west left={Z16} | right turns={Z15} | NOLIDAR={NOLIDAR} | /goal_pose | disarmed = preview only | armed = fresh goal')

    def station_ready(self):
        now = self.n.now()
        armed = self.guard_doc.get('armed') if 0 <= now-self.seen.get('guard',-math.inf) < 1.2 else None
        if self.preview_lane and not self.trip:
            if armed is False and self.odom_speed <= .013 and self.n.pending is None:
                if not self.lamp.head:
                    self.lamp.select('preview-'+uuid4().hex, self.preview_lane, now)
            elif self.lamp.head:
                self.lamp.close()
        self.z20_ready.publish(as_msg(build='c2.27z26_signal',time=now,armed=armed,
            enabled=Z20, idle=bool(not self.trip and self.n.pending is None and self.odom_speed <= .018),
            localized=bool(not self.trip and self.board_odom is not None and now-self.reset_at >= 1.
                           and 0 <= now-self.seen.get('tf',-math.inf) <= .85)))

    def station_preview(self, msg):
        # This endpoint cannot change the controller state during a mission.
        stamp_ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if self.trip or self.n.pending is not None or self.guard_doc.get('armed') is not False:
            self.event('reject','preview requires idle and disarmed',goal_stamp_ns=stamp_ns)
            return
        self._goal(msg, preview_only=True)

    def report_preview(self):
        """Report live evidence for an initial lane change. Never start a mission."""
        if self.preview_check is None:
            return
        since, side = self.preview_check
        if self.trip or self.guard_doc.get('armed') is not False:
            self.preview_check = None
            return
        if time.monotonic() - since < 3.:
            return
        self.preview_check = None
        listener = lc._Listener.get()
        width, count = listener.width(since)
        kind = listener.kind(side, since)
        now = self.n.now()
        missing = self.health(now, False)
        for key, age in (('camera', .6), ('guides', .8)):
            if not missing and not 0 <= now-self.seen.get(key,-math.inf) <= age:
                missing = 'stale ' + key
        width_text = 'unknown' if width is None else f'{width*1000:.0f} mm'
        label = 'SEEN' if width is not None and kind == 'dashed' and not missing else 'WAIT'
        self.n.get_logger().info(
            f'G3 PAINT {label} | {side}={kind} | width={width_text} | samples={count}/3 | '
            f'{missing or "streams current"} | preview only')

    def event(self, event, text, **extra):
        extra.setdefault('goal_stamp_ns', self.z20_stamp)
        self.events.publish(as_msg(event=event, id=self.run_id, message=text,
                                   mode=self.mode, progress_m=round(self.d,3), **extra))
        log = self.n.get_logger()
        # rclpy associates one severity with each logging call site.
        message = f'G3 {event.upper()} | {text}'
        if event in ('reject', 'abort'):
            log.warning(message)
        else:
            log.info(message)

    def status(self):
        if not self.trip:
            return {}
        now = self.n.now()
        line_seen = self.mark.line is not None
        if self.lamp.head and self.task.kind in TURN and self.n.brain and self.n.goal_id == self.stage_id:
            line_seen = self.n.brain.junction.lines.line is not None
        return dict(bend_check=self.bend_check, route_id=self.run_id, stage_id=self.stage_id, mode=self.mode,
                    build='c2.27z26_signal', station=self.z20_station, station_from=self.z20_origin,
                    station_stop=self.z20_receipt, z15=Z15, z16=Z16, z18=Z18, west19=Z19_WEST, north19=Z19_NORTH, stage_lane=self.task.lane, no_lidar_obstacles=NOLIDAR,
                    odom_age_s=round(now-self.seen.get('odom', now), 3),
                    z25_filtered=self.z25_hits, z25_top_stage=self.z25_frame is not None,
                    lamp=self.lamp.info(), signal_at_line=self.signal_at_line,
                    **({'north_left': self.north_left.info} if self.north_left and not self.lamp.committed else {}),
                    scan_age_s=round(now-self.seen.get('scan', now), 3),
                    line_confirmed=line_seen, released=self.released is not None or self.lamp.committed,
                    action=self.task.kind, action_index=self.index, progress_m=round(self.d,3),
                    goal_odom=self.trip.goal, pose_odom=self.n.odom.latest,
                    goal_error_m=round(math.dist(self.n.odom.latest[:2],self.trip.goal[:2]),3))

    def remember(self, key, stamp, oldest, future=.17):
        now = self.n.now()
        if not -future <= now-stamp <= oldest or stamp <= self.stamp.get(key, -math.inf):
            return False
        self.seen[key], self.stamp[key] = now, stamp
        return True

    def tf(self, msg):
        if self.trip is not None:
            return
        for t in msg.transforms:
            if t.header.frame_id.strip('/') != 'map' or t.child_frame_id.strip('/') != 'odom':
                continue
            p, q = t.transform.translation, t.transform.rotation
            if not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)):
                continue
            # nav2 AMCL post-dates map -> odom by its configured 1 s tolerance.
            if not self.remember('tf', stamp_s(t.header.stamp), .45, 1.25):
                continue
            tr = compose(BOARD, (p.x, p.y, yaw_of(q)))
            self.board_odom = tr

    def reset(self, msg):
        self.preview_check = None
        self.reset_at = self.n.now()
        self.finish('pose reset')
        self.board_odom = None
        self.seen.pop('tf', None)
        self.show(None)

    def odom(self, msg):
        p = pose_of(msg.pose.pose)
        v = msg.twist.twist
        if not all(math.isfinite(x) for x in (*p, v.linear.x, v.linear.y, v.angular.z)):
            self.finish('invalid odometry')
            return False
        if not self.remember('odom', stamp_s(msg.header.stamp), .38):
            return False
        self.odom_speed = math.hypot(v.linear.x, v.linear.y) + abs(v.angular.z)*.08
        if self.trip and self.n.odom.latest:
            prev = self.n.odom.latest
            if math.dist(prev[:2], p[:2])>.075 or abs(wrap(p[2]-prev[2]))>.32:
                self.finish('odometry discontinuity')
        return True

    def scan_timeout(self):
        # Check in both callbacks so a late scan can't revive an expired trip.
        if self.trip and self.scan_need and (
                time.monotonic() >= self.scan_deadline or
                not 0 <= self.n.now()-self.seen.get('scan', -math.inf) <= .52):
            self.finish('invalid scan: recovery timeout')

    def scan(self, msg):
        self.scan_timeout()
        stamp = stamp_s(msg.header.stamp)
        wrong_frame = msg.header.frame_id.strip('/') != 'rplidar_link'
        valid = sum(msg.range_min < r < msg.range_max for r in msg.ranges)
        if wrong_frame or valid < 30:
            first = not self.scan_need
            if first:
                self.scan_deadline = time.monotonic() + .40
                self.scan_floor = self.stamp.get('scan', -math.inf)
            self.scan_need = 2
            if not wrong_frame and stamp <= self.n.now()+.17:
                self.scan_floor = max(self.scan_floor, stamp)
            if wrong_frame:
                self.finish('unexpected scan frame')
            elif self.trip:
                self.n.cmd.publish(Twist())
                self.v = 0.
                if self.n.brain is not None:
                    self.n.brain.v = 0.
                if first:
                    self.event('info', f'scan hold | valid={valid}/{len(msg.ranges)}')
                self.scan_timeout()
            return False
        if not self.scan_need:
            return self.remember('scan', stamp, .55)
        # Don't renew the last usable scan until two distinct fresh samples.
        if stamp <= self.scan_floor or not -.17 <= self.n.now()-stamp <= .25:
            return False
        self.scan_floor = stamp
        if self.scan_need == 2:
            self.scan_need = 1
            return False
        self.scan_timeout()
        if not self.remember('scan', stamp, .25):
            return False
        self.scan_need = 0
        if self.trip:
            self.event('info', f'scan recovered | valid={valid}/{len(msg.ranges)}')
        return True

    def camera(self, msg):
        return self.remember('camera', stamp_s(msg.header.stamp), .43)

    def guides(self, msg):
        try:
            doc = json.loads(msg.data)
            stamp = doc['frame_time_ns']*1e-9
            if self.remember('guides', stamp, .5):
                self.packet = doc
        except (ValueError, KeyError, TypeError):
            pass

    def disarm(self, msg):
        # A short disarm pulse can fall between two 2 Hz status messages.
        # Only the robot's acknowledgement may eventually enable a new goal.
        if not msg.data:
            self.require_false = True
            self.guard_enabled_at = math.inf
            self.finish('arm disabled')

    def guard(self, status):
        now = self.n.now()
        if status['armed'] is False:
            self.require_false = False
        if status['armed'] is True and (self.guard_doc.get('armed') is not True
                                         or now-self.seen.get('guard',-math.inf)>1.2):
            self.guard_enabled_at = now
        if not status['armed']:
            self.guard_enabled_at = math.inf
        self.guard_doc, self.seen['guard'] = status, now
        if self.trip and (not status['armed'] or (not NOLIDAR and status.get('front_blocked') is not False)):
            self.finish('guard disarmed or front blocked')

    def health(self, now, motion):
        if self.scan_need:
            return 'stale scan: waiting for two valid frames'
        limits = {'guard':1.2, 'odom':.30, 'scan':.52}
        if self.trip is None:
            limits['tf'] = .85
        if motion:
            limits.update(camera=.6, guides=.8)
        for key, limit in limits.items():
            if not 0. <= now-self.seen.get(key,-math.inf) <= limit:
                return f'stale {key}'
        if self.n.odom.latest is None or (self.trip is None and (self.board_odom is None or now-self.reset_at<1.)):
            return 'waiting for localization'
        if motion:
            if self.trip and self.z20_station and not -.17 <= now-self.stamp.get('odom',-math.inf) <= .30:
                return 'stale odometry sample'
            a = self.guard_doc
            if self.require_false:
                return 'wait for armed=false acknowledgement first'
            if a.get('armed') is not True or (not NOLIDAR and a.get('front_blocked') is not False):
                return 'guard not clear'
            if not 0 <= float(a.get('cmd_age_s', 99)) < .48:
                return 'command link stale'
            if not self.n.scan:
                return 'no scan points'
            if self.n.count_publishers('/amode/cmd_vel') != 1:
                return 'multiple or missing drive publishers'
            if self.n.count_publishers('/amode/guard_status') != 1 or self.n.count_publishers('/cmd_vel') != 1:
                return 'guard or motor publisher count changed'
        return ''

    def show(self, trip):
        pts = [] if trip is None else apply_all(FIELD, trip.path.points)
        self.route.publish(path_msg(pts,'map',self.n.get_clock().now().to_msg()))

    def goal(self, msg):
        self._goal(msg, preview_only=False)

    def _goal(self, msg, *, preview_only):
        self.preview_check = None
        now = self.n.now()
        stamp = stamp_s(msg.header.stamp)
        stamp_ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if stamp <= self.last_goal_stamp or not -.1 <= now-stamp <= 1.5:
            self.event('reject','old or duplicate goal',goal_stamp_ns=stamp_ns)
            return
        self.last_goal_stamp = stamp
        if self.trip is not None:
            self.finish('new click while active; wait for stop and click again')
            return
        self.run_id, self.d, self.mode = uuid4().hex, 0., ''
        self.z20_stamp, self.z20_receipt = stamp_ns, None
        self.z20_station = self.z20_origin = ''
        try:
            if msg.header.frame_id.strip('/') != 'map':
                raise ValueError('use RViz Fixed Frame = map')
            if preview_only and self.guard_doc.get('armed') is not False:
                raise ValueError('disarm before preview')
            armed = not preview_only and self.guard_doc.get('armed') is True
            issue = self.health(now, armed)
            if issue:
                raise ValueError(issue)
            if self.odom_speed>.018:
                raise ValueError('place robot at rest first')
            start = compose(self.board_odom, self.n.odom.latest)
            click = pose_of(msg.pose)
            raw_target = target = compose(BOARD, click)
            measured = start
            if Z20:
                if reserved_bay(target,BAYS):
                    raise ValueError('D1-D4 are departure bays only. Choose S1-S12.')
                self.z20_station, target = identify(self.g, raw_target)
                self.z20_origin, _ = identify(self.g, start, departure=True)
                if self.z20_station and self.z20_station == self.z20_origin:
                    if not near_terminal(start,target,self.z20_station):
                        raise ValueError('already near this stop, centre the robot and re-localize')
                    self.show(None)
                    self.event('arrived' if armed else 'preview',
                               self.z20_station+' already here, no motion',
                               station=self.z20_station, start=start, goal=target, click=click,
                               route=[], no_motion=True, error_m=math.dist(start[:2],target[:2]))
                    return
            park, bay = (), None
            if PARK:
                park, bay, start = self.c227z_depot(start)
            if bay:
                self.z20_origin = bay
            try:
                trip = plan(self.g, start, target, retry_left=bool(self.n.left_stop.proof))
            except ValueError as exc:
                why = str(exc)
                if self.z20_station and self.z20_origin in ('S3','S10') and (
                        'too close to crossing' in why or 'before turn stop line' in why):
                    raise ValueError(f'{self.z20_origin} too close to line. Disarm, place 2-3 cm upstream of station centre and relocalize.') from exc
                if self.z20_station and self.z20_origin=='S9' and 'straight after bend' in why:
                    raise ValueError('S9 is in the bend. Disarm, align on the bottom straight at S9 and relocalize.') from exc
                raise
            self.show(trip)
            label = ' -> '.join(f'{s.kind}/{s.lane}' for s in trip.sections)
            if park:
                label = f'park/{bay} exit -> ' + label
            text = (f'{trip.path.length:.2f} m | {label} | '
                    f'snap {100*math.dist(raw_target[:2],trip.goal[:2]):.1f} cm')
            if self.z20_station:
                if park:
                    text = 'road only '+text
                text = f'z26 {self.z20_origin or "road"} -> {self.z20_station} | '+text
            details = dict(start=start, goal=trip.goal, click=click, measured_start=measured,
                           station=self.z20_station, station_from=self.z20_origin,
                           route=[vars_from_section(s) for s in trip.sections])
            if not armed:
                if trip.sections and trip.sections[0].kind == 'VLC':
                    lc._Listener.get()
                    self.preview_check = (time.monotonic(),
                                          'left' if trip.sections[0].side > 0 else 'right')
                self.event('preview',text+' | disabled; re-click after arming',**details)
                return
            if stamp <= self.guard_enabled_at or self.n.now()-now > .25:
                raise ValueError('click again after fresh armed=true confirmation')
            # Drop the route object at the planning boundary. The preview is
            # one-way to RViz. No active stage has a handle to its centreline.
            try:  # c2.26 J: one initial-plan value: heading of the snapped start lane
                self.align_yaw = compose(inverse(self.board_odom), trip.path.at(0.))[2]
            except Exception:
                self.align_yaw = None
            try:  # c2.27z13: board x axis in odometry, from this click's localization
                self.axis_yaw = compose(inverse(self.board_odom), (0., 0., 0.))[2]
            except Exception:
                self.axis_yaw = None
            try:  # c2.27z14: start of the bottom-left corner, frozen in odometry like the goal
                self.bl_corner = compose(inverse(self.board_odom), (.58, .1375, 0.))[:2]
            except Exception:
                self.bl_corner = None
            self.turn_windows = turn_windows(inverse(self.board_odom)) if Z15 else {}
            self.z15_retry = self.z15_outlet = None
            self.north_token = self.north_retry = None
            self.coast = self.best_path = self.keep = self.vlc_retry = None
            self.retry_n = 0
            self.trip = instructions(trip,self.g,inverse(self.board_odom),raw_target)
            # A frozen line can only cap speed. A fresh camera line is required for entry.
            self.light_bars = {line.signal: apply(inverse(self.board_odom),
                tuple((a+b)*.5 for a,b in zip(*line.ends))) for line in self.g.stop_lines
                if line.signal in ('TL-N','TL-W','TL-E')}
            self.z25_window = (top_window(trip.sections, self.trip.actions, inverse(self.board_odom),
                                          bool(park)) if Z25 else None)
            details['top_filter_stage'] = self.z25_window[0] if self.z25_window else None
            self.z20_windows = {}
            if self.z20_station and Z15:
                inv = inverse(self.board_odom)
                self.z20_windows = {k:compose(inv,p) for k,p in ENTRY_WINDOWS.items()}
                if self.z20_origin == 'S1':
                    self.turn_windows[WEST_MERGE] = compose(inv,WEST_WINDOW)
            if park:
                self.trip = replace(self.trip, actions=(Action('park', bay),)+self.trip.actions,
                                    park=park)
                self.park_i = 0
            self.board_odom = None
            self.seen.pop('tf', None)
            self.had_signal = self.n.heads_t > -math.inf
            self.lamp.new_goal()
            self.started = self.progress_at = self.last_tick = now
            self.last_progress = self.v = 0.
            self.last_odom = self.n.odom.latest
            self.bad_since = None
            self.index = 0
            self.event('start', text, **details)
            self.switch(now)
        except Exception as exc:
            if self.trip:
                self.finish(str(exc))
            else:
                self.show(None)
                self.event('reject',str(exc))

    def signal(self):
        return 'TL-' + self.task.lane.split('_')[1].upper()

    def switch(self, now):
        self.task = (self.trip.actions[self.index] if self.index < len(self.trip.actions)
                     else Action('finish','goal'))
        kind = self.task.kind
        self.mode = kind if kind in (*TURN, 'VLC') else 'G3'
        self.stage_id = uuid4().hex
        self.signal_at_line = self.signal_entry = False
        self.signal_recheck_turn = False
        self.lamp.select(self.stage_id, self.task.lane, now)
        self.north_left = (NorthLeft(self.stage_id,now) if live_turns.LEFT3 and kind == 'V2L'
                           and self.task.lane == 'x_n_e' and self.lamp.head == 'TL-N' else None)
        if self.lamp.head and not (kind == 'straight' or kind in TURN):
            raise ValueError('invalid signal approach')
        self.light_bar = self.light_bars.get(self.lamp.head)
        if self.lamp.head:
            self.event('info', f'V2 {self.lamp.head} active for {self.task.lane} | green x3 required')
        self.z25_frame = (self.z25_window[1] if self.z25_window and
                          self.z25_window[0] == (self.index, kind, self.task.lane) else None)
        self.z25_rejected = None
        self.z25_hits = 0
        self.stage_start = self.progress_at = now
        self.last_progress = self.stage_d = self.d
        self.stage_yaw = self.n.odom.latest[2]
        # Never let a previous turn, goal or retry seed a new turn.
        key = self.task.lane
        prev = self.trip.actions[self.index-1].lane if self.index else None
        self.z19_west = (Z19_WEST and kind == 'V2L' and key == 'x_w_n' and prev == WEST
                         and self.trip.actions[0].lane == 'D2')
        self.z19_north = (Z19_NORTH and kind == 'V2L' and key == 'x_n_e' and prev == 'turn_top_to_n'
                          and self.index >= 2 and self.trip.actions[self.index-2].lane == 'tl_in')
        self.z19_delay = self.z19_reported = False
        self.z20_short_axis = None
        if (self.z20_station and self.index == 0 and kind in TURN and
                (self.z20_origin,key) in (('S6','x_n_e'),('S6','x_n_w'),('S10','x_e_n'))):
            from short_right_z20 import Approach
            self.z20_short_axis = Approach(self.stage_id, now)
        self.z20_west = bool(self.z20_station and kind == 'V2L' and key == 'x_w_n'
                             and (prev == WEST or self.index == 0))
        self.north = None
        nxt = self.trip.actions[self.index+1] if self.index+1 < len(self.trip.actions) else None
        if Z18 and self.axis_yaw is not None:
            south = wrap(self.axis_yaw-QUARTER)
            if (key == 'turn_top_to_n' and kind == 'enter' and nxt
                    and nxt.kind == 'V2L' and nxt.lane == 'x_n_e'
                    and abs(wrap(self.stage_yaw-self.axis_yaw)) <= math.radians(26)):
                self.north = NorthEntry(self.stage_id, now, south)
            elif (self.z20_station and self.z20_origin == 'S6' and self.index == 0
                  and kind == 'V2L' and key == 'x_n_e' and abs(wrap(self.stage_yaw-south)) <= math.radians(20)):
                self.north = NorthEntry(self.stage_id, now, south)
            elif (kind == 'V2L' and key == 'x_n_e' and prev == 'turn_top_to_n'
                  and self.north_token == self.index):
                self.north = NorthEntry(self.stage_id, now, south)
        self.rt = None
        self.z15_join = None
        self.z15_straight = Z15 and key == 'x_w_e' and prev == WEST
        self.z15_bottom = Z15 and kind == 'finish' and prev == BR
        if Z15 and kind in CURVE_KINDS and key in self.turn_windows and not (key == BL and prev in BAYS):
            self.rt = RightTurn(key, self.turn_windows[key], self.stage_id, now)
        elif self.z15_bottom:
            self.rt = RightTurn('bottom', self.turn_windows[BL], self.stage_id, now)
        self.east_start = (EastStart() if Z18 and self.index == 0 and self.rt
                           and kind == 'merge' and self.rt.key == EAST
                           and -.25 <= self.rt.position(self.n.odom.latest)[0] <= -.06
                           else None)
        if Z15 and (self.rt or self.z15_straight or prev in self.turn_windows):
            self.best_path = self.keep = self.coast = None
        self.z15_cap = math.inf
        self.z20_paint = self.z20_in = None
        self.z20_station_line = self.z20_entry_lock = self.z20_tangent = None
        self.z20_near_cap = math.inf
        self.z20_eyes = self.z20_receipt = None
        self.z20_end = None
        self.z20_seen = None
        self.z20_stop_confirm = False
        if self.z20_station:
            # No crossing may revive a camera arc collected before the intersection.
            if kind in TURN or (self.index and self.trip.actions[self.index-1].kind in TURN):
                self.best_path = self.keep = self.coast = None
            if (self.index == 0 and self.z20_origin in ('S1','S3','S4') and kind == 'merge'
                    and self.rt and key in MERGE_KEYS and -.335 < self.rt.position(self.n.odom.latest)[0] < -.035):
                self.z20_paint = StationPaint(self.rt)
            if (self.index == 0 and self.z20_origin in ('S5','S7') and kind == 'enter'
                    and key in self.z20_windows):
                self.z20_in = StationPaint(RightTurn(key, self.z20_windows[key], self.stage_id, now))
            if (kind == 'finish' or (kind == 'straight' and self.index == len(self.trip.actions)-1)):
                self.z20_end = EndPaint(self.z20_station,self.trip.goal,self.stage_id,now)
        self.v = 0.
        self.n.pending_goal_id = self.stage_id
        self.n.last = None
        self.bend_obs, self.bend_stamp = None, -math.inf
        self.arc_ref, self.dash_stamp = None, -math.inf
        self.arc_strong, self.pair_by = None, ''
        self.hold = None
        self.west_approach = None
        # Consume a measured outlet exactly once, before the V2L camera restarts.
        # A retry, a different turn or a start on w_eb has no such handoff.
        if (Z16 and kind == 'V2L' and prev == WEST and key == 'x_w_n'
                and self.z15_outlet is not None):
            token, end, stamp, distance = self.z15_outlet
            self.z15_outlet = None
            if token == self.index and 0 <= now-stamp < .35 and 0 <= self.d-distance < .01:
                self.west_approach = WestApproach(self.stage_id, end, now, self.n.odom.latest)
                self.west_noted = False
        if self.z15_straight and self.z15_outlet:
            token, end, stamp, distance = self.z15_outlet
            if token == self.index and now-stamp < .35 and self.d-distance < .01:
                self.hold, self.hold_d = end, distance
                self.stage_yaw = end[2]
            self.z15_outlet = None
        self.outer_t, self.outer_stamp, self.bend_check = -math.inf, -math.inf, ''
        self.link = Connector(self.stage_id, now)
        self.exit_count = 0
        self.exit_stamp = self.line_stamp = -math.inf
        self.mark = LineMemory()
        self.wait_since = self.gate_since = self.released = None
        self.nearest = math.inf
        self.clear_lane = False
        self.last_source = None
        if lc._Listener._one:
            lc._Listener._one.goal_ref = (None, None)
        if self.mode == 'VLC':
            if self.task.side not in (-1,1):
                raise ValueError('invalid planned side')
            direction = 'left' if self.task.side > 0 else 'right'
            lc._Listener.get().goal_ref = (self.stage_id, direction)
        doc = as_msg(cmd='start',scenario=self.mode,goal_id=self.stage_id,
                     z18_north=self.north is not None, z19_west=self.z19_west, z20_west=self.z20_west,
                     z20_short=self.z20_short_axis is not None,
                     z20_outlet=bool(self.z20_station in ('S6','S10') and kind == 'enter'
                                     and self.index == len(self.trip.actions)-1),
                     z20_bar=bool(self.z20_paint or (self.z20_end and self.z20_end.reference)),
                     sw_left=self.task.lane=='x_n_e')
        self.n.pending = MissionCommand('start', name=self.mode)
        self.vision.publish(doc)
        self.event('stage',f'{kind} {self.task.lane}',stage_id=self.stage_id)

    def advance(self,s):
        if self.lamp.head and not self.lamp.committed:
            self.v = self.n.brain.v = 0.
            return stationary('signal_need_entry', head=self.lamp.head)
        # A confirmed exit can carry the first few camera ticks on the SAME
        # straight. Never carry wheel commands or turn curvature into a new stage.
        old = self.rt
        before = self.n.last
        self.event('info', f'{self.task.kind} confirmed by vision')
        self.index += 1
        self.switch(s.t)
        if (old and self.rt and (old.key, self.rt.key) in
                ((EAST, BR), (BR, BL), (BL, WEST), (BR, 'bottom'))
                and before and before.v > 0 and before.route_odom
                and before.source in ('stopline_arc', 'camera_arc_'+old.key)
                and math.dist(s.odom[:2], self.trip.goal[:2]) > .12):
            line = Polyline(before.route_odom)
            at, side = line.project(s.odom[:2])
            end = line.at(line.length)
            if (.024 < line.length-at < .09 and abs(side) < .035
                    and abs(wrap(end[2]-s.odom[2])) < .14
                    and abs(wrap(end[2]-self.rt.ref[2])) < .15):
                self.z15_join = (s.t, self.d, before.route_odom)
                self.z15_dt = .05
                self.v = min(.025, before.v)
                cmd = self.z15_track(s, before.route_odom, 'camera_exit_join', .025)
                if cmd is not None:
                    return cmd
        return stationary('handoff')

    def finish(self, reason, arrived=False):
        if self.trip is None:
            return
        self.n.cmd.publish(Twist())
        self.n.pending = MissionCommand('cancel')
        self.lamp.close()
        self.n.pending_goal_id = None
        self.n.last = None
        if lc._Listener._one:
            lc._Listener._one.goal_ref = (None,None)
        self.vision.publish(as_msg(cmd='cancel'))
        pose = self.n.odom.latest
        err = math.dist(pose[:2],self.trip.goal[:2])
        click = math.dist(pose[:2],self.trip.click[:2])
        self.trip = self.task = None
        self.event('arrived' if arrived else 'abort',
                   f'{reason} | odom goal {100*err:.1f} cm, click {100*click:.1f} cm',
                   pose_odom=pose, error_m=err, click_error_m=click,
                   station=self.z20_station, station_from=self.z20_origin,
                   station_stop=self.z20_receipt)
        self.mode = ''
        self.v = 0.

    def c227x_blind(self, s, why):
        """c2.27x: no camera path now. Keep driving on the last good camera path
        of this run (odometry frame), extended by its own end curvature."""
        b = getattr(self, 'best_path', None)
        if self.z20_station and b and b[2] < self.stage_start:
            return None
        if self.rt and b and (s.t-b[2] > 3.0 or self.d-self.z15_best_d > .085
                              or not forward(b[1], s.odom)):
            return None
        kind = self.task.kind if self.task else ''
        if (not BLIND or b is None or b[0] is not self.trip
                or kind not in (*CURVE_KINDS, 'finish', 'straight')
                or (kind == 'straight' and self.hold is None)):
            return None
        try:
            local = Polyline(apply_all(inverse(s.odom), b[1]))
        except ValueError:
            return None
        at, _ = local.project((0., 0.))
        pts = local.slice(max(0., at-.02), local.length, .02) if local.length-at > .02 else []
        if len(pts) < 2:
            pts = [local.at(local.length-.02)[:2], local.at(local.length)[:2]]
        tail = Polyline(pts) if math.dist(pts[0], pts[-1]) > 1e-3 else local
        L = tail.length
        x, y, h = tail.at(L)
        k = 0.
        if kind in CURVE_KINDS and L >= .08:
            k = wrap(tail.at(L)[2] - tail.at(L-.08)[2]) / .08
            k = max(-1/.20, min(1/.20, k))
        ext = list(tail.points)
        if self.rt and L < .075:
            return None
        for _ in range(0 if self.rt else 30):
            turned = wrap(s.odom[2] + h - self.stage_yaw)
            if abs(turned) >= math.pi/2:
                k = 0.
            h += k*.02
            x, y = x + .02*math.cos(h), y + .02*math.sin(h)
            ext.append((x, y))
        path = Polyline(ext)
        lim = self.lim
        if self.rt:
            look = min(.12, L-.02)
            lim = replace(lim, look_min=look, look_max=look)
        v, w = pursue(lim, path, .03)
        if self.rt and w > .14 and self.rt.key != 'bottom':
            return None
        if getattr(self, 'blind_note', None) != self.stage_id:
            self.blind_note = self.stage_id
            self.event('info', f'c2.27x blind: {why} | following this run\'s last camera path ({b[3]}, {s.t-b[2]:.1f} s ago)')
        out = Command(v, w, 'blind', 'camera_blind', apply_all(s.odom, path.points), False,
                      dict(src='camera_blind', why=why, blind_age_s=round(s.t-b[2], 2)))
        keep, self.coasting = self.wait_since, True
        try:
            return self.checked(s, out, .03, getattr(self, 'coast_dt', .05), 'camera_blind')
        finally:
            self.coasting = False
            self.wait_since = None

    def c227z_depot(self, start):
        """Called once at the click. A start in a depot bay facing the aisle becomes
        an exit to the bottom lane by two arcs (no turn on the spot); the road plan
        starts where the exit ends."""
        bay = next((k for k, (x, y, yaw) in BAYS.items()
                    if abs(start[0]-x) <= .11 and abs(start[1]-y) <= .10), None)
        if bay is None:
            return (), None, start
        bx, by, byaw = BAYS[bay]
        if abs(wrap(start[2]-byaw)) > math.radians(25):
            raise ValueError(f'park {bay}: face the centre aisle (within 25 deg)')
        sg = 1. if byaw == 0. else -1.  # +x for D1/D3, -x for D2/D4
        xs, ys = start[:2]
        lane_y = .138
        r = .15 if ys > .48 else .12
        r1 = min(r, sg*(AISLE_X-xs))
        if self.z20_station and bay in ('D3','D4') and ys-r1-lane_y < .10:
            # Allocate the 2nd arc its minimum before drawing the 1st.
            r1 = min(r1, ys-lane_y-.10)
        r2 = min(r, ys-r1-lane_y)
        if min(r1,r2) < .10-1e-9:
            raise ValueError(f'park {bay}: no room for the exit arcs (r1={r1:.3f}, r2={r2:.3f} m)')
        x1 = AISLE_X - sg*r1
        pts = [(xs, ys), (x1, ys)]
        cy = ys - r1  # first arc: from facing the aisle to facing south
        pts += [(x1 + sg*r1*math.cos(math.pi/2 - k*math.pi/24), cy + r1*math.sin(math.pi/2 - k*math.pi/24))
                for k in range(1, 13)]
        pts.append((AISLE_X, lane_y + r2))
        cx2, cy2 = AISLE_X - r2, lane_y + r2  # second arc: right turn to face west
        pts += [(cx2 + r2*math.cos(-k*math.pi/24), cy2 + r2*math.sin(-k*math.pi/24))
                for k in range(1, 13)]
        ex = AISLE_X - r2
        pts += [(ex - .02*i, lane_y) for i in (1, 2)]
        path = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i-1]) > 1e-4]
        odom = inverse(self.board_odom)
        steps = (('path', tuple(apply(odom, p) for p in path)),)
        road = (ex - .04, lane_y, math.pi)
        self.event('info', f'park {bay}: two-arc exit (r1={r1:.2f} m, r2={r2:.2f} m), no turn on the spot')
        return steps, bay, road

    def c227z_park(self, s, dt):
        """Depot exit on the odometry path fixed at the click (no lane paint there)."""
        steps = self.trip.park
        i = getattr(self, 'park_i', 0)
        if i >= len(steps):
            self.event('info', 'park: depot exit done, camera driving from the bottom lane')
            self.index += 1
            self.switch(s.t)
            return stationary('handoff')
        kind, arg = steps[i]
        if kind == 'turn':
            err = wrap(arg - s.odom[2])
            if abs(err) < math.radians(3):
                self.park_i = i+1
                self.v = self.n.brain.v = 0.
                return stationary('park_turned')
            w = math.copysign(min(.6, max(.25, 1.5*abs(err))), err)
            self.progress_at = s.t
            return Command(0., w, 'park_turn', 'park', [], False,
                           dict(src='park', park_step=i, yaw_err_deg=round(math.degrees(err), 1)))
        local = Polyline(apply_all(inverse(s.odom), arg))
        lo = getattr(self, 'park_at', (None, 0.))
        lo = lo[1] if lo[0] == (id(self.trip), i) else 0.
        at, off = local.project((0., 0.), max(0., lo-.05), lo+.25)  # c2.27z3: never jump back
        self.park_at = ((id(self.trip), i), at)
        remaining = local.length-at
        if remaining < .008:
            self.park_i = i+1
            self.v = self.n.brain.v = 0.
            return stationary('park_step')
        if abs(off) > .05 and getattr(self, 'park_off_note', None) != (id(self.trip), i):
            self.park_off_note = (id(self.trip), i)
            self.event('info', f'park: {abs(off)*100:.1f} cm off the exit path, steering back')
        local = Polyline(local.slice(max(0., at-.02), local.length, .01))  # c2.27z3
        remaining = local.length-.02
        v = min(.035, ramp(self.lim, self.v, .035, dt))
        lim = replace(self.lim, look_min=min(self.lim.look_min, max(remaining, .02)),
                      look_max=min(self.lim.look_max, max(remaining, .02)))
        v, w = pursue(lim, local, v)
        self.v = self.n.brain.v = v
        return Command(v, w, 'park', 'park', list(arg), False,
                       dict(src='park', park_step=i, remaining_m=round(remaining, 3)))

    def bend_side(self, s, out, src, cap):
        """c2.33: in a corner without a camera arc, keep the lane chosen at the corner start.
        The divider dashes this camera sees decide the side; nothing from the map."""
        f = self.packet.get('road') or {}
        t = f.get('ns', 0)*1e-9
        if (f.get('goal_id') != self.stage_id or t < self.stage_start or not 0 <= s.t-t < .3
                or not out.route_odom or len(out.route_odom) < 3):
            return out, src, cap
        inv = inverse(s.odom)
        path = [apply(inv, q) for q in out.route_odom]
        def path_y(x):
            near = [(abs(px-x), py) for px, py in path if -.05 < px < .50]
            near.sort()
            return near[0][1] if near and near[0][0] < .05 else None
        votes = []
        for a, b, dx, dy in f.get('dashes', ()):
            if not (dx or dy):
                continue
            x, y = apply(inv, apply(f['pose'], (a, b)))
            if .06 < x < .35:
                py = path_y(x)
                lane2 = self.lane2_now()
                if py is not None and (0. if lane2 else .04) <= abs(y-py) < .17:
                    votes.append(y-py)
        side = getattr(self, 'bend_div', None)
        if (side is None or side[0] != self.stage_id) and self.lane2_now():
            # c2.27z4/z7: bl_in and left_in_* are lane 2, whose divider is on the left.
            side = self.bend_div = (self.stage_id, 1)
            self.event('info', f'{self.task.kind} {self.task.lane}: lane 2, divider dashes kept on the left at 9.75 cm')
        if side is None or side[0] != self.stage_id:
            if self.d - self.stage_d > .25 or len(votes) < 2:
                return out, src, cap
            if not (all(v > 0 for v in votes) or all(v < 0 for v in votes)):
                return out, src, cap
            sg = 1 if votes[0] > 0 else -1
            prev = getattr(self, 'bend_div_c', None)
            if prev and prev[0] == self.stage_id and prev[1] == sg and t > prev[2]:
                self.bend_div = (self.stage_id, sg)
                self.event('info', f'corner lane kept: divider dashes on the {"left" if sg > 0 else "right"}')
            else:
                self.bend_div_c = (self.stage_id, sg, t)
            return out, src, cap
        sg = side[1]
        # c2.27z7: dashes on the wrong side OR closer than 5.5 cm to the path both mean the
        # path is not centred in the kept lane. Move it so the median dash sits 9.75 cm on
        # the kept side (old z4 sign moved it toward the dashes).
        wrong = [v for v in votes if v*sg < .055]
        if len(wrong) < 2 or len(wrong) <= len(votes)//2:
            return out, src, cap
        med = sorted(wrong)[len(wrong)//2]
        k = med - sg*.0975
        k = max(-.26, min(.26, k))
        shifted = []
        for i, (px, py) in enumerate(path):
            qx, qy = path[min(i+1, len(path)-1)] if i+1 < len(path) else path[i]
            ox, oy = path[i-1] if i > 0 else path[i]
            hx, hy = (qx-ox, qy-oy) if (qx, qy) != (ox, oy) else (1., 0.)
            n = math.hypot(hx, hy)
            shifted.append((px - k*hy/n, py + k*hx/n))
        v, w = pursue(self.lim, Polyline(shifted), min(out.v, .03))
        if getattr(self, 'bend_side_note', None) != self.stage_id:
            self.bend_side_note = self.stage_id
            self.event('info', f'lane 2 keep: dashes {med*100:+.1f} cm from the path, path moved {abs(k)*100:.0f} cm right')
        out = replace(out, v=v, w=w, route_odom=apply_all(s.odom, shifted))
        return out, 'camera_bend_side', min(cap, .03)

    def guide_follow(self, s, dt):
        """c2.27z10: keep the first good guide arc of this stage in odometry and follow it
        to its end; a new fit within 6 cm of it refreshes it."""
        lock = getattr(self, 'gfit_lock', None)
        fresh = self.guide_fit(s, dt, build_only=True)
        if (fresh is None and self.z20_in and self.z20_entry_lock
                and (lock is None or lock[0] != self.stage_id)):
            stamp,point = self.z20_entry_lock
            room, side = apply(inverse(s.odom), point)
            heading = self.z20_in.rt.ref[2]
            if (0 <= s.t-stamp <= .45 and .015 < room < .29 and abs(side)<.046
                    and abs(wrap(heading-s.odom[2])) <= .21):
                fresh = quarter((*point,heading),.20)
                self.event('info', 'z20 entry: three fresh frames of the outer guide')
        if fresh is not None:
            if lock is None or lock[0] != self.stage_id:
                lock = self.gfit_lock = (self.stage_id, fresh)
            else:
                old = Polyline(apply_all(inverse(s.odom), lock[1]))
                near = [abs(old.project(q)[1]) for q in apply_all(inverse(s.odom), fresh)[1:6]]
                if near and max(near) < .06:
                    lock = self.gfit_lock = (self.stage_id, fresh)
        if lock is None or lock[0] != self.stage_id:
            return None
        local = Polyline(apply_all(inverse(s.odom), lock[1]))
        at, off = local.project((0., 0.))
        if self.north is not None:
            # The final .20 m is pursuit preview. Reaching the stop bar before
            # V2L sees it would leave no approach distance to confirm the stripe.
            self.north_token = self.index+1
            left = local.length-at
            err = abs(wrap(s.odom[2]-self.north.south))
            stripe = self.north.observe(s, self.packet)
            seen = stripe is not None and abs(wrap(s.odom[2]-stripe[2])) <= math.radians(21)
            if (left <= .302 and abs(off) < .055 and err <= math.radians(24)
                    and (seen or (left <= .204 and err <= math.radians(14)))):
                self.event('info', f'z18 north handoff | divider={seen} left={left:.3f} '
                           f'axis_error={math.degrees(err):.1f} deg')
                return self.advance(s)
        if local.length - at < .04:
            turned = abs(wrap(s.odom[2] - self.stage_yaw))
            if self.task.kind == 'enter' and math.radians(69) <= turned <= math.radians(112):
                # c2.27z11: the held camera arc is driven and the turn is done: link complete.
                self.event('info', f'c2.27z11 enter done: held guide arc driven, turned {math.degrees(turned):.0f} deg')
                return self.advance(s)
            return None  # arc driven; outlet check / camera lane take over
        local = Polyline(local.slice(max(0., at-.02), local.length, .01))
        v = min(.035, ramp(self.lim, self.v, .035, dt))
        lim = replace(self.lim, look_min=min(self.lim.look_min, local.length-.02),
                      look_max=min(self.lim.look_max, local.length-.02))
        v, w = pursue(lim, local, v)
        out = Command(v, w, 'guide_fit', 'camera_guide_fit', list(lock[1]), False,
                      dict(src='camera_guide_fit', off_m=round(off, 3), left_m=round(local.length, 3)))
        return self.checked(s, out, .035, dt, 'camera_guide_fit')

    def merge_follow(self, s, dt, observed_line=None):
        """The camera-confirmed yield line (held in odometry) is
        where the right-turn arc starts; the robot's own stopped position gives the lane
        centre. Drive the lane-centre arc (r 0.2475, 90 deg) and a short straight once."""
        arc = getattr(self, 'marc', None)
        if arc is None or arc[0] != self.stage_id:
            line = self.mark.line if self.mark.line is not None else observed_line
            if line is None:
                return None
            if (self.z20_tangent is not None and self.released is not None
                    and math.dist(self.z20_tangent,line) <= .054):
                line = self.z20_tangent
            h = s.odom[2]
            ax = getattr(self, 'axis_yaw', None)
            if ax is not None:
                snap = ax + round(wrap(h - ax)/(math.pi/2))*(math.pi/2)
                if abs(wrap(snap - h)) <= math.radians(15):
                    h = snap
            ux, uy = math.cos(h), math.sin(h)
            px, py = s.odom[:2]
            along = (line[0]-px)*ux + (line[1]-py)*uy
            if not -.05 <= along <= .30:
                return None
            sx, sy = px + along*ux, py + along*uy
            r = .2475
            cx, cy = sx + r*uy, sy - r*ux          # centre on the right
            a0 = h + math.pi/2
            pts = [(px, py)] if along > .02 else []
            pts += [(cx + r*math.cos(a0 - math.radians(5)*k), cy + r*math.sin(a0 - math.radians(5)*k))
                    for k in range(19)]
            ex, ey = pts[-1]
            e = h - math.pi/2
            # Only 18.75 cm to the lower-right bend after the east merge.
            # At the north merge a goal may follow immediately on top_in_c.
            nxt = self.trip.actions[self.index + 1:self.index + 2]
            short = self.rt and (self.rt.key != EAST or (nxt and nxt[0].lane == BR))
            pts += [(ex + .03*i*math.cos(e), ey + .03*i*math.sin(e)) for i in range(1, 5 if short else 9)]
            arc = self.marc = (self.stage_id, pts, h)
            self.event('info', f'c2.27z13 merge: arc held from the camera yield line {along*100:.0f} cm ahead, '
                               f'heading {math.degrees(wrap(h - s.odom[2])):+.0f} deg to the road axis')
        _, pts, h = arc
        local = Polyline(apply_all(inverse(s.odom), pts))
        at, off = local.project((0., 0.))
        if local.length - at < .04 or abs(off) > .12:
            turned = abs(wrap(s.odom[2] - h))
            if local.length - at < .04 and math.radians(69) <= turned <= math.radians(112):
                self.event('info', f'c2.27z13 merge done: held arc driven, turned {math.degrees(turned):.0f} deg')
                return self.advance(s)
            return None
        local = Polyline(local.slice(max(0., at-.02), local.length, .01))
        v = min(.035, ramp(self.lim, self.v, .035, dt))
        lim = replace(self.lim, look_min=min(self.lim.look_min, local.length-.02),
                      look_max=min(self.lim.look_max, local.length-.02))
        v, w = pursue(lim, local, v)
        out = Command(v, w, 'merge_arc', 'stopline_arc', list(pts), False,
                      dict(src='stopline_arc', off_m=round(off, 3), left_m=round(local.length, 3)))
        return self.checked(s, out, .035, dt, 'stopline_arc')

    def guide_fit(self, s, dt, build_only=False):
        """c2.27z9: right-turn entry link. Fit a circle to >=3 guide dashes on the right in
        the newest frame and drive the lane-centre arc (9.75 cm inside/outside that dash arc)."""
        f = self.packet.get('road') or {}
        t = f.get('ns', 0)*1e-9
        west = self.rt and self.rt.key == WEST
        if (self.z20_station or self.north is not None) and (f.get('goal_id') != self.stage_id or t < self.stage_start):
            return None
        if west and not self.rt.frame(f, s.t):
            return None
        if f.get('pose') is None or not 0 <= s.t-t < .4:
            return None
        inv = inverse(s.odom)
        pts = []
        for a, b, *_ in f.get('dashes', ()):
            x, y = apply(inv, apply(f['pose'], (a, b)))
            if .05 < x < .60 and -.45 < y < .05:  # c2.27z10: near marks only
                if all(math.dist((x, y), q) >= .04 for q in pts):
                    pts.append((x, y))
        if len(pts) < 3:
            return None
        pts.sort(key=lambda q: math.hypot(*q))
        pts = pts[:16]
        best = None
        n = len(pts)
        for i in range(n):
            for j in range(i+1, n):
                for k in range(j+1, n):
                    (x1, y1), (x2, y2), (x3, y3) = pts[i], pts[j], pts[k]
                    d = 2*(x1*(y2-y3) + x2*(y3-y1) + x3*(y1-y2))
                    if abs(d) < 1e-6:
                        continue
                    a1, a2, a3 = x1*x1+y1*y1, x2*x2+y2*y2, x3*x3+y3*y3
                    cx = (a1*(y2-y3) + a2*(y3-y1) + a3*(y1-y2))/d
                    cy = (a1*(x3-x2) + a2*(x1-x3) + a3*(x2-x1))/d
                    r = math.hypot(x1-cx, y1-cy)
                    if not (.10 <= r <= .42 and cy < -.05):
                        continue
                    inl = [q for q in pts if abs(math.dist(q, (cx, cy))-r) < .015]
                    if len(inl) < 3:
                        continue
                    if max(math.dist(a, b) for a in inl for b in inl) < .15:
                        continue  # c2.27z10: marks must span >= 15 cm
                    rc_ = r + .0975 if r < .2475 else r - .0975
                    if not (-.05 <= cx <= .45 and abs(cy + rc_) <= .08):
                        continue  # c2.27z10: the lane-centre arc must start in this lane, ahead
                    err = sum(abs(math.dist(q, (cx, cy))-r) for q in inl)/len(inl)
                    key = (len(inl), -err)
                    if best is None or key > best[0]:
                        best = (key, cx, cy, r, len(inl))
        if best is None:
            return None
        _, cx, cy, r, ninl = best
        rc = r + .0975 if r < .2475 else r - .0975
        rc = max(.21, min(.28, rc))  # c2.27z11: fitted radius came out 4-6 cm large
        if not .15 <= rc <= .34:
            return None
        if west:
            # Use the measured centre in odometry. A residual heading at the
            # end of bl_in must not rotate the exit of this second right turn.
            self.rt.west(s, f, self.d, apply(s.odom, (cx, cy)), rc)
            return None
        # Clockwise (right turn). phi: angle of a circle point seen from the centre.
        target = wrap(self.stage_yaw - math.pi/2 - s.odom[2])   # robot-frame final heading
        if self.north is not None:
            # The previous corner can leave a residual yaw when this stage
            # starts. Keep the circle measured here, correct its exit tangent.
            target = wrap(self.north.south-s.odom[2])
        phi_end = target + math.pi/2
        phi_r = math.atan2(-cy, -cx)
        path = [(0., 0.)]
        if cx > 0.:
            phi0 = math.pi/2                                  # curve starts ahead: straight to it
            path.append((cx, cy + rc))
        else:
            phi0 = min(math.pi/2, phi_r)
        while phi_end > phi0:
            phi_end -= 2*math.pi
        while phi0 - phi_end > 2*math.pi:
            phi_end += 2*math.pi
        if phi0 - phi_end > math.radians(120):
            return None
        ph = phi0
        while ph > phi_end:
            ph -= math.radians(5)
            path.append((cx + rc*math.cos(max(ph, phi_end)), cy + rc*math.sin(max(ph, phi_end))))
        h = target
        x, y = path[-1]
        for i in range(1, 11):
            path.append((x + .02*i*math.cos(h), y + .02*i*math.sin(h)))
        clean = [path[0]]
        for q in path[1:]:
            if math.dist(q, clean[-1]) > .005:
                clean.append(q)
        if len(clean) < 3:
            return None
        if build_only:
            if getattr(self, 'guidefit_note', None) != self.stage_id:
                self.guidefit_note = self.stage_id
                self.event('info', f'c2.27z10 enter: guide dashes fit r={r*100:.1f} cm ({ninl} marks), lane centre r={rc*100:.1f} cm, curve start {max(cx,0)*100:.0f} cm ahead, side {(cy+rc)*100:+.1f} cm; arc held to its end')
            return apply_all(s.odom, clean)
        v = min(.035, ramp(self.lim, self.v, .035, dt))
        v, w = pursue(self.lim, Polyline(clean), v)
        if getattr(self, 'guidefit_note', None) != self.stage_id:
            self.guidefit_note = self.stage_id
            self.event('info', f'c2.27z9 enter: guide dashes fit r={r*100:.1f} cm ({ninl} marks), lane centre r={rc*100:.1f} cm, curve start {max(cx,0)*100:.0f} cm ahead')
        out = Command(v, w, 'guide_fit', 'camera_guide_fit', apply_all(s.odom, clean), False,
                      dict(src='camera_guide_fit', fit_r=round(r, 3), lane_r=round(rc, 3),
                           marks=ninl, start_ahead=round(cx, 3)))
        return self.checked(s, out, .035, dt, 'camera_guide_fit')

    def dash_path(self, s, sg, need=2):
        """c2.27z8: path 9.75 cm beside the white dash line in the newest frame (robot frame)."""
        f = self.packet.get('road') or {}
        t = f.get('ns', 0)*1e-9
        if not sg or f.get('pose') is None or not 0 <= s.t-t < .5:
            return None, 0
        if self.rt and self.rt.key == BL and not self.rt.frame(f, s.t):
            return None, 0
        inv = inverse(s.odom)
        pts = []
        for a, b, dx, dy in f.get('dashes', ()):
            x, y = apply(inv, apply(f['pose'], (a, b)))
            if .03 < x < .90 and abs(y) < .50:
                if self.rt and self.rt.key == BL:
                    u, v = apply(inverse(self.rt.ref), apply(f['pose'], (a,b)))
                    if (u < -.055 or v < -.36
                            or abs(math.hypot(u, v+.2475)-.345) > .067):
                        continue
                pts.append((x, y))
        pts.sort()
        if self.rt and self.rt.key == BL:
            for i in range(1, len(pts)):
                if math.dist(pts[i-1], pts[i]) > .19:
                    pts = pts[:i]
                    break
        if len(pts) < need:
            return None, len(pts)
        path = [(0., 0.)]
        for i, (x, y) in enumerate(pts):
            qx, qy = pts[min(i+1, len(pts)-1)]
            ox, oy = pts[max(i-1, 0)]
            hx, hy = qx-ox, qy-oy
            n = math.hypot(hx, hy) or 1.
            px, py = x + sg*.0975*hy/n, y - sg*.0975*hx/n
            if px > path[-1][0] + .01:
                path.append((px, py))
        return (path if len(path) >= 3 else None), len(pts)

    def c227z_nostop(self, s, why):
        """c2.27z6: no camera lane, no remembered path. Follow the white dash line in view
        (lane 2 rule: dashes on the left, drive 9.75 cm to their right); if no dashes either,
        creep on with the last steering. The robot never waits for the camera."""
        if self.task is None or self.trip is None:
            return None
        inv = inverse(s.odom)
        f = self.packet.get('road') or {}
        t = f.get('ns', 0)*1e-9
        side = getattr(self, 'bend_div', None)
        sg = side[1] if side and side[0] == self.stage_id else (1 if self.task.lane == 'bl_in' and self.bl_near() else 0)
        pts = []
        if sg and f.get('pose') is not None and 0 <= s.t-t < .5:
            for a, b, dx, dy in f.get('dashes', ()):
                x, y = apply(inv, apply(f['pose'], (a, b)))
                if .03 < x < .90 and abs(y) < .50:
                    pts.append((x, y))
        pts.sort()
        if len(pts) >= 2:
            path = [(0., 0.)]
            for i, (x, y) in enumerate(pts):
                qx, qy = pts[min(i+1, len(pts)-1)]
                ox, oy = pts[max(i-1, 0)]
                hx, hy = qx-ox, qy-oy
                n = math.hypot(hx, hy) or 1.
                px, py = x + sg*.0975*hy/n, y - sg*.0975*hx/n   # right of the dashes when sg=+1
                if px > path[-1][0] + .01:
                    path.append((px, py))
            if len(path) >= 3:
                if getattr(self, 'dashline_note', None) != self.stage_id:
                    self.dashline_note = self.stage_id
                    self.event('info', f'c2.27z6: no lane edge, following the white dash line ({len(pts)} dashes), dashes kept on the {"left" if sg > 0 else "right"}')
                v, w = pursue(self.lim, Polyline(path), .03)
                out = Command(v, w, 'dashline', 'camera_dashline', apply_all(s.odom, path), False,
                              dict(src='camera_dashline', why=why, dashes=len(pts)))
                keep, self.coasting = self.wait_since, True
                try:
                    return self.checked(s, out, .03, getattr(self, 'coast_dt', .05), 'camera_dashline')
                finally:
                    self.coasting = False
                    self.wait_since = None
        c = getattr(self, 'coast', None)
        w = max(-.30, min(.30, c[0].w)) if c is not None else 0.
        if (self.task.kind not in CURVE_KINDS
                or abs(wrap(s.odom[2]-self.stage_yaw)) >= math.pi/2):
            w = 0.
        x = y = h = 0.
        path = [(0., 0.)]
        for _ in range(15):
            h += w/.025*.02
            x, y = x + .02*math.cos(h), y + .02*math.sin(h)
            path.append((x, y))
        if getattr(self, 'creep_note', None) != self.stage_id:
            self.creep_note = self.stage_id
            self.event('info', f'c2.27z6: nothing in view, creeping on (w {w:+.2f}) | {why}')
        out = Command(.025, w, 'blind', 'camera_blind', apply_all(s.odom, path), False,
                      dict(src='camera_blind', why=why, creep=True))
        keep, self.coasting = self.wait_since, True
        try:
            return self.checked(s, out, .025, getattr(self, 'coast_dt', .05), 'camera_blind')
        finally:
            self.coasting = False
            self.wait_since = None

    def bl_near(self):
        """c2.27z14: the bl_in stage also covers the bottom straight; its lane-2 dash rules
        belong to the corner only: within 0.40 m of the corner start or after a 20 deg turn."""
        if not self.task or str(self.task.lane) != 'bl_in':
            return True
        if self.rt and self.rt.key == BL:
            return self.rt.near
        c = getattr(self, 'bl_corner', None)
        o = self.n.odom.latest
        if c is None or o is None:
            return True
        return (math.dist(o[:2], c) < .40
                or abs(wrap(o[2] - self.stage_yaw)) > math.radians(20))

    def lane2_now(self):
        """c2.27z7: bl_in corner, a left_in_* lane, or the final stretch right after them = lane 2."""
        lane = str(self.task.lane) if self.task else ''
        if lane == 'bl_in':
            return self.bl_near()  # c2.27z14
        if lane.startswith('left_in'):
            return True
        if self.task and self.task.kind == 'finish' and self.trip and self.trip.actions:
            last = str(self.trip.actions[-1].lane)
            return last == 'bl_in' or last.startswith('left_in')
        return False

    def c227w_retry(self, s, reason):
        """c2.27w: a vision/decision failure holds the robot and restarts the same
        stage. Safety faults and a junction turn already under way still end the run."""
        if self.lamp.head and self.signal_at_line and not self.lamp.committed:
            # A fresh stage would discard the stripe while waiting to cross.
            return None
        if not RETRY or any(w in reason for w in _SAFETY):
            return None
        if (self.north is not None and self.task is not None and self.task.lane == 'x_n_e'
                and getattr(self.n.last, 'state', '') == 'no_lane'
                and 'mission timeout or no progress' in reason):
            if self.north_retry is not None and self.d-self.north_retry < .015:
                self.event('info', 'z18 north: no displacement after fresh camera retry')
                return None
            self.north_retry = self.d
        if self.rt or self.z15_straight:
            # A new camera epoch cannot fix wrong-way odometry. Do not
            # repeatedly restore the same failed heading or erase a stop gate.
            if ('unexpected bend' in reason or 'mission timeout' in reason
                    or 'passed goal' in reason or self.released is not None
                    or 'vision_wait timeout' not in reason):
                return None
            if self.z15_retry and self.z15_retry[0] == self.index:
                if self.d-self.z15_retry[1] < .05:
                    return None
            self.z15_retry = (self.index, self.d)
        if (self.task is not None and self.task.kind in ('enter', 'merge')  # c2.27z13: merge too
                and 'unexpected bend direction or missing exit' in reason
                and math.radians(69) <= abs(wrap(s.odom[2]-self.stage_yaw)) <= math.radians(132)):
            # c2.27z11: the link turn already happened; retrying it again loops forever.
            self.event('info', f'c2.27z11 {self.task.kind} treated as done after: {reason}')
            self.advance(s)
            return stationary('handoff')
        if (self.task is not None and self.task.kind in TURN
                and abs(wrap(s.odom[2]-self.stage_yaw)) > math.radians(15)):
            return None
        self.n.cmd.publish(Twist())
        self.v = self.n.brain.v = 0.
        self.retry_at = s.t + (.3 if NOSTOP else 1.5)  # c2.27z6
        self.retry_trip = self.trip
        self.retry_yaw = (self.index, self.stage_yaw)
        self.retry_n = getattr(self, 'retry_n', 0) + 1
        self.event('info', f'c2.27w retry #{self.retry_n} of {self.task.kind if self.task else "?"} after: {reason}')
        return stationary('retry_wait', why=reason)

    def step(self,s):
        if not self.trip:
            return stationary()
        if self.scan_need:
            self.scan_timeout()
            return stationary('scan_hold', scan_frames_needed=self.scan_need)
        at = getattr(self, 'retry_at', None)
        if at is not None and getattr(self, 'retry_trip', None) is not self.trip:
            at = self.retry_at = None  # a new goal replaced the run being retried
        if at is not None:
            if s.t < at:
                self.v = self.n.brain.v = 0.
                return stationary('retry_wait')
            self.retry_at = None
            self.progress_at, self.last_progress = s.t, self.d
            idx, yaw = self.retry_yaw
            try:
                self.switch(s.t)
            except Exception as exc:
                self.finish(f'{type(exc).__name__}: {exc}')
                return stationary('aborted')
            if idx == self.index and self.task.kind not in TURN:
                self.stage_yaw = yaw  # mid-bend restart keeps the turn measured so far
            return stationary('handoff')
        try:
            stage = self.stage_id
            self.signal_entry = False
            out = self.update(s)
            if self.trip and self.lamp.head and self.stage_id == stage:
                out = self.light_limit(s, out)
            if not all(math.isfinite(v) for v in (out.v,out.w)) or out.v < -1e-6:
                raise ValueError('invalid drive output')
            if out.estop or out.state == 'turn_locked' or out.info.get('requires_new_goal'):
                why = out.info.get('why') or out.state
                held = None if out.estop and out.state != 'turn_locked' else self.c227w_retry(s, why)
                if held is not None:
                    return held
                self.finish(why)
                return stationary('aborted')
            if out.v > .0001:
                # Independent stop corridor in the calibrated base frame.
                if any(.035<x<.14 and abs(y)<.070 for x,y in s.scan):
                    if RETRY:
                        self.v = self.n.brain.v = 0.
                        self.progress_at = s.t
                        if getattr(self, 'block_note', None) != self.stage_id:
                            self.block_note = self.stage_id
                            self.event('info', 'c2.27w: LiDAR obstacle in front, holding until clear')
                        return stationary('blocked')
                    self.finish('LiDAR obstacle in front')
                    return stationary('blocked')
            scale = min(1., .08/max(.001,out.v), .68/max(.001,abs(out.w)))
            if self.z20_station and out.v > 0.:
                # Slow both wheels together. This preserves the selected visual curvature.
                scale = min(scale, self.z20_near_cap/out.v)
            return replace(out, v=out.v*scale, w=out.w*scale)
        except Exception as exc:
            held = self.c227w_retry(s, f'{type(exc).__name__}: {exc}')
            if held is not None:
                return held
            self.finish(f'{type(exc).__name__}: {exc}')
            return stationary('aborted')

    def update(self,s):
        issue = self.health(s.t, True)
        if issue:
            # Zero immediately. A missed Wi-Fi sample cannot re-arm a stopped mission.
            if self.bad_since is None:
                self.bad_since = s.t
                self.event('info','paused: '+issue)
            if s.t-self.bad_since>.40 or not issue.startswith('stale ') or issue=='stale guard':
                self.finish(issue)
            self.v = 0.
            return stationary('paused',why=issue)
        self.bad_since = None
        if self.n.goal_id != self.stage_id:
            raise ValueError('stage acknowledgement mismatch')
        dt = max(.001,min(.10,s.t-self.last_tick))
        self.last_tick = s.t
        ds = math.dist(self.last_odom[:2],s.odom[:2])
        if ds >= .004:
            self.d += ds
            self.last_odom = s.odom
        if self.d-self.last_progress>.012:
            self.progress_at, self.last_progress = s.t, self.d
        if (s.t-self.started-self.lamp.trip_wait > 265. and not RETRY) or s.t-self.progress_at>30.:
            raise ValueError('mission timeout or no progress')
        self.lamp.sample(s.t)
        # Survey only. The junction, approach and stop gates remain untouched
        # even when a whole turn can be validated during a red light.
        if self.north_left and not self.lamp.committed:
            brain = self.n.brain
            brain.north_left = self.north_left
            if brain.held or getattr(brain,'fm_retry',None) is not None or live_turns._LEFT_STOP.locked:
                self.north_left.invalidate('hold, stop retry or interlock')
            else:
                j = brain.junction
                self.north_left.observe(self.packet,s.odom,j.lines.line,
                                        j.config.gap_m+brain.config.limits.half_length,live_turns.HALF_W)
        # Once physically at the stripe, no new line estimate, turn-guide retry
        # or legacy stop timer may creep forward on an unconfirmed signal.
        if self.lamp.head and not self.lamp.committed and self.signal_at_line and not self.lamp.green:
            return self.light_stop(s.t)
        self.had_signal |= s.t-s.heads_t <= STALE_S
        # Observations from a previous action cannot start this one.
        if s.lane_t < self.stage_start:
            s = replace(s,lane=None,lane_t=-math.inf)
        if s.edge_t < self.stage_start:
            s = replace(s,edge=None,edge_t=-math.inf)
        if s.stop_t < self.stage_start:
            s = replace(s,stop=None,stop_t=-math.inf)
        final = self.task.kind == 'finish' or (self.index == len(self.trip.actions)-1
                                               and self.trip.ends_on_bend)
        if self.z20_station and self.station_arrival(s,final):
            return stationary('arrived')
        if final and self.arrival(s):
            return stationary('arrived')
        if self.task.kind == 'park':
            return self.c227z_park(s, dt)
        if self.mode != 'G3':
            return self.special(s)
        return self.follow(s,dt,final)

    def light_stop(self, now):
        self.signal_at_line = True
        self.v = self.n.brain.v = 0.
        if self.task.kind in TURN and self.n.brain.junction.passed:
            # A green was lost while a path was still pending. The next
            # permission must use a new set of observations at this stop.
            self.signal_recheck_turn = True
        lamp = self.lamp
        if lamp.wait_started is None:
            self.event('info', f'V2 {lamp.head} holding at line | {lamp.color} {lamp.reason}')
        waiting = self.odom_speed <= .013
        if waiting:
            self.progress_at = now
        lamp.credit(now, waiting)
        return stationary('signal_wait', head=lamp.head, color=lamp.color, why=lamp.reason)

    def light_limit(self, s, out):
        """An unverified signal cannot release a confirmed approach."""
        lamp = self.lamp
        if (lamp.committed or out.estop or out.info.get('requires_new_goal')
                or out.state in ('paused','waiting_camera','turn_locked','signal_wait')):
            return out
        turn = self.task.kind in TURN
        j = self.n.brain.junction if turn else None
        stripe = j.lines.line if turn else self.mark.line
        if turn and j.passed:
            # begin() may precede a usable path by several camera frames.
            self.signal_entry = self.signal_at_line = True
        if self.signal_at_line and not lamp.green:
            return self.light_stop(s.t)
        if stripe is None:
            room = (-math.inf if self.light_bar is None else
                    apply(inverse(s.odom), self.light_bar)[0] - .103)
            cap = min(.036, stop_cap(self.lim,room))
            if self.signal_entry or cap <= 0:
                self.v = self.n.brain.v = 0.
                return stationary('signal_need_line', head=lamp.head)
        else:
            gap = j.config.gap_m+self.n.brain.config.limits.half_length if turn else .103
            room = apply(inverse(s.odom), stripe)[0]-gap
            if room <= (.004 if turn else .007):
                self.signal_at_line = True
                if not lamp.green:
                    return self.light_stop(s.t)
                if not self.signal_entry:
                    self.v = self.n.brain.v = 0.
                    return stationary('signal_need_path', head=lamp.head)
            cap = math.inf if lamp.green else stop_cap(self.lim,room)
        lamp.credit(s.t,False, stationary=(self.signal_at_line and stripe is not None
                                          and self.odom_speed <= .013 and out.v == 0 and out.w == 0))
        if out.v > 0 and out.v > cap:
            self.v = self.n.brain.v = cap
            return replace(out, v=cap, w=out.w*cap/out.v)
        return out

    def verify_departure(self, out, old_odom):
        """Last check at the first forward command, after speed/health limits."""
        lamp = self.lamp
        if not self.trip or not lamp.head or lamp.committed or not self.signal_entry:
            return out
        if old_odom or out.estop:
            return out
        if out.v <= 0:
            # In-place steering is not a confirmed crossing either.
            if out.w:
                self.v = self.n.brain.v = 0.
                return stationary('signal_need_path', head=lamp.head)
            return out
        now = self.n.now()
        lamp.sample(now)
        if not lamp.green:
            return self.light_stop(now)
        support = out.info.get('measured_support') or {}
        if self.north_left and support.get('source') == 'z26_north_rechecked':
            # A blocked command can remain pending across several images.
            # A later image must earn a new join before the first wheel command.
            if (not self.north_left.fresh(time.time_ns())
                    or support.get('observation_seq') != self.north_left.token[0]):
                self.v = self.n.brain.v = 0.
                self.signal_recheck_turn = True
                return stationary('signal_need_path', head=lamp.head)
        if self.task.kind == 'straight':
            self.released = self.d
        lamp.enter()
        self.event('info', f'V2 {lamp.head} GREEN x3 | {self.task.lane} entry', lamp=lamp.info(), stage_id=self.stage_id)
        return out

    def station_arrival(self,s,final):
        """The frozen endpoint and camera can STOP, never turn or skip an action."""
        self.z20_near_cap = math.inf
        self.z20_stop_confirm = False
        name = self.z20_station
        near = short_exit(name,self.task,index=self.index,count=len(self.trip.actions),
                          goal=self.trip.goal,pose=s.odom,stage_yaw=self.stage_yaw,
                          travelled=self.d-self.stage_d,released=self.released)
        through = (self.task.kind == 'straight' and self.z20_end and self.released is not None
                   and self.d-self.released > .58 and self.hold is not None)
        if not (final or through or near is not None):
            return False
        a,b,h = terminal_error(self.trip.goal,s.odom)
        if abs(h) < .35 and abs(b)<.18 and -.05 <= a < .085:
            self.z20_near_cap = .027
        road = self.packet.get('road') or {}
        tick = (road.get('ns') or 0)*1e-9
        image = (road.get('goal_id') == self.stage_id and tick >= self.stage_start
                 and 0 <= s.t-tick <= .30 and road.get('pose') is not None)
        lane = observed_exit(s) if s.lane is not None else False
        if near is not None:
            # A measured turn can still be pursuing its straight look-ahead
            # tail when the real station passes the axle. Check two exposures.
            sample = visual_stamp(s,road,lane,self.stage_start) if image else None
            if (not sample and image and name in ('S6','S10')):
                # A longitudinal boundary can be hidden at these two short
                # exits. Use both perpendicular zebra rows and their stripe
                # to confirm the heading. This is never a release signal.
                axis = self.packet.get('z20_outlet')
                if (axis and axis.get('id') == self.stage_id and axis.get('ns') == road['ns']):
                    x,y,yaw = compose(inverse(s.odom),tuple(axis['line']))
                    gap = .245 if name == 'S10' else .2825
                    if abs(x-gap-a)<.038 and abs(y)<.042 and abs(yaw)<.165:
                        sample = (tick,'outlet_stripes')
            if sample:
                stamp,source = sample
                if not self.z20_seen or stamp-self.z20_seen[0] >= .033:
                    cnt = (self.z20_seen[1]+1 if self.z20_seen and stamp-self.z20_seen[0] <= .38
                           and source == self.z20_seen[2] else 1)
                    self.z20_seen = (stamp,cnt,source)
            if (near.ready and image and self.z20_seen and self.z20_seen[1]>=2
                    and 0 <= s.t-self.z20_seen[0] <= .32):
                self.z20_receipt = dict(kind='short_exit',along_m=round(near.ahead_m,4),
                        side_m=round(near.lateral_m,4),yaw_deg=round(near.heading_deg,1),
                        camera_source=self.z20_seen[2], turn=self.task.lane)
                self.finish(f'z20 {name} short exit reached | {self.task.lane}',True)
                return True
            if not final and a < (-.019 if name=='S10' else -.027):
                raise ValueError('odometry passed short exit without two camera confirmations '+name)
        if self.z20_end and self.z20_end.reference:
            proof = self.z20_end.observe(s,road,lane)
            if self.z20_end.bad:
                self.z20_eyes = None
            elif proof is not None:
                self.z20_eyes = (s.t,self.d,proof)
            if self.z20_eyes:
                when,d,e = self.z20_eyes
                # The S3 stripe leaves the near field. Carry only the range,
                # within this final stage and a strictly bounded displacement.
                age, travel = s.t-when, self.d-d
                if (0 <= age <= (4.5 if name=='S3' else 1.15)
                        and 0 <= travel <= (.105 if name=='S3' else .035)
                        and abs(h)<=math.radians(14) and abs(b)<.182 and image):
                    err = e['along_m']-travel
                    if .017 < err <= .075 and age <= .35 and abs(b)<.09 and a<.045:
                        # Never extend motion beyond an odometry stop to chase a marker.
                        if a<=.015 and err-a>.030:
                            raise ValueError('conflicting odometry and camera range at '+name)
                        if a>.015 and abs(a-err)<.050:
                            self.z20_stop_confirm = True
                    if -.035 <= err < .080:
                        self.z20_near_cap = min(self.z20_near_cap,.028)
                    if (-.012 if name=='S3' else -.016) <= err <= (.012 if name=='S4' else .017) and abs(a-err)<=.095:
                        self.z20_receipt = dict(e,range_now_m=round(err,4),
                                               range_age_s=round(age,3), travel_m=round(travel,3))
                        self.finish(f"z20 {name} visual stop | {e['kind']} | range error {err*100:+.1f} cm", True)
                        return True
        return False

    def arrival(self,s):
        # Odom-frame goal is a stop condition only, never a lookahead point.
        dest = self.trip.goal
        dist = math.dist(s.odom[:2],dest[:2])
        yaw = abs(wrap(s.odom[2]-dest[2]))
        self.nearest = min(self.nearest,dist)
        station = self.z20_station
        # S4 is just beyond the crossing. Leave room for the rear to clear it.
        if self.z20_stop_confirm:
            return False
        minimum = {'S3':-.015,'S10':-.025}.get(station,-.048)
        if (dist <= (.017 if station=='S4' else .042) and yaw < math.radians(28)
                and (not station or terminal_error(dest,s.odom)[0] >= minimum)):
            self.finish('odometry target reached',True)
            return True
        # lc2.22: vision holds the lane centre, so the click may sit a few cm to the side.
        gc, gs = math.cos(dest[2]), math.sin(dest[2])
        ex, ey = dest[0]-s.odom[0], dest[1]-s.odom[1]
        ahead, side = ex*gc+ey*gs, abs(-ex*gs+ey*gc)
        if (ahead <= (.015 if station=='S4' else .02) and side <= .09 and yaw < math.radians(28)
                and (not station or (ahead >= minimum and dist <= .095))):
            self.finish(f'odometry target reached along lane (side {side*100:.1f} cm)',True)
            return True
        if side <= .09 and ahead > (.015 if station=='S4' else .02):
            return False
        if station and (ahead < -.085 or station in ('S3','S10') and ahead < minimum):
            raise ValueError('passed goal without odometry or endpoint confirmation')
        if dist-self.nearest > (.022 if self.nearest < .22 else .075):
            raise ValueError('passed goal without odometry confirmation')
        if dist < (.016 if station=='S4' else .019):
            raise ValueError('at odometry goal station but heading unconfirmed' if station else 'at goal station but heading unconfirmed')
        return False

    def special(self,s):
        task, brain = self.task, self.n.brain
        turn = self.mode in TURN
        if s.t-self.stage_start-self.lamp.stage_wait>TURN_LIMIT_S:
            raise ValueError('stage timeout')
        if turn:
            key = 'left_goal_id' if self.mode=='V2L' else 'right_goal'
            if self.packet.get(key)!=self.stage_id:
                if s.t-self.stage_start>6.0:  # lc2.25 H (was 2.5)
                    raise ValueError('no matching junction camera stream')
                return stationary('waiting_camera')
            if self.lamp.head and not self.lamp.committed:
                brain.junction.config.gate = 'signal'
                brain.junction.config.head = self.lamp.head
                if brain.junction.passed and not self.lamp.green:
                    return self.light_stop(s.t)
                if self.signal_recheck_turn and self.lamp.green:
                    if brain.junction.lines.line is None or self.odom_speed > .013:
                        return stationary('signal_need_line', head=self.lamp.head)
                    brain.junction.begin(s.odom)
                    self.signal_recheck_turn = False
                s = replace(s, heads={self.lamp.head:'GREEN' if self.lamp.green else 'RED'},
                            heads_t=s.t)
            elif SIGNAL_ON and self.had_signal and not brain.junction.passed:
                brain.junction.config.gate = 'signal'
                if s.t-s.heads_t > STALE_S:
                    raise ValueError('signal stream stale')
            if (not brain.junction.passed and brain.junction.path is None and
                    self.d-self.stage_d > TURN_APPROACH_M):
                raise ValueError('no confirmed junction entry on short approach')
        divider = None
        if self.mode == 'V2L':
            brain.z15_west = Z15 and task.lane == 'x_w_n'
            brain.z20_west = self.z20_west
            brain.z19_west = self.z19_west
            brain.z19_north = self.z19_north
            brain.west_approach = self.west_approach
            if self.north is not None:
                s, divider = self.north.approach(s, self.packet, brain)
        axis = None
        if self.z20_short_axis is not None and divider is None:
            s,axis = self.z20_short_axis.apply(s,self.packet,brain)
            if axis and self.hold is None:
                self.hold = axis
        out = brain.step(s)
        if axis and out.v > 0 and not out.estop and out.info.get('src') == 'edge':
            brain.v = min(brain.v,.035)
            out = replace(out,v=min(out.v,.035),info=dict(out.info,z20_short_tangent=True))
            if not self.z20_short_axis.noted:
                self.z20_short_axis.noted = True
                self.event('info','z20 short approach confirmed by bar and two zebra rows')
        if out.estop or out.state=='turn_locked' or out.info.get('requires_new_goal'):
            return out
        if (self.z20_west and not self.z19_reported
                and (out.info.get('measured_support') or {}).get('source') == 'z20_west_rows'):
            self.z19_reported = True
            self.event('info', 'z20 west: approach row rechecked on current paint')
        if (self.z19_west and not self.z19_reported
                and (out.info.get('measured_support') or {}).get('source') == 'z19_approach_rechecked'):
            self.z19_reported = True
            self.event('info','z19 west: approach curve matched to current paint')
        if self.west_approach is not None and out.info.get('z16_guided'):
            if not self.west_noted:
                self.west_noted = True
                self.event('info', f"z16 west_camera_approach | {out.info['z16_support']}")
        elif turn and TURN_HOLD and not brain.junction.passed and out.v > 0:
            if divider is not None and out.info.get('src') == 'edge':
                if not self.north.noted:
                    self.event('info', 'z18 north: fresh yellow divider to LK5')
                    self.north.noted = True
                self.hold = divider
                brain.v = min(brain.v, .035)
                out = replace(out, v=min(out.v,.035), info=dict(out.info,z18_divider=True))
            if divider is None or 'left_approach' not in out.info:
                out = self.turn_approach(s, out)
        if turn:
            confirmed = self.n.junction_status().get('outlet_confirmed') is True
            yaw = wrap(s.odom[2]-self.stage_yaw)*(1 if self.mode=='V2L' else -1)
            ready = confirmed and math.radians(60) <= yaw <= math.radians(118)
            aligned = math.radians(70) <= yaw <= math.radians(111)
            if self.z19_north and not ready and TURN_EXIT and brain.junction.passed:
                if out.info.get('z19_defer') and not self.z19_delay:
                    self.z19_delay = True
                    self.event('info', 'z19 north: retain observed arc, exit offset too large')
                progress = out.info.get('turn_progress_deg')
                # The stage began upstream, sometimes 14 degrees before alignment.
                # For a deferred, off-centre exit use the crossing's own start.
                if self.z19_delay and progress is not None and progress < 80:
                    aligned = False
                elif (self.z19_delay and progress is not None and self.axis_yaw is not None
                        and out.info.get('src') == 'guide_predict'
                        and 80 <= progress <= 100 and abs(progress-math.degrees(yaw)) <= 20
                        and abs(wrap(s.odom[2]-self.axis_yaw)) <= math.radians(10)):
                    aligned = True
            if (not ready and TURN_EXIT and brain.junction.passed
                    and self.exit_seen(s, aligned)):
                ready = True  # lc2.25 F: outlet lane boundary seen twice by the camera
                self.event('info', f'turn outlet confirmed by camera lane at {math.degrees(yaw):.0f} deg')
            if not ready and (out.state=='arrived' or yaw>math.radians(118)):
                raise ValueError('turn outlet unconfirmed')
        else:
            if brain.bound_goal_id != self.stage_id:
                raise ValueError('lane request changed')
            o = getattr(self, 'vlc_origin', None)
            if o is None or o[0] != self.stage_id:
                o = self.vlc_origin = (self.stage_id, tuple(s.odom))
            if VLC_ODOM_DONE and out.state == 'lc_unconfirmed':
                ox, oy, oyaw = o[1]
                lat = (-(s.odom[0]-ox)*math.sin(oyaw) + (s.odom[1]-oy)*math.cos(oyaw))*task.side
                if .13 <= lat <= .27 and abs(wrap(s.odom[2]-oyaw)) <= math.radians(12):
                    self.event('info', f'VLC done: camera shift moved {lat*100:.1f} cm sideways; confirmation lost ({brain.why})')
                    return self.advance(s)
            if (VLC_RETRY and out.state in ('lc_goal_uncertain','lc_wait_goal')
                    and getattr(self, 'vlc_retry', None) != self.index):
                self.vlc_retry = self.index  # lc2.25 G: one fresh attempt of the same change
                self.event('info', f'VLC retry after {out.state}: {brain.why}')
                self.switch(s.t)
                return stationary('handoff')
            if out.state in ('lc_no_room','lc_goal_uncertain','lc_unconfirmed','lc_goal_changed',
                             'lc_range_end','lc_goal_missed','lc_blocked','lc_wait_goal'):
                raise ValueError(out.state + ': ' + brain.why)
            if brain.target_lane is not None and brain.target_lane!=task.side:
                raise ValueError('camera disagrees with selected side')
            evidence = out.info.get('lc') or {}
            ready = (evidence.get('goal_id')==self.stage_id and evidence.get('goal_ready') is True
                     and brain.idx==brain.target_lane==task.side and out.state=='arrived')
            if not ready and out.state=='arrived':
                raise ValueError('target lane unconfirmed')
        if ready:
            return self.advance(s)
        return out

    def turn_approach(self, s, out):
        """lc2.24 A: before a junction turn, follow the camera lane only while it is straight.
        A curved edge/corner seen before the stop line must not start the turn early."""
        info = out.info or {}
        pts = [apply(inverse(s.odom), p) for p in (out.route_odom or ())]
        ahead = [(x, y) for x, y in pts if .04 < x < .45]
        straight_yaw = None
        if info.get('src') == 'vision' and len(ahead) >= 4:
            (x0, y0), (x1, y1) = ahead[0], ahead[-1]
            hd = math.atan2(y1-y0, x1-x0)
            bend = max(abs((y-y0)*math.cos(hd) - (x-x0)*math.sin(hd)) for x, y in ahead)
            if bend <= .012:
                straight_yaw = (*apply(s.odom, (x0, y0)), s.odom[2]+hd)
        if self.hold is None:
            if straight_yaw and abs(wrap(straight_yaw[2]-s.odom[2])) <= math.radians(20):
                self.hold = straight_yaw
            else:
                self.hold = tuple(s.odom)
            self.event('info', 'turn approach: holding the lane heading until the stop line')
        if straight_yaw and abs(wrap(straight_yaw[2]-self.hold[2])) <= math.radians(8):
            self.hold = straight_yaw
            return out  # camera lane is straight and agrees: team lane keeper drives
        hx, hy, hyaw = self.hold
        c, sn = math.cos(hyaw), math.sin(hyaw)
        along = (s.odom[0]-hx)*c + (s.odom[1]-hy)*sn
        bx, by = hx+along*c, hy+along*sn
        line = [(bx+.05*i*c, by+.05*i*sn) for i in range(-2, 21)]
        local = Polyline(apply_all(inverse(s.odom), line))
        v, w = pursue(self.lim, local, min(out.v, .05))
        if getattr(self, 'approach_note', None) != (self.stage_id, info.get('src')):
            self.approach_note = (self.stage_id, info.get('src'))
            self.event('info', f'turn approach hold (team src={info.get("src")})')
        return replace(out, v=min(out.v, v), w=w,
                       info=dict(info, src='camera_hold', held_yaw=round(hyaw, 3)))

    def curb_only(self, s, kind):
        """lc2.24 D: untaped link. The island stripe on the right (camera fit, offset by the
        camera half-width) gives the lane arc. Its centre is kept in odometry for this stage
        only (real-time memory, <=0.45 m / 8 s), never across stages or runs."""
        if not CURB_ONLY:
            return
        f = self.packet.get('road') or {}
        c = f.get('curb') or {}
        t = f.get('ns', 0)*1e-9
        if f.get('goal_id') != self.stage_id or t < self.stage_start or not 0 <= s.t-t < .28:
            return
        turned = wrap(self.stage_yaw - s.odom[2])
        fresh = (c.get('side') == 'right' and c.get('span_deg', 0) >= 35 and c.get('rms', 1) <= .0045
                 and -.04 < c.get('cx', 9) < .40 and abs(c.get('cy', 9) + c.get('radius', 0)) <= .04
                 and .16 <= c.get('radius', 0) <= .40)
        mem = getattr(self, 'curb_mem', None)
        if mem is not None and mem[0] != self.stage_id:
            mem = self.curb_mem = None
        if fresh:
            centre = apply(f['pose'], (c['cx'], c['cy']))
            r = c['radius']
            prev = getattr(self, 'curb_prev', None)
            ok = bool(prev and prev[0] == self.stage_id and .04 <= t-prev[1] <= .40
                      and math.dist(centre, prev[2]) < .04 and abs(r-prev[3]) < .03)
            self.curb_prev = (self.stage_id, t, centre, r)
            if ok:
                self.curb_mem = mem = (self.stage_id, t, self.d, centre, r)
                self.bend_check = f'curb only r={r:.3f}'
        if mem is None:
            return
        _, mt, md, (cx, cy), r = mem
        if self.d-md > .45 or s.t-mt > 8.0 or not -.3 < turned < 1.94:
            return
        if mt != t:
            self.bend_check = f'curb memory age={s.t-mt:.2f}s d={self.d-md:.2f}m r={r:.3f}'
        px, py = s.odom[:2]
        a0 = math.atan2(py-cy, px-cx)
        left = max(.25, math.pi/2 - turned + .15)
        pts = [(cx + r*math.cos(a0 - k*.05), cy + r*math.sin(a0 - k*.05))
               for k in range(int(left/.05)+1)]
        ex, ey = pts[-1]
        ta = a0 - left - math.pi/2
        pts += [(ex + .03*i*math.cos(ta), ey + .03*i*math.sin(ta)) for i in range(1, 6)]
        self.dash_stamp = -math.inf
        return pts, t

    def station_merge(self,s):
        """Confirm an otherwise too-short approach from separate frames in this stage."""
        frame = self.packet.get('road') or {}
        point = self.z20_paint.observe(s,frame)
        # Prefer an actual stripe and the existing curb-based stop.
        if point is None or self.rt.arc is not None:
            return
        x,y,h = self.rt.position(s.odom)
        dx,dy = apply(inverse(s.odom),point)
        if abs(h) > math.radians(13) or not .055 < dx <= .30 or abs(dy)>.058:
            return
        if self.mark.seen:
            raw = self.mark.seen[-1][0]
            if math.dist(raw,point) > .040:
                self.z20_paint.why = 'paint conflicts with visible bar'
                return
            # In the 3-view fallback, prefer the measured stripe range.
            point = raw
        self.mark.line = point
        # The detected yield stripe is 20 mm before the geometric tangent.
        # Stop on the stripe. Anchor only the following arc at the measured tangent.
        self.z20_tangent = self.z20_paint.tangent
        self.z20_station_line = (s.t,self.d,(*s.odom[:2],self.rt.ref[2]))
        self.event('info', f'z20 {self.z20_origin} merge {self.z20_paint.source} | '
                           f'yield {100*dx:.1f} cm, normal stop and release')

    def gate_cap(self,s):
        """Through / yield stops use a camera stripe held in odometry."""
        if self.released is not None:
            return math.inf
        if s.stop and s.stop_t > self.line_stamp and -.05 <= s.t-s.stop_t < .4:
            self.line_stamp = s.stop_t
            x,y = apply(inverse(s.odom),s.stop)
            if 0. < x < .65 and abs(y)<.08:
                self.mark.add(s.stop,s.odom[:2])
        if self.z20_paint is not None and self.mark.line is None:
            self.station_merge(s)
            # At S3 the painted stripe can already be under the camera. Give
            # the independent captures time to confirm a row without creeping.
            x = self.rt.position(s.odom)[0]
            if self.mark.line is None and not self.rt.arc and (
                    s.t-self.stage_start < .40 or (x > -.147 and s.t-self.stage_start < 1.05)):
                return 0.
        if self.mark.line is None:
            if self.east_start is not None and not self.rt.arc:
                self.east_start.observe(self.rt, s, self.packet.get('road') or {}, self.mark)
            if (self.rt and self.rt.key in MERGE_KEYS and self.rt.arc
                    and self.rt.arc[3] == 'curb'):
                # The right curb starts turning at the yield. If the stripe
                # disappeared, stop at the measured tangent before release.
                pts, stamp, distance, _ = self.rt.arc
                if s.t-stamp <= 12. and self.d-distance <= .35:
                    room = apply(inverse(s.odom), pts[1])[0] - .103
                    if room <= .007:
                        return self.release_without_line(s, 'camera curb at yield')
                    return min(.036, stop_cap(self.lim, room))
            if self.d-self.stage_d > .40 or (self.mark.seen and
                    apply(inverse(s.odom),self.mark.seen[-1][0])[0]<.12):
                return self.release_without_line(s, 'line not confirmed by camera')
            return .036
        room = apply(inverse(s.odom),self.mark.line)[0] - .103
        if self.lamp.head:
            if room < -.020:
                return self.release_without_line(s, 'late stop stripe')
            if room > .007:
                return .04 if self.lamp.green else stop_cap(self.lim,room)
            self.signal_at_line = True
            if (not self.lamp.green or self.hold is None or
                    any(.07<x<.26 and abs(y)<.13 for x,y in s.scan)):
                return 0.
            self.signal_entry = True
            return .04
        if room < -.020:
            return self.release_without_line(s, 'already past the line')
        if room > .007:
            return stop_cap(self.lim,room)
        busy = any(.07<x<.26 and abs(y)<.13 for x,y in s.scan)
        wait_signal = (SIGNAL_ON and self.task.kind=='straight' and self.had_signal and
                       (s.t-s.heads_t>STALE_S or s.heads.get(self.signal())!=GREEN))
        why = ('signal not green' if wait_signal else 'LiDAR: something 7-26 cm ahead' if busy
               else 'still moving' if self.odom_speed > .013 else '')
        if why and getattr(self, 'gate_why', None) != (self.stage_id, why):
            self.gate_why = (self.stage_id, why)
            self.event('info', 'stop line wait: ' + why)
        if self.odom_speed > .013 or busy or wait_signal:
            self.gate_since = None
            return 0.
        if self.gate_since is None:
            self.gate_since = s.t
        if s.t-self.gate_since < 1.5:
            return 0.
        self.released = self.d
        self.event('info','visual stop confirmed and gate clear')
        return math.inf

    def release_without_line(self, s, why):
        """lc2.13: no usable line. Stop here; go only when LiDAR is clear and the signal allows."""
        # A lost bar or a timeout never supplies a green at an installed light.
        if self.lamp.head:
            if getattr(self, 'noline_note', None) != self.stage_id:
                self.noline_note = self.stage_id
                self.event('info', f'V2 {self.lamp.head} missing stripe: {why}')
            return 0.
        busy = any(.05<x<.40 and abs(y)<.25 for x,y in s.scan)
        red = (SIGNAL_ON and self.task.kind=='straight' and self.had_signal and
               (s.t-s.heads_t>STALE_S or s.heads.get(self.signal())!=GREEN))
        if self.odom_speed > .013 or busy or red:
            self.gate_since = None
            if not getattr(self, 'noline_note', None) == self.stage_id:
                self.noline_note = self.stage_id
                self.event('info', f'{why}: holding here ({"LiDAR busy" if busy else "signal" if red else "stopping"})')
            return 0.
        if self.gate_since is None:
            self.gate_since = s.t
        if s.t-self.gate_since < (1.0 if self.task.kind=='merge' else .3):
            return 0.
        self.released = self.d
        self.event('info', f'{why}: clear, released without a visible line')
        return math.inf

    def waiting(self,s,why):
        # lc2.23: a camera gap under 0.7 s / 2.5 cm is bridged on the path the camera gave
        # moments ago in this run (real-time memory), at <=2 cm/s, LiDAR check unchanged.
        c = getattr(self, 'coast', None)
        if self.rt or self.z15_straight:
            c = None  # Use a re-projected tangent, never replay old v and w.
            if self.rt and self.z15_on_approach(s):
                held = self.rt.tangent(s, self.d)
                if held:
                    cmd = self.z15_track(s, held, 'camera_approach', .030)
                    if cmd is not None:
                        return cmd
            if self.rt and self.z15_join:
                stamp, start, pts = self.z15_join
                if s.t-stamp < .45 and self.d-start < .012:
                    cmd = self.z15_track(s, pts, 'camera_exit_join', .025)
                    if cmd is not None:
                        return cmd
                self.z15_join = None
        if (COAST and c is not None and why.startswith('LK5')
                and (not ROUTE02 or self.task.kind != 'merge' or self.released is not None)
                and self.task.kind in (*CURVE_KINDS, 'finish')
                and 0 <= s.t-c[2] <= .7 and self.d-c[3] <= .025):
            if getattr(self, 'coast_note', None) != c[2]:
                self.coast_note = c[2]
                self.event('info', 'coast on last camera path | '+why)
            keep, self.coasting = self.wait_since, True
            try:
                out = self.checked(s, c[0], .02, getattr(self, 'coast_dt', .05), 'camera_memory')
            finally:
                self.coasting = False
            self.wait_since = keep
            return out
        a = getattr(self, 'align_yaw', None)
        if (ALIGN and a is not None and self.index == 0 and self.d < .02
                and not (ROUTE02 and self.task.kind == 'straight')
                and s.t-self.started < 20.):
            err = wrap(a - s.odom[2])
            if abs(err) > math.radians(6):
                # c2.26 J: no lane in view at the start. Turn in place (no travel) toward
                # the start lane until the camera sees it; the camera then drives.
                if getattr(self, 'align_note', None) != self.run_id:
                    self.align_note = self.run_id
                    self.event('info', f'start: no lane in view, turning in place {math.degrees(err):.0f} deg toward start lane')
                w = math.copysign(min(.35, max(.15, 1.2*abs(err))), err)
                self.v = self.n.brain.v = 0.
                return Command(0., w, 'align', 'camera_search', [], False,
                               dict(why=why, align_err_deg=round(math.degrees(err), 1)))
            if getattr(self, 'align_note', None) == self.run_id:
                self.stage_yaw = s.odom[2]  # turned in place: the stage starts facing the lane
            a = self.align_yaw = None
        blind = None if self.z15_straight else self.c227x_blind(s, why)
        if blind is not None:
            return blind
        if STRAIGHT_KEEP and self.task.kind == 'finish':
            kept = self.keep_line(s, 'lane lost')
            if kept is not None:
                return self.checked(s, kept, .03, getattr(self, 'coast_dt', .05), 'camera_keep')
        if NOSTOP and not self.rt and not self.z15_straight:
            moved = self.c227z_nostop(s, why)
            if moved is not None:
                return moved
        if self.wait_since is None:
            paint = self.z20_paint or self.z20_in
            if paint:
                why += ' | station: '+paint.why
            self.event('info','vision_wait | '+why)
            self.wait_since = s.t
        if s.t-self.wait_since > WAIT_S:  # lc2.24 (lc2.18: 5.0)
            raise ValueError('vision_wait timeout | '+why)
        self.v = self.n.brain.v = 0.
        return stationary('vision_wait',vision_id=self.stage_id,vision_src='wait',why=why)

    def exit_seen(self,s,aligned):
        if not aligned:
            self.exit_count = 0
        elif s.lane_t > self.exit_stamp:
            if s.lane_t-self.exit_stamp > .36:
                self.exit_count = 0
            self.exit_stamp = s.lane_t
            self.exit_count = self.exit_count+1 if observed_exit(s) else 0
        return self.exit_count >= 2 and s.t-self.exit_stamp < .32

    def bend_edge(self, s):
        f = self.packet.get('road') or {}
        c = f.get('curb') or {}
        t = f.get('ns', 0)*1e-9

        if (f.get('goal_id') != self.stage_id
                or t < self.stage_start
                or not 0 <= s.t-t < .28
                or c.get('side') != 'right'
                or c['span_deg'] < 40
                or c['rms'] > .004):
            return

        x, y = c['cx'], c['cy']
        inner = c['radius'] - c['lane_offset']

        if not (-.04 < x < .36 and inner > .05):
            return

        u, v = c['points'][-1]
        end = min(math.pi/2, math.atan2(u-x, v-y))
        hits = []

        for a,b,dx,dy in f['dashes']:
            h, k = a-x, b-y
            d = math.hypot(h,k)
            z = math.atan2(h,k)

            if (-.12 <= z <= end
                    and .15 <= d-inner <= .22
                    and abs(h*dx+k*dy) < .32*d):
                hits.append((z,d-inner))

        if len(hits) < 3:
            return

        angles, widths = map(sorted, zip(*hits))

        if (angles[-1]-angles[0] < .38
                or widths[-1]-widths[0] > .025):
            return

        r = inner + widths[len(widths)//2]/2

        if abs(y+r) > .03:
            return

        centre = apply(f['pose'], (x,y))
        old = self.bend_obs

        if not old or t > old[0]:
            ok = bool(old and .04 <= t-old[0] <= .35
                      and math.dist(centre,old[1]) < .035
                      and abs(r-old[2]) < .025)
            self.bend_obs = (t,centre,r,ok)

        if t != self.bend_obs[0] or not self.bend_obs[3]:
            return

        n = int(min(end,angles[-1])/.05)
        if n < 7:
            return

        if c['span_deg'] >= 65 and angles[-1]-angles[0] > .55 and x > .10:
            self.arc_ref = ((*centre,f['pose'][2]), r, r-inner)
        self.dash_prev = (t,r,True)
        self.outer_t, self.bend_check = -math.inf, 'curb+dash'
        start = min(.185,x-.045)
        pts = [(start+(x-start)*i/4,y+r) for i in range(4)]
        pts += [(x+r*math.sin(i*.05), y+r*math.cos(i*.05))
                for i in range(n+1)]

        return apply_all(f['pose'],pts), t

    def dash_edge(self,s):
        seen = self._dash_seen(s)
        if seen:
            return seen
        # Real-time memory: the arc this camera confirmed (>=3 dashes or outer stripe)
        # in the last 2.0 s and 0.30 m. Needs a fresh frame of this stage and the robot
        # still on that arc. Never older observations, never the map.
        f = self.packet.get('road') or {}
        t = f.get('ns',0)*1e-9
        strong = self.arc_strong
        if (not self.arc_ref or strong is None
                or f.get('goal_id')!=self.stage_id or t<self.stage_start or not 0<=s.t-t<.28
                or not 0 <= t-strong[0] <= 30.0 or self.d-strong[1] > .50):  # c2.26 K (lc2.20: 6 s / .40 m)
            return
        ref,R,half = self.arc_ref
        pose = f['pose']
        turn = wrap(ref[2]-pose[2])
        if not -.16 <= turn < 1.55:
            return
        r = strong[2]
        bx,by = apply(inverse(ref),pose[:2])
        if abs((by if bx<0 else math.hypot(bx,by))-r) > .04:
            return
        why = self.bend_check
        self.bend_check = f'memory arc age={t-strong[0]:.2f}s d={self.d-strong[1]:.2f}m r={r:.3f} | {why}'
        start = min(-.045,bx+.185)
        line = [(start*(1-i/4),r) for i in range(4)]
        line += [(r*math.sin(.05*i),r*math.cos(.05*i)) for i in range(int((math.pi/2)/.05)+1)]
        line += [(r, -.05*i) for i in range(1,7)]  # exit straight after 90 deg, 0.30 m
        return apply_all(ref,line),t

    def _dash_seen(self,s):
        f = self.packet.get('road') or {}
        t = f.get('ns',0)*1e-9

        def fail(why):
            self.bend_check = why

        if not self.arc_ref:
            return fail('no visual arc')
        if f.get('goal_id')!=self.stage_id or t<self.stage_start or not 0<=s.t-t<.28:
            return fail('stale camera or stage')
        last,old,ok = self.dash_prev
        if t<last:  # c2.26 L: a gap no longer blocks re-acquisition; two fresh frames still required
            return fail('old frame')
        ref,R,half = self.arc_ref
        pose = f['pose']
        x,y = apply(inverse(pose),ref[:2])
        turn = wrap(ref[2]-pose[2])

        if not -.16 <= turn < 1.55:
            return fail('heading')

        hits=[]

        for a,b,dx,dy in f['dashes']:
            h,k = a-x,b-y
            d = math.hypot(h,k)
            z = math.atan2(h,k)+turn

            if (max(0.,turn) <= z <= math.pi/2
                    and abs(d-half-R)<.028
                    and abs(h*dx+k*dy)<.32*d):
                hits.append((z,d-half))

        n = len(hits)
        if n<2:
            return fail(f'dashes={n}')

        z,rr = map(sorted,zip(*hits))
        pair = n==2
        span = z[-1]-z[0]

        if rr[-1]-rr[0]>.025 or max(b-a for a,b in zip(z,z[1:]))>.55:
            return fail(f'{n} radius or gap')

        if (pair and not .18<=span<=.45) or (not pair and span<.38):
            return fail(f'{n} span={span:.2f}')

        if z[-1]-max(turn,0.)<.38:
            return fail(f'{n} short view')

        r = sum(rr)/2 if pair else rr[n//2]
        bx,by = apply(inverse(ref),pose[:2])

        if abs((by if bx<0 else math.hypot(bx,by))-r)>.04:
            return fail('offset over 4cm')

        # 점선 두 개는 바깥 실선과 교차 검증
        if pair:
            diag = []

            def supports(run):
                angles,errors = [],[]
                allq,alle = [],[]

                for a,b in run:
                    u,v = a-x,b-y
                    q = math.atan2(u,v)+turn
                    e = math.hypot(u,v)-r-3*half
                    allq.append(q)
                    alle.append(e)

                    if z[0]-.06<=q<=z[1]+.06:
                        angles.append(q)
                        errors.append(abs(e))

                # Same conditions as lc2.10, evaluated one by one for the log only.
                steps = [b-a for a,b in zip(angles,angles[1:])]
                checks = dict(
                    n=len(angles)>=6,
                    span=bool(angles) and angles[-1]-angles[0]>=.18,
                    lo=bool(angles) and angles[0]<=z[0]+.06,
                    hi=bool(angles) and angles[-1]>=z[1]-.06,
                    gap=all(-.01<=d<=.08 for d in steps),
                    emax=bool(errors) and max(errors)<=.045,
                    e30=bool(errors) and 3*sum(e<=.030 for e in errors)>=2*len(errors))
                med = sorted(alle)[len(alle)//2] if alle else 0.
                diag.append((len(angles), f'n{len(angles)}/{len(allq)}'
                             f' q[{min(allq, default=0):.2f},{max(allq, default=0):.2f}]'
                             f' in[{angles[0] if angles else 0:.2f},{angles[-1] if angles else 0:.2f}]'
                             f' gap[{min(steps, default=0):.2f},{max(steps, default=0):.2f}]'
                             f' emax{max(errors, default=0)*1000:.0f}'
                             f' e30 {sum(e<=.030 for e in errors)}/{len(errors)}'
                             f' med{med*1000:+.0f}mm'
                             f' fail={",".join(k for k,v in checks.items() if not v) or "-"}'))
                return all(checks.values())

            outer_ok = any([supports(run) for run in f.get('outer',())])
            diag.sort(key=lambda d: -d[0])
            self.outer_diag = (f'runs={len(f.get("outer",()))} win[{z[0]:.2f},{z[1]:.2f}]'
                               f' turn={turn:.2f} r={r:.3f} half={half:.3f} age={s.t-t:.2f} | '
                               + ' ; '.join(d[1] for d in diag[:3]))
            if outer_ok:
                self.pair_by = 'outer'
            else:
                # Vision continuity: the two dashes seen in THIS frame must lie on the
                # arc confirmed moments ago by >=3 dashes or by the outer stripe.
                strong = self.arc_strong
                keep = (strong is not None
                        and 0 <= t-strong[0] <= 4.0
                        and self.d-strong[1] <= .45
                        and abs(r-strong[2]) < .025
                        and rr[-1]-rr[0] <= .02)
                if not keep:
                    return fail('2 dashes, no matching outer stripe | '+self.outer_diag)
                self.pair_by = 'arc'

        # 서로 다른 최신 프레임으로 재확인
        if t>last:
            ok = (.04<=t-last<=.35 and abs(r-old)<.025
                  and (not pair or self.outer_t==last))
            self.dash_prev = (t,r,ok)
            if pair:
                self.outer_t = t

        if not ok:
            return fail(f'{n} confirming fresh frames')

        self.bend_check = f'{n} candidate r={r:.3f}' + (f' | pair by {self.pair_by} | '+self.outer_diag if pair else '')
        if not pair or self.pair_by == 'outer':
            self.arc_strong = (t, self.d, r)
        start=min(-.045,bx+.185)

        line=[(start*(1-i/4),r) for i in range(4)]

        line += [(r*math.sin(.05*i),r*math.cos(.05*i))
                 for i in range(int(z[-1]/.05)+1)]

        self.dash_stamp=t

        return apply_all(ref,line),t

    def z15_on_approach(self, s):
        rt = self.rt
        x, _, _ = rt.position(s.odom)
        if rt.key in MERGE_KEYS:
            return self.released is None
        if rt.key == BL:
            return not rt.near
        if rt.key == 'bottom':
            return True
        return not rt.arc and x < -.065

    def z15_track(self, s, pts, source, speed):
        # Slice at the car. The pursuit implementation only looks in the
        # first 40 cm. Never extend a selected path beyond its measured end.
        path = Polyline(apply_all(inverse(s.odom), pts))
        at, side = path.project((0., 0.))
        left = path.length-at
        if abs(side) > .072 or left < .025:
            return None
        local = Polyline(path.slice(max(0., at-.02), path.length, .015))
        look = min(.12, left)
        lim = replace(self.lim, look_min=look, look_max=look)
        v = min(speed, ramp(lim, self.v, speed, self.z15_dt))
        v, w = pursue(lim, local, v)
        out = Command(v, w, 'camera_follow', source, apply_all(s.odom, local.points),
                      False, dict(src=source, off_m=round(side,3), left_m=round(left,3)))
        return self.checked(s, out, speed, self.z15_dt, source)

    def z15_arc(self, s, final):
        rt = self.rt
        pts, stamp, distance, label = rt.arc
        if s.t-stamp > 35. or self.d-distance > .95:
            rt.arc = None
            return None
        if 'arc' not in rt.noted:
            rt.noted.add('arc')
            self.event('info', f'z15 {rt.key} confirmed from {label} in independent frames')
        line = Polyline(pts)
        at, off = line.project(s.odom[:2])
        left = line.length - at
        error = wrap(s.odom[2] - line.at(line.length)[2])
        if abs(off) > .072:
            rt.arc = None
            self.event('info', f'z15 {rt.key} arc offset {100*off:+.1f} cm, reacquiring')
            return None
        # Never coast across the next yield, stop or signal. Transfer the
        # camera-confirmed tangent early enough to detect the next stripe.
        if not final and left < .055 and abs(error) < math.radians(12):
            if rt.key == WEST:
                self.z15_outlet = (self.index+1, line.at(line.length), s.t, self.d)
            return self.advance(s)
        return self.z15_track(s, pts, 'camera_arc_'+rt.key, .035)

    def z15_prepare(self, s, dt, final):
        rt = self.rt
        self.z15_dt = dt
        clean = rt.filter(s)
        if (s.edge is not None and clean.edge is None or
                s.lane is not None and clean.lane is None) and 'cross' not in rt.noted:
            rt.noted.add('cross')
            self.event('info', f'z15 {rt.key} transverse stripe excluded from steering')
        s = clean
        x, y, h = rt.position(s.odom)
        if rt.key == BL and -.065 <= x <= .34 and abs(y) <= .40:
            rt.near = True
        if self.z15_on_approach(s):
            rt.observe_line(s, self.d)
        road = self.packet.get('road') or {}
        if rt.key != 'bottom' and (rt.key not in MERGE_KEYS or self.mark.line is None):
            rt.curb(s, road, self.d)
        if rt.key in MERGE_KEYS:
            if self.mark.line is not None:
                rt.arc = None  # prefer the yield line observed on this approach
            if self.released is not None:
                if MERGEARC and self.mark.line is not None:
                    held = self.merge_follow(s, dt)
                    if held is not None:
                        return s, held
                elif MERGEARC and self.east_start is not None:
                    arc = getattr(self, 'marc', None)
                    active = arc is not None and arc[0] == self.stage_id
                    if active or not rt.arc:
                        if not active:
                            self.east_start.observe(rt, s, road, self.mark)
                        line = self.east_start.recent(s)
                        if active or line is not None:
                            if not active:
                                self.event('info', 'z18 east: yield sighting confirmed by near row')
                            held = self.merge_follow(s, dt, observed_line=line)
                            if held is not None:
                                return s, held
                        elif 'z18_east' not in rt.noted:
                            rt.noted.add('z18_east')
                            self.event('info', 'z18 east: '+self.east_start.why)
            else:
                gap = apply(inverse(s.odom), self.mark.line)[0] if self.mark.line is not None else -x
                # The yield stripe controls speed. It is never a steering edge.
                if .025 < gap <= .265:
                    line = rt.tangent(s, self.d)
                    if line:
                        return s, self.z15_track(s, line, 'camera_yield_approach', .035)
                if self.z20_paint and self.mark.line is not None:
                    # A measured transverse band is a range marker, never a steering edge.
                    # Stay parallel to the incoming axis until the original gate stops us.
                    spot = self.z20_station_line
                    if spot is not None:
                        stamp, distance, pose = spot
                        rx, ry, dh = compose(inverse(pose),s.odom)
                        if (0 <= s.t-stamp <= 7.5 and self.d-distance <= .19
                                and -.025 <= rx <= .19 and abs(ry)<.043 and abs(dh)<.23
                                and .105 < gap <= .30):
                            line = apply_all(pose,[(rx+i*.03,0.) for i in range(-1,10)])
                            return s, self.z15_track(s,line,'camera_station_approach',.025)
                return s, None
        if rt.key in (BR, BL):
            rt.corner(s, road, self.d)
        if rt.arc and (rt.key != BL or rt.near or x >= -.115):
            held = self.z15_arc(s, final)
            if held is not None:
                return s, held
        if rt.key == 'bottom' or (rt.key == BL and not rt.near):
            line = rt.tangent(s, self.d)
            if line:
                return s, self.z15_track(s, line, 'camera_school', .05)
        if rt.key == BL and rt.near and not rt.arc and DASHFIRST:
            # The divider may be the only evidence left. It must be usable
            # even when LK5 cannot first produce a lane of its own.
            dp, _ = self.dash_path(s, 1, need=3)
            if dp is not None and Polyline(dp).length >= .15:
                return s, self.z15_track(s, apply_all(s.odom, dp), 'camera_dashline', .035)
        return s, None

    def follow(self,s,dt,final):
        kind, driver = self.task.kind, self.n.brain
        yaw = wrap(self.stage_yaw - s.odom[2])
        cap = getattr(self, 'cap_hint', None) or .060  # FMS nav: straights only
        if kind in ('merge','straight'):
            cap = min(cap,self.gate_cap(s))
            if not cap:
                self.wait_since = None
                self.v = driver.v = 0.
                return stationary('stop_line')
        if kind=='finish' and abs(yaw)>.56:
            raise ValueError('unexpected bend on final straight')
        if self.rt or self.z15_straight:
            # Applies even if LK5 hands off to a remembered trajectory.
            self.z15_cap = cap
            if final:
                self.z15_cap = min(cap, stop_cap(self.lim,
                    math.dist(s.odom[:2],self.trip.goal[:2])-.012))
        if self.rt and self.rt.key in (BR,BL,WEST):
            # The previous corner can finish at 75 degrees. Its remaining
            # rotation is not progress on the next right turn.
            yaw = wrap(self.rt.ref[2] - s.odom[2])
        if kind in CURVE_KINDS:
            # LK5 drives the entire bend. A heading change alone cannot
            # declare completion: two observations of the outlet are required.
            if yaw > 2.04 or yaw < -.55:
                raise ValueError('unexpected bend direction or missing exit')
            aligned = 1.24 < yaw < 1.94
            if self.rt:
                x, y, _ = self.rt.position(s.odom)
                aligned = (abs(yaw-QUARTER) < math.radians(12)
                           and abs(x-.2475) < .12 and y < -.095
                           and (self.rt.key not in MERGE_KEYS or self.released is not None))
                if self.rt.arc:
                    aligned = False  # hand off the measured tangent in z15_arc
            if self.exit_seen(s,aligned) and not final:
                return self.advance(s)
        if self.rt:
            s, held = self.z15_prepare(s, dt, final)
            if held is not None:
                return held
        if kind=='straight' and self.released is not None:
            if self.d-self.released > (1.0 if ROUTE02 else 1.3):  # c2.27u: lc2.25 value
                raise ValueError('through outlet missing')
            if abs(yaw) > .38:
                raise ValueError('lost through heading')
            if self.exit_seen(s,self.d-self.released > .55):
                return self.advance(s)
        if kind == 'straight' and STRAIGHT_HOLD:
            # lc2.16: the whole straight stage (approach, stop line, box, far side) keeps the
            # lane heading the camera showed. Camera lane is used only while it is straight and
            # agrees; then the held line is re-anchored to it (this run's live observation).
            out = driver.step(s)
            if out.estop:
                return out
            if ROUTE02:
                # c2.27u = lc2.25 (12:49 route 02): never start on odometry alone.
                if self.hold is None and self.released is not None:
                    raise ValueError('no camera heading before crossing')
            elif self.hold is None:
                self.hold = tuple(s.odom)
                self.hold_ref = s.odom[2]
                self.event('info', 'straight: holding the lane heading from the stage start')
            pts = [apply(inverse(s.odom), p) for p in (out.route_odom or ())]
            ahead = [(x, y) for x, y in pts if .04 < x < .45]
            if ROUTE02:
                fresh = (driver.source=='vision' and driver.steady>=2 and observed_exit(s)
                         and s.lane_t>=self.stage_start and s.lane_t==driver.seen_t)
            else:
                fresh = s.t-driver.seen_t <= .4
            crossing = self.released is not None or self.signal_entry
            if crossing and not getattr(self, 'cross_note', None) == self.stage_id:
                # Stop line passed: hold the heading taken at the stop line.
                self.cross_note = self.stage_id
                self.hold = (s.odom[0], s.odom[1], self.hold[2])  # lane heading seen before the line
                self.event('info', 'straight: crossing on the lane heading held at the stop line')
            if not crossing and fresh and len(ahead) >= 4:
                (x0, y0), (x1, y1) = ahead[0], ahead[-1]
                hd = math.atan2(y1-y0, x1-x0)
                bend = max(abs((y-y0)*math.cos(hd) - (x-x0)*math.sin(hd)) for x, y in ahead)
                yaw = s.odom[2] + hd
                ref = self.stage_yaw if ROUTE02 else getattr(self, 'hold_ref', self.hold[2])
                if bend <= .012 and abs(wrap(yaw - ref)) <= math.radians(8):
                    self.hold = (*apply(s.odom, (x0, y0)), yaw)
                    self.hold_d = self.d
                    return self.checked(s, out, min(cap, .05), dt, 'camera_vision')
            if ROUTE02:
                if self.hold is None:
                    return self.waiting(s,'need straight camera lane before crossing')
                if not crossing and self.d-getattr(self, 'hold_d', self.d) > .20:
                    return self.waiting(s,'recheck straight approach')
            hx, hy, hyaw = self.hold
            c, sn = math.cos(hyaw), math.sin(hyaw)
            # lc2.19: restart the held line at the robot's projection every step
            # (pursue() only searches the first 0.4 m of a path).
            along = (s.odom[0]-hx)*c + (s.odom[1]-hy)*sn
            bx, by = hx+along*c, hy+along*sn
            line = [(bx+.05*i*c, by+.05*i*sn) for i in range(-2, 21)]
            local = Polyline(apply_all(inverse(s.odom), line))
            v = min(.04, ramp(self.lim, self.v, .04, dt))
            v, w = pursue(self.lim, local, v)
            out = Command(v, w, 'straight_hold', 'camera_hold', line, False,
                          dict(src='camera_hold', held_yaw=round(hyaw, 3)))
            return self.checked(s, out, cap, dt, 'camera_hold')
        link = self.link
        if kind in ('enter','merge') and not GUIDE_LINKS:
            merging = kind == 'merge'
            link.observe(s,self.packet,merging)
            if not link.chosen:
                if s.t-max(link.last, self.stage_start) > .55:
                    return self.waiting(s,'right branch camera stream missing')
                if link.last < self.stage_start:
                    return self.waiting(s,'waiting for first right branch image')
                if not merging and self.d-self.stage_d > .52:
                    raise ValueError('right branch search ended without evidence')
                cap = min(cap,.037)
                if abs(yaw)>.42:
                    raise ValueError('unverified right branch')
                if link.cue or (merging and self.released is not None):
                    return self.waiting(s,'need matching right opening frames')
            elif not merging or self.released is not None:
                if self.d-self.stage_d > 1.22 or not -.42 < yaw < 2.04:
                    raise ValueError('right branch outlet not confirmed')
                if self.exit_seen(s,1.22 < yaw < 1.96 and
                                  abs(wrap(s.odom[2]-link.chosen.exit_yaw)) < .28):
                    return self.advance(s)
                candidate = link.local(s)
                if not candidate:
                    return self.waiting(s,'right connector or visual exit lost')
                local, at, age, blind, src = candidate
                remaining = local.length-at
                vmax = .04 if age < .4 else .024
                v = min(vmax, ramp(self.lim,self.v,vmax,dt))
                # Do not let pure pursuit extrapolate past the visual endpoint.
                lim = replace(self.lim,look_min=min(self.lim.look_min,remaining),
                              look_max=min(self.lim.look_max,remaining))
                v,w = pursue(lim,local,v)
                out = Command(v,w,'connector',src,list(link.chosen.points),False,
                              dict(src=src,visual_age_s=round(age,3),blind_m=round(blind,3),
                                   measured_width_m=round(link.chosen.width,4),
                                   fitted_radius_m=round(link.chosen.radius,4)))
                return self.checked(s,out,cap,dt,src)
        # Same vision-only LaneKeeper used by the original LK5 run. It chooses
        # the fresh V6 lane or camera road edge, including on the outside loop.
        first = self.index == 0 or (
            self.index == 1 and self.trip.actions[0].kind == 'VLC')
        entry_path = getattr(self,'gfit_lock',None)
        if self.z20_in and (not entry_path or entry_path[0] != self.stage_id):
            point = self.z20_in.observe(s,self.packet.get('road') or {})
            if point is not None:
                self.z20_entry_lock = (self.z20_in.stamp,point)
            elif self.z20_entry_lock and s.t-self.z20_entry_lock[0] > .45:
                self.z20_entry_lock = None
        if kind in ('enter','merge') and GUIDE_LINKS:
            road = self.packet.get('road')
            if road and 'dash_len' in road and not road.get('guide_only'):
                lo, hi = (float(v) for v in os.environ.get('AMODE_G3_GUIDE_LEN', '0,1').split(','))
                keep = [d for d, l in zip(road['dashes'], road['dash_len']) if lo <= l <= hi]
                # Near-round guide marks: no reliable axis, so no direction test (axis 0,0);
                # the circle radius, spacing and >=3 marks still decide.
                keep += [(x, y, 0., 0.) for x, y in road.get('dash_round', ())]
                self.packet = dict(self.packet, road=dict(road, dashes=keep, guide_only=True))
        if self.rt and self.rt.key == WEST and GUIDEFIT:
            x, y, _ = self.rt.position(s.odom)
            if not self.rt.arc and -.40 < x < .065 and abs(y) < .10:
                self.guide_fit(s, dt, build_only=True)
                if self.rt.arc:
                    held = self.z15_arc(s, final)
                    if held is not None:
                        return held
        extra = (self.bend_edge(s) or self.dash_edge(s)
                 or (self.curb_only(s, kind) if (kind == 'enter' or (kind == 'merge' and not ROUTE02))
                     else None)) if (kind in CURVE_KINDS and
                     not (self.rt and self.rt.key == BL and not self.rt.near)) else None

        # On a link the straight loop/road lane stays in view; the taped guide arc must win.
        turning = kind in ('enter','merge') and GUIDE_LINKS
        if (extra and (turning or (s.t-s.edge_t > driver.choice.age_s
                and (s.t-s.lane_t > driver.choice.age_s or driver.choice.on_edge)))):
            s = replace(s,edge=extra[0],edge_t=extra[1],**({'lane': None} if turning else {}))
            self.bend_stamp = extra[1]
            if extra[1]==self.outer_t:
                self.outer_stamp = extra[1]
            driver.g3_dash = extra[0] if extra[1]==self.dash_stamp else None

        if kind == 'enter' and GUIDE_LINKS and extra:
            self.enter_arc_seen = self.stage_id  # c2.27z9: existing arc found -> existing method only
        if (kind == 'enter' and GUIDE_LINKS and GUIDEFIT and not extra and not self.rt
                and (getattr(self, 'enter_arc_seen', None) != self.stage_id
                     or (self.z20_in and self.z20_entry_lock and s.t-self.z20_entry_lock[0] <= .45)
                     or (self.z20_in and entry_path and entry_path[0] == self.stage_id))):
            fitted = self.guide_follow(s, dt)  # c2.27z10
            if fitted is not None:
                return fitted
        if (kind == 'merge' and MERGEARC and self.task.lane == 'turn_e_to_right' and not self.rt
                and self.released is not None and not extra):
            held = self.merge_follow(s, dt)  # c2.27z13
            if held is not None:
                return held
        # Reject just the raw diagonal before it can enter LK's edge memory.
        if (self.z25_frame is not None and not extra and not self.arc_ref
                and not (self.rt and self.rt.arc) and s.edge is not None
                and s.edge_t >= self.stage_start and 0 <= s.t-s.edge_t <= driver.choice.age_s
                and (s.edge_t == self.z25_rejected or diagonal_edge(self.z25_frame, s.odom, s.edge))):
            if s.edge_t != self.z25_rejected:
                self.z25_hits += 1
                self.z25_rejected = s.edge_t
                if self.z25_hits == 1:
                    self.event('info','z25 top straight: left diagonal edge excluded')
            s = replace(s,edge=None,edge_t=-math.inf)
        out = driver.step(s)
        if out.estop:
            return out
        if out.state=='arrived':
            raise ValueError('LK5 travel limit without visual handoff')
        if not out.route_odom or driver.seen_t < self.stage_start:
            return self.waiting(s,'LK5 has no lane or edge | '+self.bend_check)
        if not self.clear_lane:
            if driver.steady < 2:
                return self.waiting(s,'LK5 waiting for two camera frames')
            self.clear_lane = True
        age = s.t-driver.seen_t
        src = 'camera_' + (driver.source if driver.source in ('vision','edge') else 'memory')
        if kind in CURVE_KINDS and driver.seen_t == self.bend_stamp:
            cap = min(cap,.03)
            if driver.source == 'edge':
                src = 'camera_dash_bend' if self.bend_stamp == self.dash_stamp else 'camera_bend'
            if self.bend_stamp == self.outer_stamp:
                cap = min(cap,.024)
                if driver.source=='edge':
                    src = 'camera_outer_bend'
        # T1 (team LaneKeeper default blind_m 0.10): drive on this run's just-seen lane points.
        if age > 10.0 or driver.travelled-driver.seen_d > max(.25, driver.config.blind_m):  # c2.26 N (lc2.18: 3 s)
            return self.waiting(s,'last camera measurement expired')
        if age > .4:
            src, cap = 'camera_memory', min(cap,.026)
        if kind == 'finish' and STRAIGHT_KEEP:
            kept = self.straight_keep(s, out)
            if kept is not None:
                out, src, cap = kept, 'camera_keep', min(cap, .03)
        dashed = False
        if not self.rt and kind == 'bend' and DASHFIRST and self.task.lane == 'bl_in' and self.bl_near():
            # c2.27z8: the divider dashes are this corner's clearest mark. Use them first.
            dp, nd = self.dash_path(s, 1, need=3)
            if dp is not None and Polyline(dp).length >= .15:
                v, w = pursue(self.lim, Polyline(dp), .045)
                out = replace(out, v=v, w=w, route_odom=apply_all(s.odom, dp))
                src, cap, dashed = 'camera_dashline', .045, True
                if getattr(self, 'dashfirst_note', None) != self.stage_id:
                    self.dashfirst_note = self.stage_id
                    self.event('info', f'c2.27z8 bl_in: steering on the white dash line ({nd} dashes), lane 2 at 9.75 cm, <=4.5 cm/s')
        if (not dashed and kind == 'bend' and BEND_SIDE and self.task.lane == 'bl_in' and self.bl_near()
                and not self.rt
                and driver.seen_t != self.bend_stamp):
            out, src, cap = self.bend_side(s, out, src, cap)
        elif kind == 'finish' and BEND_SIDE and self.lane2_now():
            out, src, cap = self.bend_side(s, out, src, cap)  # c2.27z7: lane 2 centre
        if final:
            # Only slows down. The direction to the goal is never a steering input.
            cap = min(cap,stop_cap(self.lim,math.dist(s.odom[:2],self.trip.goal[:2])-.012))
        return self.checked(s,out,cap,dt,src)

    def straight_keep(self, s, out):
        """c2.27k: on the final straight, remember the camera lane while it is straight;
        if it suddenly bends hard (e.g. toward an island opening) keep that heading <= 0.30 m."""
        if not out.route_odom or len(out.route_odom) < 3:
            return None
        inv = inverse(s.odom)
        pts = [apply(inv, q) for q in out.route_odom]
        ahead = [(x, y) for x, y in pts if .04 < x < .36]
        if len(ahead) < 3:
            return None
        (x0, y0), (x1, y1) = ahead[0], ahead[-1]
        hd = math.atan2(y1-y0, x1-x0)
        dev = max(abs((y-y0)*math.cos(hd) - (x-x0)*math.sin(hd)) for x, y in ahead)
        if dev <= .012 and abs(hd) <= math.radians(20):
            self.keep = (self.stage_id, (*apply(s.odom, (x0, y0)), s.odom[2]+hd), self.d)
            return None
        k = getattr(self, 'keep', None)
        if k is None or k[0] != self.stage_id:
            return None
        hx, hy, hyaw = k[1]
        c, sn = math.cos(hyaw), math.sin(hyaw)
        # lateral offset of the camera path 0.30 m ahead from the remembered straight line
        far = min(pts, key=lambda q: abs(q[0]-.30))
        fx, fy = apply(s.odom, far)
        off = abs(-(fx-hx)*sn + (fy-hy)*c)
        turn = abs(wrap(math.atan2(*reversed([b-a for a, b in zip(ahead[-2], ahead[-1])])) + s.odom[2] - hyaw))
        if off < .06 and turn < math.radians(20):
            return None
        return self.keep_line(s, f'camera lane bent {off*100:.0f} cm / {math.degrees(turn):.0f} deg')

    def keep_line(self, s, why):
        k = getattr(self, 'keep', None)
        if k is None or k[0] != self.stage_id or self.d - k[2] > .30:
            return None
        hx, hy, hyaw = k[1]
        c, sn = math.cos(hyaw), math.sin(hyaw)
        along = (s.odom[0]-hx)*c + (s.odom[1]-hy)*sn
        bx, by = hx+along*c, hy+along*sn
        line = [(bx+.05*i*c, by+.05*i*sn) for i in range(-2, 21)]
        v, w = pursue(self.lim, Polyline(apply_all(inverse(s.odom), line)), .03)
        if getattr(self, 'keep_note', None) != (self.stage_id, k[2]):
            self.keep_note = (self.stage_id, k[2])
            self.event('info', f'final straight: {why}, keeping the last straight camera heading (<=30 cm)')
        return Command(v, w, 'straight_keep', 'camera_keep', line, False,
                       dict(src='camera_keep', kept_m=round(self.d-k[2], 3)))

    def checked(self,s,out,cap,dt,src):
        if not out.route_odom or len(out.route_odom)<2:
            return self.waiting(s,'no camera path')
        if self.rt or self.z15_straight:
            cap = min(cap, self.z15_cap)
        local = Polyline(apply_all(inverse(s.odom),out.route_odom))
        gap = ahead_on_path(s.scan,local,reach=.37,half=.075)
        if not math.isfinite(gap):
            gap = 10.
        cap = min(cap,stop_cap(self.lim,gap-.145))
        speed = min(out.v,cap,ramp(self.lim,self.v,cap,dt))
        if not getattr(self, 'coasting', False):
            self.coast, self.coast_dt = (out, src, s.t, self.d), dt  # lc2.23
            if (src not in ('camera_memory', 'camera_blind', 'camera_keep') and out.v > 0
                    and len(out.route_odom) >= 4):
                try:
                    if (Polyline(out.route_odom).length >= .15 and
                            (not self.rt or (src in ('camera_vision','camera_edge','camera_bend',
                                                     'camera_dash_bend','camera_dashline','camera_outer_bend')
                                             and forward(out.route_odom, s.odom)))):
                        self.z15_best_d = self.d
                        self.best_path = (self.trip, list(out.route_odom), s.t, src)  # c2.27x
                except ValueError:
                    pass
        scale = speed/out.v if out.v>0 else 0.
        self.wait_since = None
        self.v = self.n.brain.v = speed
        if self.last_source != src:
            self.last_source = src
            self.event('info', f'{self.task.kind} steering = {src}')
        pts = out.route_odom
        info = dict(out.info,vision_src=src,vision_id=self.stage_id,gap_m=round(gap,3),
                    vision_path_odom=pts[::max(1,len(pts)//24)])
        return replace(out,v=speed,w=out.w*scale,state=out.state if cap else 'blocked',
                       source=src,info=info)


def vars_from_section(section):
    return dict(mode=section.kind, lane=section.lane, start=section.start,
                end=section.end, side=section.side)
