"""G3 controller. Only a fresh RViz goal after arming starts a trip."""

from __future__ import annotations

import json
import math

import rclpy
from amode_map.export import to_dict
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from amode_drive.brain import Sense
from amode_drive import drivers, scenarios
from amode_drive.lidar import scan_points
NOLIDAR = __import__('os').environ.get('AMODE_G3_NOLIDAR', '1') == '1'  # c2.27y
from amode_drive.plan import DriveMap
from amode_drive.ros.brain_params import PARAMS
from amode_drive.ros.convert import OdomHistory, lane_points, path_msg, pose_of, stamp_s
from left_restart import LeftRestart
from g3_control import Coordinator
from amode_drive.signals import heads_for, parse, phase_at


class BrainNode(Node):
    def __init__(self) -> None:
        if not getattr(type(self), '_entry_r4_interlocked', False):
            raise RuntimeError('Final-map guard hooks missing; start PC 2 with run_drive.sh')
        super().__init__('amode_drive_brain')
        self.p = p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        self.p['scan_x'] = -0.017
        if abs(self.p['scan_yaw'] - math.pi) > .001:
            raise RuntimeError('Check rplidar_link mount: yaw must be pi')
        self.doc = json.load(open(p['map_json'])) if p['map_json'] else to_dict()
        self.full = self.dmap = DriveMap(self.doc)
        self.phases = self.dmap.phases
        self.gate = 'auto' if p['signals'] == 'sim' else p['signals']
        self.brain = None
        self.odom = OdomHistory()
        self.seen, self.seen_t = None, -math.inf  # Seen centerline (LK runs).
        self.stop, self.stop_t = None, -math.inf  # Seen stop line, odom frame.
        self.edge, self.edge_t = None, -math.inf  # Centre from the edge line.
        self.scan, self.heads, self.heads_t = None, {}, -math.inf
        self.t0 = self.now()
        v6 = f'/{p["vehicle"]}/v6'
        self.cmd = self.create_publisher(Twist, p['cmd_topic'], 10)
        self.route = self.create_publisher(
            Path, f'{v6}/planning/approved_odom_route', 1
        )
        self.estop = self.create_publisher(Bool, f'{v6}/control/emergency_stop', 1)
        self.status = self.create_publisher(String, '/amode/drive_status', 1)
        sd = qos_profile_sensor_data
        self.create_subscription(Odometry, p['odom_topic'], self.on_odom, sd)
        self.create_subscription(LaserScan, p['scan_topic'], self.on_scan, sd)
        self.create_subscription(String, p['signals_topic'], self.on_signals, 10)
        self.create_subscription(String, '/amode/mission', self.on_mission, 10)
        self.create_subscription(String, '/amode/stop_line', self.on_stop, 10)
        self.create_subscription(String, '/amode/edge_line', self.on_edge, 10)
        self.create_subscription(String, '/amode/guard_status', self.on_guard, 10)
        self._lane_sub(f'{v6}/vision/lane')
        self.create_timer(1.0 / p['rate_hz'], self.tick)
        self.create_timer(0.5, self.publish_route)
        self.last, self.started = None, None
        self.pending_goal_id = None
        self.goal_id = None
        self.left_stop = LeftRestart()
        self.odom_seen, self.armed = -math.inf, False
        if p['scenario'] not in ('', 'none'):
            raise RuntimeError('Start with scenario:=none and submit a fresh RViz goal')
        self.pending = None
        self.g3 = Coordinator(self)
        self.fms = None  # Main Control link: fms_link.py
        if __import__('os').environ.get('AMODE_FMS') == '1':
            import fms_link
            self.fms = fms_link.attach(self)
        self.get_logger().info(f'camera input {v6}/vision/lane | LK5 + visual turns | guard required')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lane_sub(self, seen_topic: str) -> None:
        try:
            from amode_vision_msgs.msg import LaneObservation
        except ImportError:
            raise RuntimeError('amode_vision_msgs missing; no G3 camera input')
        sd = qos_profile_sensor_data  # The vision stack publishes best effort.
        self.create_subscription(LaneObservation, seen_topic, self.on_seen, sd)

    def on_odom(self, msg: Odometry) -> None:
        if not self.g3.odom(msg):
            return
        self.odom.add(stamp_s(msg.header.stamp), pose_of(msg.pose.pose))
        self.odom_seen = self.now()  # Arrival time: robot and laptop clocks differ.
        v = msg.twist.twist.linear
        self.left_stop.odom(pose_of(msg.pose.pose), math.hypot(v.x, v.y),
                            stamp_s(msg.header.stamp), self.odom_seen)

    def on_scan(self, msg: LaserScan) -> None:
        if not self.g3.scan(msg):
            return
        mount = (self.p['scan_x'], self.p['scan_y'], self.p['scan_yaw'])
        self.scan = scan_points(list(msg.ranges), msg.angle_min, msg.angle_increment,
                                mount, max(msg.range_min, 0.05), msg.range_max)  # fmt: skip
        self.left_stop.scan([] if NOLIDAR else self.scan, stamp_s(msg.header.stamp), self.now())

    def _points(self, msg):
        return lane_points(msg, self.odom, self.p['base_frame'], self.p['odom_frame'])

    def on_seen(self, msg) -> None:
        if not self.g3.camera(msg):
            return
        if ((pts := self._points(msg)) is not None and getattr(pts,'observed_sides',0)
                and min((abs(x-stamp_s(msg.header.stamp)) for x in self.odom.t),default=1.) <= .12):
            self.seen, self.seen_t = pts, stamp_s(msg.header.stamp)

    def on_stop(self, msg: String) -> None:
        try:
            obs = json.loads(msg.data)
            p = float(obs['x']), float(obs['y'])
            stamp = float(obs['t'])
            if all(math.isfinite(x) for x in p) and self.g3.remember('stop',stamp,.40):
                self.stop, self.stop_t = p, stamp
                self.left_stop.spot(p, stamp, self.now())
        except (ValueError, TypeError, KeyError, OverflowError):
            return

    def on_edge(self, msg: String) -> None:
        try:
            obs = json.loads(msg.data)
            pts = [(float(x),float(y)) for x,y in obs['pts']]
            stamp = float(obs['t'])
            if (len(pts) >= 3 and all(math.isfinite(x) for p in pts for x in p)
                    and self.g3.remember('edge',stamp,.40)):
                self.edge, self.edge_t = pts, stamp
        except (ValueError, TypeError, KeyError, OverflowError):
            return

    def on_guard(self, msg: String) -> None:
        armed = bool(json.loads(msg.data).get('armed'))
        self.armed = armed

    def on_signals(self, msg: String) -> None:
        if heads := parse(msg.data, self.phases):
            self.heads, self.heads_t = heads, self.now()

    def on_mission(self, msg: String) -> None:
        if self.fms is not None:  # Main Control starts, holds and resumes the run.
            return self.fms.on_mission(msg.data)
        # Other PC3 tools may request a stop but may not start/resume this runner.
        try:
            verb = json.loads(msg.data).get('cmd')
        except (ValueError,AttributeError):
            return
        if verb in ('stop','cancel','hold'):
            self.g3.finish('external ' + verb)
        elif self.g3.trip is not None:
            self.g3.finish('conflicting mission publisher')

    def _apply(self, odom) -> None:
        c, self.pending = self.pending, None
        if c.cmd == 'start':
            self.goal_id = self.pending_goal_id
            self.started = c
            # No graph driver can be constructed by a motion command.
            key = 'LK5' if c.name == 'G3' else c.name
            sc = scenarios.SCENARIOS.get(key)
            if key not in ('LK5', 'VLC', 'V2L', 'V2R') or not sc or not sc.road.startswith('vision'):
                self.g3.finish('unexpected controller')
                return
            self.brain = drivers.keeper_for(sc, self.gate)
            if key == 'LK5':
                self.brain.config.limits.v_max = .060
                self.brain.config.lost_s = .75
                self.brain.config.blind_m = .045
            stops = []
            if c.name == 'V2R':
                self.brain.final_map_right_goal_id = self.goal_id
            if c.name == 'V2L':
                self.brain.final_map_left_goal_id = self.goal_id
            if c.name in ('V2L', 'V2R'):
                self.brain.junction.config.head = self.g3.signal()
            line = self.left_stop.start(self.goal_id if c.name == 'V2L' else None, self.now())
            self.brain.start(stops, odom, key)
            if key == 'VLC':
                # Sensor-header timestamps, shared only on the brain executor.
                self.brain.capture_history = self.odom
            if line is not None:
                self.brain.junction.lines.line = line
                self.brain.fm_retry = self.left_stop
                self.get_logger().info('V2L: same verified stop, rechecking signal and current camera')
            self.get_logger().info(f'start {key} | visual steering')
        elif c.cmd in ('stop', 'resume'):
            self.brain.hold(c.cmd == 'stop')
        elif c.cmd == 'cancel':
            if not self.left_stop.proof:
                self.left_stop.start(None, self.now())
            self.brain = None
            self.goal_id = None
            self.started = None

    def junction_status(self):
        if not self.started or self.started.name not in ('V2L', 'V2R'):
            return {}
        # Each start creates a new driver. _cross emits 'exit' only on a
        # successful leave(), including the control tick of the handoff itself.
        confirmed = any(event == 'exit' for _, event in self.brain.events)
        return {'goal_id': self.goal_id, 'turn_scenario': self.started.name,
                'outlet_confirmed': confirmed}

    def tick(self) -> None:
        odom = self.odom.latest
        if odom is None:
            return self.cmd.publish(Twist())
        if self.pending is not None:
            self._apply(odom)
        t = self.now()
        if self.p['signals'] == 'sim':
            heads = heads_for(phase_at(t - self.t0), self.phases)
            self.heads, self.heads_t = heads, t
        old = t - self.odom_seen > 0.3
        lane, lane_t = self.seen, self.seen_t
        sense = Sense(t, odom, lane, lane_t, [] if NOLIDAR else self.scan, self.heads, self.heads_t,
                      stop=self.stop, stop_t=self.stop_t, edge=self.edge,
                      edge_t=self.edge_t)  # fmt: skip
        out = self.g3.step(sense)
        out = self.last = self.g3.verify_departure(out, old)
        if getattr(self.brain, 'final_map_left', False):
            if not old and out.state in ('line','signal_wait') and not out.estop and out.v == out.w == 0.:
                self.left_stop.capture(self.brain, t)
            if self.brain.junction.passed and (out.v or out.w):
                self.left_stop.depart()
                self.brain.fm_retry = None
        twist = Twist()
        if not old:  # Stale odometry: send zero, never extrapolate.
            twist.linear.x, twist.angular.z = out.v, out.w
        self.cmd.publish(twist)
        self.estop.publish(Bool(data=out.estop))
        info = {'state': out.state, 'source': out.source, 'v': round(out.v, 3),
                'w': round(out.w, 3), 'odom_stale': old, **out.info}  # fmt: skip
        info['mission'] = getattr(self.started, 'name', None)
        if self.left_stop.proof:
            info['left_stop'] = 'rechecked' if self.left_stop.borrowed else 'observed'
        info.update(self.junction_status())
        info.update(self.g3.status())
        if self.fms is not None:
            info['g3_state'] = info['state']
            info.update(self.fms.status())
        self.status.publish(String(data=json.dumps(info, default=float)))

    def publish_route(self) -> None:
        if self.last is not None and self.last.route_odom:
            pts, stamp = self.last.route_odom, self.get_clock().now().to_msg()
            self.route.publish(path_msg(pts, self.p['odom_frame'], stamp))


def main() -> None:
    rclpy.init()
    node = BrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():  # Ctrl+C already closed the context: nothing to send.
            node.cmd.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
