"""Laptop driving brain: vision lane + map + LiDAR + signals -> /amode/cmd_vel.

Runs next to the vision stack; motion needs the armed Pinky guard, and a run
(re)starts where the robot stands when the guard is armed.
    python3 -m amode_drive.ros.brain_node --ros-args -p scenario:=F1
"""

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

from amode_drive import commands
from amode_drive.brain import Brain, BrainConfig, Sense
from amode_drive.drivers import make_driver
from amode_drive.lidar import scan_points
from amode_drive.plan import DriveMap
from amode_drive.ros.brain_params import PARAMS
from amode_drive.ros.convert import (
    OdomHistory,
    lane_points,
    lane_subscriptions,
    path_msg,
    pose_of,
    stamp_s,
)
from amode_drive.scenarios import SCENARIOS
from amode_drive.signals import heads_for, parse, phase_at


class BrainNode(Node):
    def __init__(self) -> None:
        super().__init__('amode_drive_brain')
        self.p = p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        self.doc = json.load(open(p['map_json'])) if p['map_json'] else to_dict()
        self.full = self.dmap = DriveMap(self.doc)
        self.gate = 'auto' if p['signals'] == 'sim' else p['signals']
        self.brain = Brain(self.dmap, BrainConfig(gate_mode=self.gate))
        self.odom = OdomHistory()
        self.lane, self.lane_t = None, -math.inf  # Vision stack's local path.
        self.seen, self.seen_t = None, -math.inf  # Seen centerline (LK runs).
        self.stop, self.stop_t = None, -math.inf  # Seen stop line, odom frame.
        self.edge, self.edge_t = None, -math.inf  # Centre from the edge line.
        self.scan, self.heads, self.heads_t = None, {}, -math.inf
        self.sign_v = math.inf  # Last speed sign seen; holds until the next one.
        self.t0 = self.now()
        v6 = f'/{p["vehicle"]}/v6'
        lane_topic = p['lane_topic'] or f'{v6}/planning/local_path'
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
        self.create_subscription(String, '/amode/speed_sign', self.on_sign, 10)
        lane_subscriptions(self, lane_topic, f'{v6}/vision/lane')
        self.create_timer(1.0 / p['rate_hz'], self.tick)
        self.create_timer(0.5, self.publish_route)
        self.last, self.started = None, None
        self.odom_seen, self.armed = -math.inf, False
        start = {'cmd': 'start', 'scenario': p['scenario']}
        auto = p['scenario'] not in ('', 'none')
        self.pending = commands.parse(json.dumps(start)) if auto else None
        self.get_logger().info(f'lane input {lane_topic}; motion needs the armed guard')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        self.odom.add(stamp_s(msg.header.stamp), pose_of(msg.pose.pose))
        self.odom_seen = self.now()  # Arrival time: robot and laptop clocks differ.

    def on_scan(self, msg: LaserScan) -> None:
        mount = (self.p['scan_x'], self.p['scan_y'], self.p['scan_yaw'])
        self.scan = scan_points(list(msg.ranges), msg.angle_min, msg.angle_increment,
                                mount, max(msg.range_min, 0.05), msg.range_max)  # fmt: skip

    def _points(self, msg):
        return lane_points(msg, self.odom, self.p['base_frame'], self.p['odom_frame'])

    def on_lane(self, msg) -> None:
        if (pts := self._points(msg)) is not None:
            self.lane, self.lane_t = pts, self.now()

    def on_seen(self, msg) -> None:
        if (pts := self._points(msg)) is not None:
            self.seen, self.seen_t = pts, self.now()

    def on_stop(self, msg: String) -> None:
        self.stop, self.stop_t = (
            tuple(json.loads(msg.data)[k] for k in 'xy'),
            self.now(),
        )

    def on_edge(self, msg: String) -> None:
        pts = [tuple(p) for p in json.loads(msg.data)['pts']]
        self.edge, self.edge_t = pts, self.now()

    def on_guard(self, msg: String) -> None:
        armed = bool(json.loads(msg.data).get('armed'))
        if armed and not self.armed and self.started:  # Placed, then armed:
            self.pending = self.started  # the run starts here, not at launch.
        self.armed = armed

    def on_signals(self, msg: String) -> None:
        if heads := parse(msg.data, self.dmap.phases):
            self.heads, self.heads_t = heads, self.now()

    def on_sign(self, msg: String) -> None:
        self.sign_v = float(json.loads(msg.data)['v'])

    def on_mission(self, msg: String) -> None:
        try:
            self.pending = commands.parse(msg.data, frozenset(self.dmap.graph.lanes))
        except ValueError as e:
            self.get_logger().error(f'mission refused: {e}')

    def _apply(self, odom) -> None:
        c, self.pending = self.pending, None
        if c.cmd == 'start':
            self.started, self.sign_v = c, math.inf
            current = self.brain
            moving = self.last is not None and abs(self.last.v) > 0.005
            if (
                moving
                and isinstance(current, Brain)
                and current.mission is not None
                and c.name not in SCENARIOS
                and current.retarget(list(c.stops), odom, c.name)
            ):
                # Same map, new stops, belief kept (Main Control re-route or a
                # re-sent drive): no re-anchor while the robot may be moving.
                self.get_logger().info(f'retarget {c.name}: from {c.stops[0]}')
                return
            self.brain, self.dmap, stops = make_driver(
                c.name, list(c.stops), self.full, self.doc, self.gate
            )
            self.brain.start(stops, odom, c.name)
            self.get_logger().info(f'start {c.name}: from {stops[0]}')
        elif c.cmd in ('stop', 'resume'):
            self.brain.hold(c.cmd == 'stop')
        elif c.cmd == 'close' and isinstance(self.brain, Brain) and self.brain.mission:
            pose = self.brain.loc.to_map(odom)
            if not self.brain.mission.close(c.lanes, pose):
                self.get_logger().error('no route around the closed lanes')
        elif c.cmd == 'change' and hasattr(self.brain, 'request_change'):
            self.brain.request_change(c.side)
        elif c.cmd == 'cancel':
            self.brain = Brain(self.dmap, BrainConfig(gate_mode=self.gate))

    def tick(self) -> None:
        odom = self.odom.latest
        if odom is None:
            return self.cmd.publish(Twist())
        if self.pending is not None:
            self._apply(odom)
        t = self.now()
        if self.p['signals'] == 'sim':
            heads = heads_for(phase_at(t - self.t0), self.dmap.phases)
            self.heads, self.heads_t = heads, t
        old = t - self.odom_seen > 0.3
        keep = getattr(self.brain, 'uses_seen_lane', False)
        lane, lane_t = (self.seen, self.seen_t) if keep else (self.lane, self.lane_t)
        sense = Sense(t, odom, lane, lane_t, self.scan, self.heads, self.heads_t,
                      stop=self.stop, stop_t=self.stop_t, edge=self.edge,
                      edge_t=self.edge_t, sign_v=self.sign_v)  # fmt: skip
        out = self.last = self.brain.step(sense)
        twist = Twist()
        if not old:  # Stale odometry: send zero, never extrapolate.
            twist.linear.x, twist.angular.z = out.v, out.w
        self.cmd.publish(twist)
        self.estop.publish(Bool(data=out.estop))
        info = {'state': out.state, 'source': out.source, 'v': round(out.v, 3),
                'w': round(out.w, 3), 'odom_stale': old, **out.info}  # fmt: skip
        info['mission'] = getattr(self.brain.mission, 'name', None)
        loc = getattr(self.brain, 'loc', None)
        if loc is not None and loc.ready:  # Map pose for the vehicle agent.
            info['map_pose'] = [round(v, 4) for v in loc.to_map(odom)]
        self.status.publish(String(data=json.dumps(info)))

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
