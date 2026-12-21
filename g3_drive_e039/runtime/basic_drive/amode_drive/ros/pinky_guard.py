"""Pinky side safety gate between the laptop brain and the motors.

/amode/cmd_vel (from the laptop) -> /cmd_vel (to the Pinky driver), only while
armed. Disarmed at start (motion disabled by default). Stops the robot when
commands stop arriving (Wi-Fi loss), when something is right in front, and
clamps speed. Standard messages only, so it runs on the Pinky without a build.

    python3 -m amode_drive.ros.pinky_guard          # disarmed
    ros2 topic pub --once /amode/arm std_msgs/msg/Bool "{data: true}"
"""

from __future__ import annotations

import json
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

PARAMS = {
    'armed': False,
    'timeout_s': 0.5,
    'disarm_after_s': 2.0,  # No commands this long (laptop restarted): disarm.
    'max_v': 0.12,
    'max_w': 0.8,
    'stop_m': 0.05,  # Front bumper to obstacle.
    'half_length': 0.073,
    'half_width': 0.07,  # Wider caught the robot itself on the board.
    'scan_x': 0.0,
    'scan_yaw': 0.0,
    'in_topic': '/amode/cmd_vel',
    'out_topic': '/cmd_vel',
}


def blocked(ranges, angle_min, step, p) -> bool:
    for i, r in enumerate(ranges):
        if not 0.03 < r < 1.0 or math.isnan(r):
            continue
        a = p['scan_yaw'] + angle_min + i * step
        x, y = p['scan_x'] + r * math.cos(a), r * math.sin(a)
        if abs(y) < p['half_width'] and 0 < x - p['half_length'] < p['stop_m']:
            return True
    return False


class PinkyGuard(Node):
    def __init__(self) -> None:
        super().__init__('amode_pinky_guard')
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        self.armed = bool(self.p['armed'])
        self.last_cmd: Twist | None = None
        self.last_t = -math.inf
        self.block = False
        self.zeros = 0
        self.out = self.create_publisher(Twist, self.p['out_topic'], 10)
        self.state = self.create_publisher(String, '/amode/guard_status', 1)
        self.create_subscription(Twist, self.p['in_topic'], self.on_cmd, 10)
        self.create_subscription(Bool, '/amode/arm', self.on_arm, 10)
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data
        )
        self.create_timer(0.05, self.tick)
        self.create_timer(0.5, self.report)
        self.get_logger().info(f'guard ready, armed={self.armed}')

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg: Twist) -> None:
        self.last_cmd, self.last_t = msg, self.now()

    def on_arm(self, msg: Bool) -> None:
        self.armed = bool(msg.data)
        self.get_logger().warn(f'armed={self.armed}')

    def on_scan(self, msg: LaserScan) -> None:
        self.block = blocked(msg.ranges, msg.angle_min, msg.angle_increment, self.p)

    def tick(self) -> None:
        age = self.now() - self.last_t
        if self.armed and age > self.p['disarm_after_s']:
            self.armed = False  # Never drive off by itself when commands return.
            self.get_logger().warn('no commands: disarmed')
        fresh = age <= self.p['timeout_s']
        if not (self.armed and fresh and self.last_cmd):
            if self.zeros < 20:  # Say stop for a second, then stay quiet.
                self.out.publish(Twist())
                self.zeros += 1
            return
        self.zeros = 0
        cmd = Twist()
        v = max(-self.p['max_v'], min(self.p['max_v'], self.last_cmd.linear.x))
        if self.block and v > 0:
            v = 0.0
        cmd.linear.x = v
        cmd.angular.z = max(-self.p['max_w'], min(self.p['max_w'],
                                                  self.last_cmd.angular.z))  # fmt: skip
        self.out.publish(cmd)

    def report(self) -> None:
        age = self.now() - self.last_t
        doc = {'armed': self.armed, 'cmd_age_s': round(min(age, 99.0), 2),
               'front_blocked': self.block}  # fmt: skip
        self.state.publish(String(data=json.dumps(doc)))


def main() -> None:
    rclpy.init()
    node = PinkyGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():  # Ctrl+C already closed the context: nothing to send.
            node.out.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
