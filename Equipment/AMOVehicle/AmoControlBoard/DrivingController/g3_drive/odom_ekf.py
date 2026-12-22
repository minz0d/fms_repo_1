"""ROS node of the odometry fusion (odom_fusion.Fusion), AMODE_FMS_EKF=1.

Subscribes /odom (wheel), the gyro (AMODE_FMS_IMU, default /imu) and
/amode/drive_status; publishes /odom_ekf and relays /odom on /odom_wheel.
Started by g3_vision.launch.py inside the drive container.
"""

from __future__ import annotations

import json
import math
import os

from odom_fusion import REALIGN_STATES, Fusion


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    imu_topic = os.environ.get('AMODE_FMS_IMU', '/imu')

    class OdomEkf(Node):
        def __init__(self):
            super().__init__('amode_odom_ekf')
            self.f = Fusion()
            self.state = 'idle'
            self.imu_seen = False
            sd = qos_profile_sensor_data
            self.out = self.create_publisher(Odometry, '/odom_ekf', sd)
            self.raw = self.create_publisher(Odometry, '/odom_wheel', sd)
            self.create_subscription(Odometry, '/odom', self.on_odom, sd)
            self.create_subscription(Imu, imu_topic, self.on_imu, sd)
            self.create_subscription(String, '/amode/drive_status', self.on_status, 10)
            self.create_timer(5.0, self.check_imu)
            self.get_logger().info(
                f'odometry fusion on | wheel /odom + gyro {imu_topic}'
            )

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def check_imu(self):
            if self.imu_seen is False:  # Said once; None afterwards.
                self.get_logger().warn(f'no gyro on {imu_topic}: wheel odometry only')
                self.imu_seen = None
            for note in self.f.notes:
                self.get_logger().info(note)
            self.f.notes.clear()

        def on_status(self, msg):
            try:
                self.state = json.loads(msg.data).get('state', self.state)
            except (ValueError, AttributeError):
                pass

        def on_imu(self, msg):
            self.imu_seen = True
            self.f.gyro(msg.angular_velocity.z, self.now())

        def on_odom(self, msg):
            self.raw.publish(msg)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
            )
            t = self.now()  # Arrival time for the gyro match; the stamp is kept.
            if not all(math.isfinite(v) for v in (p.x, p.y, yaw)):
                return
            x, y, fyaw = self.f.wheel((p.x, p.y, yaw), t)
            if self.state in REALIGN_STATES and self.f.at_rest(t):
                d, a = self.f.realign()
                if d > 0.002 or abs(a) > math.radians(0.2):
                    self.get_logger().info(
                        f'realigned on the wheel pose at rest: fusion had moved '
                        f'{d * 100:.1f} cm, {math.degrees(a):+.1f} deg'
                    )
                x, y, fyaw = self.f.pose
            out = Odometry()
            out.header, out.child_frame_id = msg.header, msg.child_frame_id
            out.pose.pose.position.x, out.pose.pose.position.y = x, y
            out.pose.pose.position.z = p.z
            out.pose.pose.orientation.z = math.sin(fyaw / 2)
            out.pose.pose.orientation.w = math.cos(fyaw / 2)
            out.pose.covariance = msg.pose.covariance
            out.twist = msg.twist
            if self.f.rate or msg.twist.twist.angular.z:
                out.twist.twist.angular.z = self.f.rate
            self.out.publish(out)

    rclpy.init()
    node = OdomEkf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
