"""Laptop: stop lines and the road's edge line in the camera image (odom).

Publishes JSON {"x", "y"} (near edge of the line on the robot's centre line,
odom frame, at the capture time), "d" (metres ahead of the base then), "yaw"
and "t" (capture stamp, seconds). Nothing is published while no line is seen.
/amode/edge_line: JSON {"pts": lane centre guessed from the edge line, odom
frame, "t"}. With debug on, /<vehicle>/amode/stop_line_debug shows the stop
line (red box), the edge line (blue) and the centre guess (yellow).

    python3 -m amode_drive.ros.stopline_node --ros-args \
        -p calibration:=/opt/amode_calib.yaml
"""

from __future__ import annotations

import json

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from amode_drive.edgeline import centre_guess
from amode_drive.geometry import apply, apply_all
from amode_drive.ros.convert import OdomHistory, pose_of, stamp_s
from amode_drive.stopline import Ground, find

PARAMS = {
    'vehicle': 'pinky_1',
    'calibration': '/opt/amode_calib.yaml',
    'odom_topic': '/odom',
    'max_distance': 0.65,  # Further lines are too uncertain to use.
    'edge_shift': 0.08,  # Edge line's near edge to the lane centre (m).
    'debug': True,
}


class StopLineNode(Node):
    def __init__(self) -> None:
        super().__init__('amode_stop_line')
        self.p = p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        with open(p['calibration']) as f:
            self.ground = Ground(yaml.safe_load(f))
        self.odom = OdomHistory()
        sd = qos_profile_sensor_data
        image = f'/{p["vehicle"]}/camera/image_raw'
        self.create_subscription(Image, image, self.on_image, sd)
        self.create_subscription(Odometry, p['odom_topic'], self.on_odom, sd)
        self.pub = self.create_publisher(String, '/amode/stop_line', 10)
        self.edge_pub = self.create_publisher(String, '/amode/edge_line', 10)
        self.dbg = self.create_publisher(
            Image, f'/{p["vehicle"]}/amode/stop_line_debug', sd
        )
        self.get_logger().info(f'{image} -> /amode/stop_line, horizon row '
                               f'{self.ground.horizon}')  # fmt: skip

    def on_odom(self, msg: Odometry) -> None:
        self.odom.add(stamp_s(msg.header.stamp), pose_of(msg.pose.pose))

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in ('bgr8', 'rgb8') or msg.step < msg.width * 3:
            return
        data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = data[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        line = find(img, self.ground)
        t = stamp_s(msg.header.stamp)
        nearest = min((abs(z-t) for z in self.odom.t), default=1.)
        pose = self.odom.at(t) if nearest <= .12 else None
        if line is not None and line.distance <= self.p['max_distance'] and pose:
            x, y = apply(pose, (line.distance, 0.0))
            doc = {'x': round(x, 4), 'y': round(y, 4), 'd': round(line.distance, 4),
                   'yaw': round(line.yaw, 3), 't': round(t, 3)}  # fmt: skip
            self.pub.publish(String(data=json.dumps(doc)))
        # Pair the guide worker with this image, not the last callback wall time.
        self.ground.road_stamp_ns = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        self.ground.road_pose = pose
        edge = centre_guess(img, self.ground, self.p['edge_shift'])
        if edge is not None and pose:
            pts = [[round(a, 4), round(b, 4)] for a, b in apply_all(pose, edge[1])]
            self.edge_pub.publish(String(data=json.dumps({'pts': pts, 't': t})))
        if self.p['debug'] and self.dbg.get_subscription_count():
            self._debug(msg, img, line, edge)

    def _debug(self, msg: Image, img: np.ndarray, line, edge) -> None:
        out = img.copy()
        for pts, colour in zip(edge or (), ((255, 0, 0), (0, 255, 255)), strict=False):
            for p in pts:
                if (q := self.ground.pixel(*p)) is not None:
                    cv2.circle(out, q, 3, colour, -1)
        cv2.line(out, (0, self.ground.horizon), (out.shape[1], self.ground.horizon),
                 (255, 0, 0), 1)  # fmt: skip
        if line is not None:
            top, bottom = line.rows
            cv2.rectangle(out, (0, top), (out.shape[1] - 1, bottom), (0, 0, 255), 2)
            cv2.putText(out, f'stop line {line.distance * 100:.0f} cm',
                        (10, max(top - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (0, 0, 255), 2)  # fmt: skip
        dbg = Image(header=msg.header, height=out.shape[0], width=out.shape[1])
        dbg.encoding, dbg.step, dbg.data = 'bgr8', out.shape[1] * 3, out.tobytes()
        self.dbg.publish(dbg)


def main() -> None:
    rclpy.init()
    node = StopLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
