"""Laptop side: UDP camera frames -> sensor_msgs/Image (bgr8) for the vision stack.

Publishes /<vehicle>/camera/image_raw with the capture time as the stamp when
the robot and laptop clocks agree (chrony). If they do not, the stamp is the
arrival time minus the measured delay, and a warning repeats until the clocks
are fixed, because the vision stack checks stamps against odometry.

    python3 -m amode_drive.ros.camera_receiver --ros-args -p vehicle:=pinky_1
"""

from __future__ import annotations

import socket
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from amode_drive.frames import Assembler, ClockWatch
from signal_v2.bus import offer

PARAMS = {
    'vehicle': 'pinky_1',
    'port': 47000,
    'frame_id': 'camera_optical_frame',
    'stamp': 'auto',  # auto, capture or arrival
}


def to_time(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class CameraReceiver(Node):
    def __init__(self) -> None:
        super().__init__('amode_camera_receiver')
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        topic = f'/{self.p["vehicle"]}/camera/image_raw'
        self.pub = self.create_publisher(Image, topic, qos_profile_sensor_data)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 21)
        self.sock.bind(('0.0.0.0', int(self.p['port'])))
        self.sock.setblocking(False)
        self.asm, self.clock = Assembler(), ClockWatch()
        self.frames = 0
        self.create_timer(0.003, self.poll)
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'UDP {self.p["port"]} -> {topic}')

    def poll(self) -> None:
        newest = None
        for _ in range(500):
            try:
                data = self.sock.recv(65535)
            except BlockingIOError:
                break
            frame = self.asm.push(data)
            if frame is not None:
                self.clock.add(time.time_ns(), frame.send_ns)
                newest = frame  # Latest frame wins; older ones are skipped.
        if newest is not None:
            self.publish(newest)

    def publish(self, frame) -> None:
        img = cv2.imdecode(np.frombuffer(frame.jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        try:  # lc2.13: crosswalk / school-zone bars are removed from every frame
            import zebra_mask
            zebra_mask.blank(img)
        except ImportError:
            pass
        mode = self.p['stamp']
        if mode == 'auto':
            mode = 'capture' if self.clock.synced() else 'arrival'
        if mode == 'capture':
            stamp = frame.capture_ns
        else:  # Sender's own capture-to-send delay plus the smallest network delay.
            stamp = time.time_ns() - (frame.send_ns - frame.capture_ns) - 3_000_000
        offer(frame, stamp)
        msg = Image()
        msg.header.stamp = to_time(stamp)
        msg.header.frame_id = self.p['frame_id']
        msg.height, msg.width = img.shape[:2]
        msg.encoding, msg.is_bigendian = 'bgr8', 0
        msg.step = msg.width * 3
        msg.data = img.tobytes()
        self.pub.publish(msg)
        self.frames += 1

    def report(self) -> None:
        off_ms = self.clock.offset_ns / 1e6
        self.get_logger().info(
            f'{self.frames} frames, {self.asm.dropped} incomplete dropped, '
            f'clock offset+delay {off_ms:.0f} ms'
        )
        if self.clock.samples and not self.clock.synced():
            self.get_logger().warn('robot and laptop clocks differ: run chrony')


def main() -> None:
    rclpy.init()
    node = CameraReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
