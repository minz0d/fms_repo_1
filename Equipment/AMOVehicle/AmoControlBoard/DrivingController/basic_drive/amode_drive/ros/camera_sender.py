"""Pinky side: send camera JPEGs to the laptop over UDP (no retransmission).

Two sources:
- rpicam (default): runs `rpicam-vid` 640x480, rotated 180 degrees, MJPEG,
  like the team's lane camera. Nothing else may hold the camera.
- topic: forwards the JPEGs of a CompressedImage topic, no re-encoding.

    python3 -m amode_drive.ros.camera_sender --ros-args -p host:=192.168.0.10
"""

from __future__ import annotations

import socket
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from amode_drive.frames import Frame, split

PARAMS = {
    'host': '',  # Laptop address; required.
    'port': 47000,
    'vehicle': 1,
    'source': 'rpicam',  # rpicam or topic
    'topic': '/camera/image_raw/compressed',
    'fps': 15,
    'rotation': 180,
}
SOI, EOI = b'\xff\xd8', b'\xff\xd9'


class CameraSender(Node):
    def __init__(self) -> None:
        super().__init__('amode_camera_sender')
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        if not self.p['host']:
            raise SystemExit('set the laptop address: -p host:=<ip>')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
        self.addr = (self.p['host'], int(self.p['port']))
        self.seq, self.sent, self.proc = 0, 0, None
        if self.p['source'] == 'topic':
            self.create_subscription(
                CompressedImage, self.p['topic'], self.on_image, qos_profile_sensor_data
            )
        else:
            threading.Thread(target=self.rpicam, daemon=True).start()
        self.create_timer(5.0, self.report)

    def send(self, jpeg: bytes, capture_ns: int) -> None:
        frame = Frame(
            int(self.p['vehicle']), self.seq, capture_ns, time.time_ns(), jpeg
        )
        self.seq = (self.seq + 1) % (1 << 32)
        try:
            for datagram in split(frame):
                self.sock.sendto(datagram, self.addr)
            self.sent += 1
        except (OSError, ValueError) as e:
            self.get_logger().warn(f'send failed: {e}', throttle_duration_sec=2.0)

    def on_image(self, msg: CompressedImage) -> None:
        cap = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.send(bytes(msg.data), cap)

    def rpicam(self) -> None:
        cmd = ['rpicam-vid', '--nopreview', '--timeout', '0', '--width', '640',
               '--height', '480', '--rotation', str(self.p['rotation']),
               '--framerate', str(self.p['fps']), '--codec', 'mjpeg', '--flush',
               '--output', '-']  # fmt: skip
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
        except OSError as e:
            self.get_logger().error(f'cannot start rpicam-vid: {e}')
            return
        buf = bytearray()
        while chunk := self.proc.stdout.read1(65536):
            buf.extend(chunk)
            while True:
                start = buf.find(SOI)
                end = buf.find(EOI, start + 2) if start >= 0 else -1
                if start < 0 or end < 0:
                    if len(buf) > 2_000_000:
                        buf.clear()
                    break
                # Taken about half a frame before it was complete.
                cap = time.time_ns() - 500_000_000 // int(self.p['fps'])
                self.send(bytes(buf[start : end + 2]), cap)
                del buf[: end + 2]
        self.get_logger().error(
            'rpicam-vid stopped (is another program using the camera?)'
        )

    def report(self) -> None:
        note = ''
        if self.proc and self.proc.poll() is not None:
            note = f' (rpicam-vid exited with code {self.proc.returncode})'
        elif self.proc and not self.sent:
            note = ' (no JPEG from rpicam-vid yet; see its messages above)'
        self.get_logger().info(f'{self.sent} frames sent to {self.addr}{note}')

    def close(self) -> None:
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()


def main() -> None:
    rclpy.init()
    node = CameraSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
