"""Driving laptop: receive the AI Interface PC's results and feed the brain.

The AI PC posts `amo.vision-results.v1` JSON to http://<this laptop>:<port>/vision/results
(AMO_DRIVING_HTTP_URL on that PC). Published here:
- /amode/signals     {"heads": {"<head>": "RED|YELLOW|GREEN"}, "source": "vision"}
                     at 5 Hz while a light is seen (see SignalFilter)
- /amode/speed_sign  {"kmh": 30, "v": 0.06} each time a known sign is seen
- /amode/vision_status once a second: counts, last light, result age

    python3 -m amode_drive.ros.vision_bridge --ros-args -p port:=8080
"""

from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from amode_drive.vision_link import (
    RESULT_PATH,
    SIGN_SPEEDS,
    SignalFilter,
    nearest_light,
    nearest_sign,
    read_result,
)

PARAMS = {
    'bind': '0.0.0.0',
    'port': 8080,
    'head': 'TL-W',  # Signal head the seen light stands for (board crossing).
    'robot_id': '',  # Only this robot's results; empty: any.
    'signals_topic': '/amode/signals',
    'green_confirm': 2,
    'hold_s': 1.0,
}


class VisionBridge(Node):
    def __init__(self) -> None:
        super().__init__('amode_vision_bridge')
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        self.lock = threading.Lock()
        self.filter = SignalFilter(
            int(self.p['green_confirm']), float(self.p['hold_s'])
        )
        self.counts = {'ok': 0, 'refused': 0, 'other_robot': 0}
        self.last: dict = {}
        self.signals = self.create_publisher(String, self.p['signals_topic'], 10)
        self.sign = self.create_publisher(String, '/amode/speed_sign', 10)
        self.status = self.create_publisher(String, '/amode/vision_status', 1)
        self.create_timer(0.2, self.publish_heads)
        self.create_timer(1.0, self.publish_status)
        self.server = ThreadingHTTPServer(
            (self.p['bind'], int(self.p['port'])), self.handler()
        )
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(
            f'waiting for AI PC results on http://{self.p["bind"]}:{self.p["port"]}{RESULT_PATH}'
        )

    def handler(self):
        bridge = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self) -> None:  # noqa: N802 (http.server name)
                if self.path != RESULT_PATH:
                    return self.send_error(404)
                size = int(self.headers.get('Content-Length') or 0)
                code = bridge.take(self.rfile.read(size) if size > 0 else b'')
                self.send_response(code)
                self.end_headers()

            def do_GET(self) -> None:  # noqa: N802
                if self.path != '/health':
                    return self.send_error(404)
                body = json.dumps(bridge.report()).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(body)

            def log_message(
                self, *args
            ) -> None:  # Results arrive several times a second.
                pass

        return Handler

    def take(self, body: bytes) -> int:
        try:
            doc = read_result(body)
        except ValueError:  # json.JSONDecodeError is a ValueError too.
            with self.lock:
                self.counts['refused'] += 1
            return 400
        now = time.monotonic()
        with self.lock:
            if self.p['robot_id'] and doc['robot_id'] != self.p['robot_id']:
                self.counts['other_robot'] += 1
                return 204
            light = nearest_light(doc['results'])
            kmh = nearest_sign(doc['results'])
            self.filter.update(light, now)
            self.counts['ok'] += 1
            self.last = {'at': now, 'light': light, 'sign': kmh, 'robot': doc['robot_id'],
                         'errors': doc.get('errors') or {}}  # fmt: skip
        if kmh is not None:
            self.sign.publish(
                String(data=json.dumps({'kmh': kmh, 'v': SIGN_SPEEDS[kmh]}))
            )
        return 204

    def publish_heads(self) -> None:
        with self.lock:
            state = self.filter.current(time.monotonic())
        if state is not None:
            doc = {'heads': {self.p['head']: state}, 'source': 'vision'}
            self.signals.publish(String(data=json.dumps(doc)))

    def report(self) -> dict:
        now = time.monotonic()
        with self.lock:
            last = dict(self.last)
            out = {
                **self.counts,
                'signal': self.filter.current(now),
                'head': self.p['head'],
            }
        if last:
            out.update(age_s=round(now - last.pop('at'), 2), **last)
        return out

    def publish_status(self) -> None:
        self.status.publish(String(data=json.dumps(self.report())))

    def close(self) -> None:
        self.server.shutdown()
        self.server.server_close()


def main() -> None:
    rclpy.init()
    node = VisionBridge()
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
