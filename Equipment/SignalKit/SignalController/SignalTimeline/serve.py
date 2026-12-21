"""Serve the signal timeline and the ESP32 control API on loopback."""

import argparse
import json
import os
from hmac import compare_digest
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Condition, Lock, Thread
from time import monotonic
from urllib.parse import urlsplit

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from recovery import RecoverRed
from std_msgs.msg import String

ASSETS = {'/', '/index.html', '/timeline.css', '/timeline.js', '/map-g3.webp'}
COMMANDS = {'ARM HIGH', 'RED', 'YELLOW', 'GREEN', 'OFF', 'DISARM'}
TOPICS = {
    'A': '/esp32_signal_demo',
    'B': '/esp32_signal_demo/b',
    'C': '/esp32_signal_demo/c',
}
RELEASE_COLORS = {'GREEN', 'YELLOW'}
STALE_AFTER = 2.0


class SignalChannel:
    def __init__(self, node, head, topic):
        self.head = head
        self._changed = Condition()
        self._state = {}
        self._seen_at = float('-inf')
        self._sequence = 0
        self._publisher = node.create_publisher(String, f'{topic}/cmd', 10)
        node.create_subscription(
            String, f'{topic}/state', self._receive, qos_profile_sensor_data
        )

    def _receive(self, message):
        state = dict(item.split('=', 1) for item in message.data.split() if '=' in item)
        if (
            not {'color', 'mode', 'command', 'result'}.issubset(state)
            or state.get('head', self.head) != self.head
        ):
            return
        with self._changed:
            self._state = state
            self._seen_at = monotonic()
            self._sequence += 1
            self._changed.notify_all()

    def snapshot(self, include_stale=False):
        with self._changed:
            online = monotonic() - self._seen_at < STALE_AFTER
            state = self._state if online or include_stale else {}
            return {**state, 'head': self.head, 'online': online}

    def send(self, command):
        with self._changed:
            if (
                not self.snapshot()['online']
                or not self._publisher.get_subscription_count()
            ):
                return HTTPStatus.SERVICE_UNAVAILABLE, {
                    'error': f'{self.head} 신호등 ESP32에 연결할 수 없습니다.'
                }
            previous = self._sequence
            token = command.replace(' ', '_')
            self._publisher.publish(String(data=command))
            received = self._changed.wait_for(
                lambda: self._sequence > previous
                and self._state.get('command') == token,
                timeout=1.6,
            )
            if not received:
                return HTTPStatus.GATEWAY_TIMEOUT, {
                    'error': f'{self.head} 신호등의 응답 시간이 초과됐습니다.'
                }
            status = (
                HTTPStatus.OK if self._state['result'] == 'OK' else HTTPStatus.CONFLICT
            )
            return status, self.snapshot()


class SignalBridge(Node):
    def __init__(self, recover_heads=(), automatic=False):
        super().__init__('signal_timeline_bridge')
        self.channels = {
            head: SignalChannel(self, head, topic) for head, topic in TOPICS.items()
        }
        self._command_lock = Lock()
        self.automatic = automatic
        self.recovery = RecoverRed(self.channels, self._command_lock, recover_heads)

    def snapshot(self):
        return {head: channel.snapshot() for head, channel in self.channels.items()}

    def send(self, head, command):
        with self._command_lock:
            target = self.channels[head]
            state = target.snapshot()
            if (
                self.automatic
                and command in RELEASE_COLORS
                and any(
                    not peer['online']
                    or peer.get('mode') != 'ARMED_HIGH'
                    or (other != head and peer.get('color') != 'RED')
                    for other, peer in self.snapshot().items()
                )
            ):
                return HTTPStatus.CONFLICT, {
                    'error': '신호등 연결 또는 적색 확인이 필요합니다.'
                }
            self.recovery.command(head, command)
            if command in RELEASE_COLORS and state.get('mode') == 'ARMED_HIGH':
                for other, channel in self.channels.items():
                    if (
                        other == head
                        or channel.snapshot(include_stale=True).get('color')
                        not in RELEASE_COLORS
                    ):
                        continue
                    status, closed = channel.send('RED')
                    if status != HTTPStatus.OK or closed.get('color') != 'RED':
                        return HTTPStatus.CONFLICT, {
                            'error': f'{other} 신호등의 적색 전환을 확인할 수 없습니다.'
                        }
            return target.send(command)


class ControlPage(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=Path(__file__).resolve().parent, **kwargs)

    def _json(self, status, value):
        body = json.dumps(value, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def log_request(self, code='-', size='-'):
        if (
            self.command != 'GET'
            or self.path not in {'/api/light', '/api/lights'}
            or code != HTTPStatus.OK
        ):
            super().log_request(code, size)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/api/light':
            self._json(HTTPStatus.OK, self.server.bridge.channels['A'].snapshot())
        elif path == '/api/lights':
            state = self.server.bridge.snapshot()
            if self.server.cycle_token:
                state['_automatic'] = True
            self._json(HTTPStatus.OK, state)
        elif path in ASSETS:
            super().do_GET()
        else:
            self.send_error(HTTPStatus.NOT_FOUND)

    def do_POST(self):
        if self.path != '/api/light':
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        local = {
            f'127.0.0.1:{self.server.server_port}',
            f'localhost:{self.server.server_port}',
        }
        origin = self.headers.get('Origin')
        if self.headers.get('Host') not in local or (
            origin and origin not in {f'http://{host}' for host in local}
        ):
            self.send_error(HTTPStatus.FORBIDDEN)
            return
        if self.server.cycle_token and not compare_digest(
            self.headers.get('X-Signal-Cycle', '').encode('utf-8'),
            self.server.cycle_token,
        ):
            self._json(
                HTTPStatus.CONFLICT,
                {'error': '서버 자동 운전 중에는 수동으로 제어할 수 없습니다.'},
            )
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if (
                self.headers.get_content_type() != 'application/json'
                or not 0 < length <= 128
            ):
                raise ValueError
            payload = json.loads(self.rfile.read(length))
            command = payload['command']
            head = payload.get('head', 'A')
            if not isinstance(command, str) or command not in COMMANDS:
                raise ValueError
            if not isinstance(head, str) or head not in TOPICS:
                raise ValueError
        except (KeyError, TypeError, ValueError):
            self._json(
                HTTPStatus.BAD_REQUEST, {'error': '신호등 명령이 올바르지 않습니다.'}
            )
            return
        status, response = self.server.bridge.send(head, command)
        self._json(status, response)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--domain-id', type=int, default=34)
    parser.add_argument('--recover-red', nargs='+', choices=tuple(TOPICS), default=[])
    args = parser.parse_args()
    rclpy.init(domain_id=args.domain_id, signal_handler_options=SignalHandlerOptions.NO)
    cycle_token = os.environ.get('AMODE_SIGNAL_CYCLE_TOKEN', '').encode()
    bridge = SignalBridge(args.recover_red, automatic=bool(cycle_token))
    try:
        with ThreadingHTTPServer(('127.0.0.1', args.port), ControlPage) as server:
            server.bridge = bridge
            server.cycle_token = cycle_token
            executor = SingleThreadedExecutor()
            executor.add_node(bridge)
            spin = Thread(target=executor.spin, daemon=True)
            spin.start()
            if args.recover_red:
                bridge.recovery.thread.start()
            print(f'http://127.0.0.1:{args.port}/', flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                bridge.recovery.close()
                executor.shutdown()
                spin.join()
    finally:
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
