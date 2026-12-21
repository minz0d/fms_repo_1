"""Accept HTTP Vision results and print newer frames as JSON."""

import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, HTTPServer
from ipaddress import IPv4Address
from time import monotonic

from common.drive_results import (
    DRIVE_STATE_PATH, MAX_RESULT_BYTES, RESULT_PATH, SPEED_SIGN_PATH, SIGN_HEIGHT_HEADER,
    decode_drive_state, decode_result, decode_speed_sign_result,
)
from common.protocol import validate_robot_id

SOURCE_IDLE_SECONDS = 5.0
MAX_ROBOTS = 16


class DriveServer(HTTPServer):
    def __init__(
        self, address: tuple[str, int], source_ip: str | None, robot_id: str | None
    ) -> None:
        super().__init__(address, DriveHandler)
        self.source_ip = source_ip
        self.robot_id = robot_id
        self.latest: dict[str, tuple[int, float]] = {}
        self.latest_drive_state: tuple[str, bytes, str | None] | None = None

    def record(self, robot: str, stamp: int, result: dict, *, drive_frame_id=None, sign_height=None) -> bool:
        now = monotonic()
        self.latest = {
            robot: item
            for robot, item in self.latest.items()
            if now - item[1] < SOURCE_IDLE_SECONDS
        }
        previous = self.latest.get(robot)
        if previous is None and len(self.latest) >= MAX_ROBOTS:
            return False
        if previous is None or stamp > previous[0]:
            self.latest[robot] = (stamp, now)
            payload = json.dumps(result)
            if drive_frame_id is not None:
                self.latest_drive_state = (drive_frame_id, payload.encode(), sign_height)
            print(payload, flush=True)
        return True


class DriveHandler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        frame_id = None
        if self.path == DRIVE_STATE_PATH and self.server.latest_drive_state is not None:
            frame_id, body, sign_height = self.server.latest_drive_state
        elif self.path == "/health":
            body = b'{"service":"pinky-drive-receiver","transport":"http"}'
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        if frame_id is not None:
            self.send_header("X-Frame-Id", frame_id)
            if sign_height is not None:
                self.send_header(SIGN_HEIGHT_HEADER, sign_height)
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self) -> None:
        if self.path not in (RESULT_PATH, SPEED_SIGN_PATH, SIGN_HEIGHT_HEADER, DRIVE_STATE_PATH):
            self.send_error(404)
            return
        if self.server.source_ip not in (None, self.client_address[0]):
            self.send_error(403)
            return
        if self.headers.get_content_type() != "application/json":
            self.send_error(415)
            return
        try:
            size = int(self.headers.get("Content-Length", ""))
            if not 0 < size <= MAX_RESULT_BYTES:
                self.send_error(413)
                return
            self.connection.settimeout(2)
            body = self.rfile.read(size)
            if len(body) != size:
                raise ValueError("Incomplete driving Vision result")
            frame_id = None
            sign_height = None
            if self.path in (SPEED_SIGN_PATH, DRIVE_STATE_PATH):
                decode = decode_drive_state if self.path == DRIVE_STATE_PATH else decode_speed_sign_result
                result = decode(body)
                if self.path == DRIVE_STATE_PATH:
                    sign_height = self.headers.get(SIGN_HEIGHT_HEADER)
                    if sign_height is not None:
                        if result["detected"]:
                            if not (sign_height.isascii() and sign_height.isdecimal() and 0 < int(sign_height) <= 65535):
                                raise ValueError("Invalid sign height")
                        elif sign_height != "none":
                            raise ValueError("Unexpected height without a detection")
                robot = validate_robot_id(self.headers.get("X-Robot-Id", ""))
                frame_id = self.headers.get("X-Frame-Id", "")
                frame = bytes.fromhex(frame_id)
                stamp = int.from_bytes(frame[8:], "big")
                if len(frame) != 16 or frame.hex() != frame_id or stamp == 0:
                    raise ValueError("Invalid compact frame ID")
            else:
                result = decode_result(body)
                robot = result["robot_id"]
                stamp = result["captured_at_ns"]
        except (ValueError, TimeoutError):
            self.send_error(400)
            return
        if self.server.robot_id not in (None, robot):
            self.send_error(403)
            return
        drive_frame_id = frame_id if self.path == DRIVE_STATE_PATH else None
        if not self.server.record(robot, stamp, result, drive_frame_id=drive_frame_id, sign_height=sign_height):
            self.send_error(503)
            return
        self.send_response(204)
        self.end_headers()

    def log_message(self, fmt: str, *args: object) -> None:
        if len(args) >= 2 and not str(args[1]).startswith("2"):
            super().log_message(fmt, *args)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="0.0.0.0", type=IPv4Address)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument(
        "--source-ip", type=IPv4Address, help="AI Interface IPv4 address"
    )
    parser.add_argument("--robot-id", type=validate_robot_id)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Port must be 1–65535")
    source_ip = str(args.source_ip) if args.source_ip is not None else None
    with DriveServer((str(args.bind), args.port), source_ip, args.robot_id) as server:
        print(
            f"Listening for Vision HTTP on {args.bind}:{args.port} ({RESULT_PATH}, {SPEED_SIGN_PATH}, {DRIVE_STATE_PATH})",
            file=sys.stderr,
            flush=True,
        )
        server.serve_forever()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
