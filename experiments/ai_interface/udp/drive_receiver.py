"""Accept HTTP Vision results and print newer frames as JSON."""

import argparse
import json
import sys
from http.server import BaseHTTPRequestHandler, HTTPServer
from ipaddress import IPv4Address
from time import monotonic

from common.drive_results import MAX_RESULT_BYTES, RESULT_PATH, decode_result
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

    def record(self, result: dict) -> bool:
        now = monotonic()
        self.latest = {
            robot: item
            for robot, item in self.latest.items()
            if now - item[1] < SOURCE_IDLE_SECONDS
        }
        robot = result["robot_id"]
        stamp = result["captured_at_ns"]
        previous = self.latest.get(robot)
        if previous is None and len(self.latest) >= MAX_ROBOTS:
            return False
        if previous is None or stamp > previous[0]:
            self.latest[robot] = (stamp, now)
            print(json.dumps(result), flush=True)
        return True


class DriveHandler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        if self.path != "/health":
            self.send_error(404)
            return
        body = b'{"service":"pinky-drive-receiver","transport":"http"}'
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self) -> None:
        if self.path != RESULT_PATH:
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
            result = decode_result(body)
        except (ValueError, TimeoutError):
            self.send_error(400)
            return
        if self.server.robot_id not in (None, result["robot_id"]):
            self.send_error(403)
            return
        if not self.server.record(result):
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
            f"Listening for Vision HTTP on {args.bind}:{args.port}{RESULT_PATH}",
            file=sys.stderr,
            flush=True,
        )
        server.serve_forever()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
