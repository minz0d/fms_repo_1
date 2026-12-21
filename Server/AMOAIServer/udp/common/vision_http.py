"""HTTP envelope shared by the traffic and vehicle Vision services."""
import json
import logging
from http.server import BaseHTTPRequestHandler, HTTPServer
from uuid import UUID

from common.protocol import MAX_IMAGE_BYTES, digest, validate_robot_id


class VisionServer(HTTPServer):
    def __init__(self, address, role, vision_id, infer):
        self.role = role
        self.vision_id = vision_id
        self.infer = infer
        super().__init__(address, VisionHandler)


class VisionHandler(BaseHTTPRequestHandler):
    def reply(self, status, data):
        payload = json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "service": self.server.role})
        else:
            self.reply(404, {"error": "not_found"})

    def do_POST(self):
        if self.path != "/infer":
            self.reply(404, {"error": "not_found"})
            return
        try:
            frame_id = UUID(hex=self.headers.get("X-Frame-Id", "")).hex
            robot_id = validate_robot_id(self.headers.get("X-Robot-Id", "pinky_de7b"))
            vision_id = int(self.headers.get("X-Vision-Id", ""))
            size = int(self.headers.get("Content-Length", ""))
            if vision_id != self.server.vision_id or not 0 < size <= MAX_IMAGE_BYTES:
                raise ValueError("Incorrect Vision ID or JPEG size")
            if self.headers.get("Content-Type") != "image/jpeg":
                raise ValueError("Expected image/jpeg")
            self.connection.settimeout(4)
            jpeg = self.rfile.read(size)
            if (
                len(jpeg) != size
                or not jpeg.startswith(b"\xff\xd8\xff")
                or not jpeg.endswith(b"\xff\xd9")
            ):
                raise ValueError("Incomplete JPEG")
        except (ValueError, TimeoutError) as error:
            self.reply(400, {"error": str(error)})
            return

        try:
            result = self.server.infer(jpeg, self.headers.get("X-Robot-Id"), frame_id)
        except ValueError as error:
            self.reply(400, {"error": str(error)})
            return
        except Exception:
            logging.exception("%s inference failed for %s", self.server.role, frame_id)
            self.reply(500, {"error": "inference_failed"})
            return
        self.reply(
            200,
            {
                "frame_id": frame_id,
                "robot_id": robot_id,
                "vision_id": vision_id,
                "service": self.server.role,
                "bytes_received": size,
                "sha256": digest(jpeg),
                **result,
            },
        )

    def log_message(self, fmt, *args):
        if (
            self.path != "/health"
            and len(args) >= 2
            and not str(args[1]).startswith("2")
        ):
            logging.warning(fmt, *args)


