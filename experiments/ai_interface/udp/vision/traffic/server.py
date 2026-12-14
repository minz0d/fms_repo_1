"""Serve one traffic detector per container on the notebook's loopback network."""

import json
import logging
import os
from http.server import BaseHTTPRequestHandler, HTTPServer
from uuid import UUID

import cv2
import numpy as np

from common.protocol import MAX_IMAGE_BYTES, digest, validate_robot_id
from vision.traffic.inference import SignalDetector, SpeedSignDetector, decode_jpeg

ROLES = {
    "traffic-lights": (2, "traffic_lights", SignalDetector),
    "speed-signs": (3, "speed_signs", SpeedSignDetector),
}


class VisionServer(HTTPServer):
    def __init__(self, role):
        self.role = role
        self.vision_id, self.result_key, detector = ROLES[role]
        self.detector = detector()
        self.detector.infer_frame(np.zeros((480, 640, 3), dtype=np.uint8))
        super().__init__(("0.0.0.0", 8000), VisionHandler)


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
            robot_id = validate_robot_id(self.headers.get("X-Robot-Id", ""))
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
            image = decode_jpeg(jpeg)
        except (ValueError, TimeoutError, cv2.error) as error:
            self.reply(400, {"error": str(error)})
            return

        try:
            result = self.server.detector.infer_frame(image)
        except (ValueError, RuntimeError, cv2.error):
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
                "mock": False,
                self.server.result_key: result,
            },
        )

    def log_message(self, fmt, *args):
        if (
            self.path != "/health"
            and len(args) >= 2
            and not str(args[1]).startswith("2")
        ):
            logging.warning(fmt, *args)


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    with VisionServer(os.environ["PINKY_VISION_ROLE"]) as server:
        logging.info("%s HTTP detector ready on port 8000", server.role)
        server.serve_forever()
