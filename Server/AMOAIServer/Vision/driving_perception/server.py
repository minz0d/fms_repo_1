"""Run the packaged V4 perception node behind the Vision 1 HTTP endpoint."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import math
from pathlib import Path
import re
from threading import Lock
from uuid import UUID

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
import yaml

from amode_vision_v6.nodes import PerceptionNode, lane_msg
from stopline import Ground, find
from common.protocol import MAX_IMAGE_BYTES, SERVICES, digest, image_type


VISION_ID = 1
SERVICE = SERVICES[VISION_ID]
CALIBRATION_DIR = Path("/calibration")
DEFAULT_ROBOT_ID = "pinky_de7b"


def curve_payload(curve):
    if curve is None or not curve.valid:
        return {"valid": False, "points_xy_m": [], "point_sources": [], "confidence": None}
    return {
        "valid": True,
        "points_xy_m": [[point.x, point.y] for point in curve.points],
        "point_sources": list(curve.point_sources),
        "confidence": curve.confidence,
    }


def lane_payload(robot_id, result):
    if result is None:
        return {
            "valid": False,
            "failure_reason": "CALIBRATION_REQUIRED",
            "calibration_id": "",
            "coordinate_frame": f"{robot_id}/base_footprint",
            "lane_width_m": None,
            "left_boundary": curve_payload(None),
            "right_boundary": curve_payload(None),
            "centerline": curve_payload(None),
        }

    width = result.lane_width_m
    return {
        "valid": result.valid,
        "failure_reason": result.failure_reason,
        "calibration_id": result.calibration_id,
        "coordinate_frame": result.header.frame_id,
        "lane_width_m": width if math.isfinite(width) and width > 0 else None,
        "left_boundary": curve_payload(result.left_boundary),
        "right_boundary": curve_payload(result.right_boundary),
        "centerline": curve_payload(result.centerline),
    }


class LaneProcessor(PerceptionNode):
    def __init__(self, robot_id, calibration):
        super().__init__(
            namespace=f"/{robot_id}/v6",
            parameter_overrides=[
                Parameter("vehicle", value=robot_id),
                Parameter("lane_backend", value="v4"),
                Parameter("calibration", value=str(calibration)),
            ],
        )
        self.ground = Ground(yaml.safe_load(calibration.read_text()))
        self.lock = Lock()
        self.result = None

    def publish_lane(self, lane, capture_stamp):
        self.result = lane_msg(lane, self.vehicle)

    def infer(self, frame):
        height, width = frame.shape[:2]
        message = Image(encoding="bgr8", height=height, width=width, step=width * 3,
                        data=frame.tobytes())
        with self.lock:
            self.result = None
            message.header.stamp = self.get_clock().now().to_msg()
            self.image(message)
            if self.result is None:
                raise RuntimeError("V4 did not return a result for this frame")
            return self.result


class VisionHandler(BaseHTTPRequestHandler):
    processors = {}
    processors_lock = Lock()

    def reply(self, status, data):
        encoded = json.dumps(data, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(encoded)))
        self.end_headers()
        self.wfile.write(encoded)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "service": SERVICE})
        else:
            self.reply(404, {"error": "not_found"})

    def do_POST(self):
        if self.path != "/infer":
            self.reply(404, {"error": "not_found"})
            return
        try:
            frame_id = UUID(hex=self.headers.get("X-Frame-Id", "")).hex
            vision_id = int(self.headers.get("X-Vision-Id", ""))
            robot_id = self.headers.get("X-Robot-Id", DEFAULT_ROBOT_ID)
            size = int(self.headers.get("Content-Length", ""))
            if vision_id != VISION_ID or not 0 < size <= MAX_IMAGE_BYTES:
                raise ValueError("incorrect Vision ID or image size")
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]{0,31}", robot_id):
                raise ValueError("invalid robot ID")
            self.connection.settimeout(3)
            image = self.rfile.read(size)
            if len(image) != size or self.headers.get("Content-Type") != image_type(image):
                raise ValueError("incomplete image or incorrect content type")
            frame = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("could not decode image")
        except (ValueError, TimeoutError, cv2.error) as error:
            self.reply(400, {"error": str(error)})
            return

        calibration = CALIBRATION_DIR / f"{robot_id}.yaml"
        try:
            result = None
            stop = {"status": "calibration_required", "distance_m": None}
            if calibration.is_file():
                with self.processors_lock:
                    if robot_id not in self.processors:
                        self.processors[robot_id] = LaneProcessor(robot_id, calibration)
                    processor = self.processors[robot_id]
                result = processor.infer(frame)
                if tuple(frame.shape[1::-1]) != processor.ground.size:
                    stop["status"] = "resolution_mismatch"
                else:
                    line = find(frame, processor.ground)
                    stop = {"status": "detected" if line else "not_detected",
                            "distance_m": line.distance if line else None}
            lane = lane_payload(robot_id, result)
            lane["stop_line"] = stop
            self.reply(200, {
                "frame_id": frame_id, "robot_id": robot_id, "vision_id": VISION_ID,
                "service": SERVICE, "bytes_received": len(image), "sha256": digest(image),
                "mock": False, "lane": lane,
            })
        except (ValueError, TypeError, KeyError, RuntimeError, OSError, cv2.error, yaml.YAMLError):
            logging.exception("V4 inference failed robot=%s frame=%s", robot_id, frame_id)
            self.reply(500, {"error": "lane_inference_failed"})

    def log_message(self, format, *args):
        if self.path != "/health" and len(args) >= 2 and not str(args[1]).startswith("2"):
            logging.warning(format, *args)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    rclpy.init()
    try:
        with ThreadingHTTPServer(("0.0.0.0", 8000), VisionHandler) as server:
            server.serve_forever()
    finally:
        for processor in VisionHandler.processors.values():
            processor.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
