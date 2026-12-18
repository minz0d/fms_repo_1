"""Receive camera frames and forward them to the selected Vision services over HTTP.

The UDP receiver itself is in server.receiver (packet handling in server.ingress,
UDP replies in server.replies); this module keeps the frame and Vision helpers.
"""

import json
import logging
import os
from collections.abc import Callable
from dataclasses import dataclass, field
from http.client import HTTPException
from threading import Lock
from urllib.request import Request, urlopen

from common.protocol import (
    ALL_VISIONS,
    SERVICES,
    Chunk,
    digest,
    image_type,
)

ASSEMBLY_SECONDS = 4
PREVIEW_ASSEMBLY_SECONDS = 1
RESULT_CACHE_SECONDS = 10
MAX_ACTIVE = 16
MAX_RECENT = 256
LIVE_ASSEMBLY_SECONDS = 0.2
LIVE_QUEUE_SECONDS = 0.2
CAMERA_IDLE_SECONDS = 5
VISION_ENDPOINTS = json.loads(os.getenv("AMO_VISION_ENDPOINTS", "{}"))


@dataclass
class Assembly:
    first: Chunk
    started_at: float
    deadline: float
    parts: dict[int, bytes] = field(default_factory=dict)

    def add(self, chunk):
        if (chunk.vision_id, chunk.count, chunk.total_bytes) != (
            self.first.vision_id, self.first.count, self.first.total_bytes
        ):
            raise ValueError("inconsistent image metadata")
        if self.parts.setdefault(chunk.index, chunk.payload) != chunk.payload:
            raise ValueError("conflicting duplicate chunk")
        if len(self.parts) == chunk.count:
            return b"".join(self.parts[index] for index in range(chunk.count))
        return None


def forward(frame_id, vision_id, image, source, robot_id=None):
    service = SERVICES[vision_id]
    url = VISION_ENDPOINTS.get(service, f"http://{service}:8000/infer")
    request = Request(url, data=image, method="POST", headers={
        "Content-Type": image_type(image),
        "X-Frame-Id": frame_id.hex(),
        "X-Vision-Id": str(vision_id),
    })
    if robot_id is not None:
        request.add_header("X-Robot-Id", robot_id)
    logging.info("%s frame=%s id=%s bytes=%s → POST %s",
                 source, frame_id.hex(), vision_id, len(image), url)
    with urlopen(request, timeout=3) as response:
        body = response.read(65537)
    if len(body) > 65536:
        raise ValueError("Vision response is too large")
    result = json.loads(body)
    expected = {"frame_id": frame_id.hex(), "vision_id": vision_id, "service": service,
                "bytes_received": len(image), "sha256": digest(image), "mock": vision_id != 1}
    if not isinstance(result, dict) or any(result.get(key) != value for key, value in expected.items()):
        raise ValueError("Vision response did not match the input image")
    if vision_id == 1:
        lane = result.get("lane")
        if (not isinstance(lane, dict) or not isinstance(lane.get("valid"), bool)
                or not all(isinstance(lane.get(key), dict) and isinstance(lane[key].get("points_xy_m"), list)
                           for key in ("left_boundary", "right_boundary", "centerline"))
                or not isinstance(result.get("robot_id"), str)
                or (robot_id is not None and result["robot_id"] != robot_id)):
            raise ValueError("Invalid lane result")
        logging.info("Lane result robot=%s frame=%s valid=%s reason=%s center_points=%d",
                     result["robot_id"], frame_id.hex(), lane["valid"], lane.get("failure_reason") or "-",
                     len(lane["centerline"]["points_xy_m"]))
    return {"ok": True, **result}


def collect_results(frame_id, route, jobs):
    results = {}
    for vision_id, job in jobs.items():
        try:
            results[str(vision_id)] = job.result()
        except (OSError, ValueError, HTTPException) as error:
            logging.warning("Vision failed frame=%s id=%s: %s", frame_id.hex(), vision_id, error)
            results[str(vision_id)] = {"ok": False, "error": "vision_request_failed"}
    if route != ALL_VISIONS:
        return results[str(route)]
    statuses = " ".join(f"{index}:{'OK' if item['ok'] else 'FAIL'}" for index, item in results.items())
    logging.info("HTTP Vision results frame=%s %s", frame_id.hex(), statuses)
    return {"ok": all(item["ok"] for item in results.values()), "results": results}


@dataclass
class LiveFrame:
    camera: tuple[str, str]
    sequence: int
    frame_id: bytes
    image: bytes
    route: int
    source: str
    queued_at: float
    complete: Callable[[dict], None]

    def skip(self, reason):
        logging.info("Vision frame skipped frame=%s robot=%s reason=%s",
                     self.frame_id.hex(), self.camera[1], reason)
        self.complete({"ok": False, "error": reason})


class LatestVision:
    def __init__(self, dispatch):
        self.dispatch = dispatch
        self.lock = Lock()
        self.waiting = {}
        self.latest = {}
        self.running = None

    def offer(self, frame):
        with self.lock:
            last, seen = self.latest.get(frame.camera, (0, 0.0))
            if frame.sequence <= last and frame.queued_at - seen < CAMERA_IDLE_SECONDS:
                rejected, reason = frame, "frame_out_of_order"
            elif frame.camera not in self.latest and len(self.latest) >= MAX_ACTIVE:
                rejected, reason = frame, "interface_busy"
            else:
                self.latest[frame.camera] = frame.sequence, frame.queued_at
                rejected, reason = self.waiting.get(frame.camera), "frame_superseded"
                self.waiting[frame.camera] = frame
        if rejected is not None:
            rejected.skip(reason)

    def sweep(self, now):
        if self.running is not None:
            frame, jobs = self.running
            if all(job.done() for job in jobs.values()):
                self.running = None
                frame.complete(collect_results(frame.frame_id, frame.route, jobs))
        with self.lock:
            for camera, (_, seen) in tuple(self.latest.items()):
                if now - seen >= CAMERA_IDLE_SECONDS:
                    del self.latest[camera]
            expired = [self.waiting.pop(camera) for camera, frame in tuple(self.waiting.items())
                       if now - frame.queued_at >= LIVE_QUEUE_SECONDS]
            next_frame = (self.waiting.pop(next(iter(self.waiting)))
                          if self.running is None and self.waiting else None)
        for frame in expired:
            frame.skip("frame_expired")
        if next_frame is not None:
            jobs = self.dispatch(next_frame.frame_id, next_frame.route, next_frame.image,
                                 next_frame.source, next_frame.camera[1])
            self.running = next_frame, jobs


@dataclass
class LiveAssembly:
    sequence: int
    last_seen: float
    address: tuple
    frame: Assembly | None


def main():
    """Kept so that `python -m server.interface` (the Dockerfile) still starts the receiver."""
    from server.receiver import main as run  # The receiver imports this module.

    run()


if __name__ == "__main__":
    main()
