"""Call real traffic detectors and keep lane observations current while they run."""

import json
from concurrent.futures import Future
from urllib.request import Request, urlopen

from common.drive_results import TRAFFIC_SERVICES, validate_floor
from common.protocol import ALL_VISIONS, digest

from server.interface import (
    CAMERA_IDLE_SECONDS,
    LIVE_QUEUE_SECONDS,
    VISION_ENDPOINTS,
    LatestVision,
    collect_results,
)


def request_traffic(
    frame_id: bytes, vision_id: int, jpeg: bytes, robot_id: str | None
) -> dict:
    service = TRAFFIC_SERVICES[vision_id]
    headers = {
        "Content-Type": "image/jpeg",
        "X-Frame-Id": frame_id.hex(),
        "X-Vision-Id": str(vision_id),
    }
    if robot_id is not None:
        headers["X-Robot-Id"] = robot_id
    request = Request(
        VISION_ENDPOINTS[service], data=jpeg, method="POST", headers=headers
    )
    with urlopen(request, timeout=3) as response:
        body = response.read(65537)
    if len(body) > 65536:
        raise ValueError("Vision response is too large")
    result = json.loads(body)
    expected = {
        "frame_id": frame_id.hex(),
        "vision_id": vision_id,
        "service": service,
        "bytes_received": len(jpeg),
        "sha256": digest(jpeg),
        "mock": False,
    }
    if robot_id is not None:
        expected["robot_id"] = robot_id
    if not isinstance(result, dict) or any(
        result.get(key) != value for key, value in expected.items()
    ):
        raise ValueError("Vision response did not match the input frame")
    if vision_id == 3:
        vehicle = result.get("vehicle")
        if not isinstance(vehicle, dict) or vehicle.get("status") not in {"detected", "no_target"}:
            raise ValueError("Invalid vehicle result")
    else:
        if not all(isinstance(result.get(key), list) for key in ("speed_signs", "traffic_lights")):
            raise ValueError("Invalid traffic result")
        validate_floor(result.get("floor"))
    return {"ok": True, **result}


class TrafficVision(LatestVision):
    """Keep at most one pending frame per robot and give lane its own worker."""

    def __init__(self, dispatch) -> None:
        super().__init__(dispatch)
        self.lane: Future | None = None

    def sweep(self, now: float) -> None:
        if self.running is not None:
            frame, jobs = self.running
            if all(job.done() for job in jobs.values()):
                self.running = None
                frame.complete(collect_results(frame.frame_id, frame.route, jobs))

        with self.lock:
            for camera, (_, seen) in tuple(self.latest.items()):
                if now - seen >= CAMERA_IDLE_SECONDS:
                    del self.latest[camera]
            expired = [
                self.waiting.pop(camera)
                for camera, frame in tuple(self.waiting.items())
                if now - frame.queued_at >= LIVE_QUEUE_SECONDS
            ]
            next_camera = None
            if self.lane is None or self.lane.done():
                next_camera = next(
                    (
                        camera
                        for camera, frame in self.waiting.items()
                        if self.running is None or frame.route == ALL_VISIONS
                    ),
                    None,
                )
            next_frame = (
                self.waiting.pop(next_camera) if next_camera is not None else None
            )

        for frame in expired:
            frame.skip("frame_expired")
        if next_frame is None:
            return

        lane_only = self.running is not None
        route = 1 if lane_only else next_frame.route
        jobs = self.dispatch(
            next_frame.frame_id,
            route,
            next_frame.image,
            next_frame.source,
            next_frame.camera[1],
        )
        self.lane = jobs.get(1, self.lane)
        if lane_only:
            next_frame.complete({"ok": False, "error": "frame_superseded"})
        else:
            self.running = (next_frame, jobs)
