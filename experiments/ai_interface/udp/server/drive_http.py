"""Post the newest completed result for each robot without blocking camera ingress."""

import json
import logging
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from http.client import HTTPConnection, HTTPException
from time import monotonic
from urllib.parse import urlsplit

from common.drive_results import (
    DRIVE_STATE_PATH, RESULT_PATH, SPEED_SIGN_PATH, SIGN_HEIGHT_HEADER, encode_result, validate_floor,
)

RESULT_MAX_AGE = 1.0
HTTP_TIMEOUT = 1.0
MAX_PENDING_ROBOTS = 16


@dataclass(frozen=True)
class PendingResult:
    frame_id: str
    robot_id: str
    payload: bytes
    wire_payload: bytes
    height_header: str | None
    queued_at: float
    on_ack: Callable[[bytes, bytes], None] | None


class DriveHttp:
    def __init__(
        self,
        url: str,
        pool: ThreadPoolExecutor,
        *,
        on_ack: Callable[[bytes], None] | None = None,
    ) -> None:
        endpoint = urlsplit(url)
        if (
            endpoint.scheme != "http"
            or not endpoint.hostname
            or endpoint.username is not None
            or endpoint.password is not None
            or endpoint.path not in (RESULT_PATH, SPEED_SIGN_PATH, DRIVE_STATE_PATH)
            or endpoint.query
            or endpoint.fragment
            or endpoint.port == 0
        ):
            raise ValueError(
                "Use an HTTP /vision/results, /vision/speed-signs or /vision/drive-state URL for AMO_DRIVING_HTTP_URL"
            )
        self.host = endpoint.hostname
        self.port = endpoint.port or 80
        self.path = endpoint.path
        self.pool = pool
        self.on_ack = on_ack
        self.pending: dict[str, PendingResult] = {}
        self.running: Future | None = None

    def offer(
        self, frame_id: bytes, robot_id: str, sequence: int, report: dict,
        *, on_ack: Callable[[bytes, bytes], None] | None = None,
    ) -> None:
        try:
            payload = encode_result(frame_id, robot_id, sequence, report)
        except ValueError as error:
            logging.warning("Driving HTTP dropped frame=%s: %s", frame_id.hex(), error)
            return
        if robot_id not in self.pending and len(self.pending) >= MAX_PENDING_ROBOTS:
            logging.warning("Driving HTTP queue full, dropped frame=%s", frame_id.hex())
            return
        height_header = None
        wire_payload = payload
        if self.path in (SPEED_SIGN_PATH, DRIVE_STATE_PATH):
            detection = report["results"].get("2" if report.get("grouped_vision") else "3", {})
            if not detection.get("ok"):
                return
            signs = detection["speed_signs"]
            best = max(signs, key=lambda sign: sign["confidence"]) if signs else None
            compact = {
                "detected": best is not None,
                "limit_kmh": best["limit_kmh"] if best is not None else None,
            }
            if self.path == DRIVE_STATE_PATH:
                floor = detection.get("floor")
                try:
                    validate_floor(floor)
                except ValueError as error:
                    logging.warning("Driving HTTP dropped frame=%s: %s", frame_id.hex(), error)
                    return
                compact["floor"] = floor
                if best is None:
                    height_header = "none"
                else:
                    box = best.get("box")
                    if isinstance(box, (tuple, list)) and len(box) == 4:
                        top, bottom = box[1], box[3]
                        if type(top) is int and type(bottom) is int and 0 < bottom - top <= 65535:
                            height_header = str(bottom - top)
            wire_payload = json.dumps(compact, separators=(",", ":")).encode()
        self.pending[robot_id] = PendingResult(
            frame_id.hex(), robot_id, payload, wire_payload, height_header, monotonic(), on_ack
        )

    def sweep(self, now: float) -> None:
        if self.running is not None and not self.running.done():
            return
        self.running = None
        for robot_id, item in tuple(self.pending.items()):
            self.pending.pop(robot_id)
            if now - item.queued_at < RESULT_MAX_AGE:
                self.running = self.pool.submit(self.post, item)
                return

    def post(self, item: PendingResult) -> None:
        if monotonic() - item.queued_at >= RESULT_MAX_AGE:
            return
        connection = HTTPConnection(self.host, self.port, timeout=HTTP_TIMEOUT)
        try:
            connection.request(
                "POST",
                self.path,
                body=item.wire_payload,
                headers={
                    "Content-Type": "application/json",
                    "X-Frame-Id": item.frame_id,
                    "X-Robot-Id": item.robot_id,
                    **({SIGN_HEIGHT_HEADER: item.height_header} if item.height_header else {}),
                },
            )
            with connection.getresponse() as response:
                if response.status != 204:
                    raise ValueError(f"unexpected HTTP status {response.status}")
            if self.on_ack is not None:
                self.on_ack(item.wire_payload)
            if item.on_ack is not None:
                item.on_ack(item.payload, item.wire_payload)
            logging.info(
                "Driving HTTP acknowledged frame=%s robot=%s",
                item.frame_id,
                item.robot_id,
            )
        except (OSError, HTTPException, ValueError) as error:
            logging.warning(
                "Driving HTTP failed frame=%s robot=%s: %s",
                item.frame_id,
                item.robot_id,
                error,
            )
        finally:
            connection.close()
