"""Post the newest completed result for each robot without blocking camera ingress."""

import logging
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from http.client import HTTPConnection, HTTPException
from time import monotonic
from urllib.parse import urlsplit

from common.drive_results import RESULT_PATH, encode_result

RESULT_MAX_AGE = 1.0
HTTP_TIMEOUT = 1.0
MAX_PENDING_ROBOTS = 16


@dataclass(frozen=True)
class PendingResult:
    frame_id: str
    robot_id: str
    payload: bytes
    queued_at: float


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
            or endpoint.path != RESULT_PATH
            or endpoint.query
            or endpoint.fragment
            or endpoint.port == 0
        ):
            raise ValueError(
                "Use http://HOST:PORT/vision/results for AMO_DRIVING_HTTP_URL"
            )
        self.host = endpoint.hostname
        self.port = endpoint.port or 80
        self.pool = pool
        self.on_ack = on_ack
        self.pending: dict[str, PendingResult] = {}
        self.running: Future | None = None

    def offer(
        self, frame_id: bytes, robot_id: str, sequence: int, report: dict
    ) -> None:
        try:
            payload = encode_result(frame_id, robot_id, sequence, report)
        except ValueError as error:
            logging.warning("Driving HTTP dropped frame=%s: %s", frame_id.hex(), error)
            return
        if robot_id not in self.pending and len(self.pending) >= MAX_PENDING_ROBOTS:
            logging.warning("Driving HTTP queue full, dropped frame=%s", frame_id.hex())
            return
        self.pending[robot_id] = PendingResult(
            frame_id.hex(), robot_id, payload, monotonic()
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
                RESULT_PATH,
                body=item.payload,
                headers={"Content-Type": "application/json"},
            )
            with connection.getresponse() as response:
                if response.status != 204:
                    raise ValueError(f"unexpected HTTP status {response.status}")
            if self.on_ack is not None:
                self.on_ack(item.payload)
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
