"""Run the AMO2 ingress with real detector services and a driving HTTP output."""

import json
import logging
import os
import socket
from base64 import b64encode
from concurrent.futures import Future, ThreadPoolExecutor
from threading import Thread
from time import monotonic

from common.drive_results import TRAFFIC_SERVICES
from common.preview_server import LatestFrame, PreviewServer
from common.protocol import ALL_VISIONS, MAX_DATAGRAM_BYTES, image_type

from server.drive_http import DriveHttp
from server.interface import forward
from server.receiver import Receiver
from server.traffic_vision import TrafficVision, request_traffic


class TrafficReceiver(Receiver):
    """Reuse the existing AMO2 ingress and opt into the real detector routes."""

    def __init__(
        self,
        sock: socket.socket,
        lane_pool: ThreadPoolExecutor,
        traffic_pool: ThreadPoolExecutor,
        preview: LatestFrame,
        drive_http: DriveHttp,
        sign_preview: LatestFrame,
    ) -> None:
        super().__init__(sock, traffic_pool, preview)
        self.drive_http = drive_http
        self.sign_preview = sign_preview
        self.lane_pool = lane_pool
        self.latest_vision = TrafficVision(self.dispatch)

    def dispatch(
        self,
        frame_id: bytes,
        route: int,
        image: bytes,
        source: str,
        robot_id: str | None = None,
    ) -> dict[int, Future]:
        destinations = (1, *TRAFFIC_SERVICES) if route == ALL_VISIONS else (route,)
        return {
            vision_id: (
                self.lane_pool.submit(
                    forward, frame_id, vision_id, image, source, robot_id
                )
                if vision_id == 1
                else self.pool.submit(
                    request_traffic, frame_id, vision_id, image, robot_id
                )
            )
            for vision_id in destinations
        }

    def accept_frame(
        self,
        frame_id,
        route,
        image,
        started_at,
        on_received,
        source,
        *,
        camera=None,
        sequence=0,
        complete=None,
    ):
        if camera is None or route != ALL_VISIONS:
            return super().accept_frame(
                frame_id,
                route,
                image,
                started_at,
                on_received,
                source,
                camera=camera,
                sequence=sequence,
                complete=complete,
            )
        if image_type(image) != "image/jpeg":
            raise ValueError("Driving result mode expects a JPEG camera frame")

        def publish_preview(payload: bytes, wire_payload: bytes) -> None:
            vision = json.loads(payload)
            self.sign_preview.publish(json.dumps({
                "frame_id": vision["frame_id"],
                "speed_signs": vision["results"].get("speed_signs", []),
                "result_json": json.dumps(json.loads(wire_payload), indent=2, ensure_ascii=False),
                "jpeg": b64encode(image).decode("ascii"),
            }, separators=(",", ":")).encode())

        def forward_result(report: dict) -> None:
            if "results" in report:
                report = {**report, "grouped_vision": True}
                self.drive_http.offer(
                    frame_id, camera[1], sequence, report, on_ack=publish_preview
                )
                # The original Pinky receipt keeps its small size and optional lane payload.
                report = {
                    **report,
                    "results": {
                        role: {
                            key: value
                            for key, value in item.items()
                            if key not in ("traffic_lights", "speed_signs", "floor", "vehicle")
                        }
                        for role, item in report["results"].items()
                    },
                }
            complete(report)

        return super().accept_frame(
            frame_id,
            route,
            image,
            started_at,
            on_received,
            source,
            camera=camera,
            sequence=sequence,
            complete=forward_result,
        )


def main() -> None:
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s"
    )
    udp_host = os.getenv("AMO_INTERFACE_UDP_HOST", "0.0.0.0")
    udp_port = int(os.getenv("AMO_INTERFACE_UDP_PORT", "5002"))
    preview_host = os.getenv("AMO_INTERFACE_PREVIEW_HOST", "127.0.0.1")
    preview_port = int(os.getenv("AMO_INTERFACE_PREVIEW_PORT", "18082"))
    drive_url = os.environ["AMO_DRIVING_HTTP_URL"]
    with (
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock,
        ThreadPoolExecutor(max_workers=1) as lane_pool,
        ThreadPoolExecutor(max_workers=2) as traffic_pool,
        ThreadPoolExecutor(max_workers=1) as drive_pool,
    ):
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind((udp_host, udp_port))
        sock.settimeout(0.02)
        preview = LatestFrame()
        latest_result = LatestFrame()
        sign_preview = LatestFrame()
        drive_http = DriveHttp(drive_url, drive_pool, on_ack=latest_result.publish)
        router = TrafficReceiver(sock, lane_pool, traffic_pool, preview, drive_http, sign_preview)
        with PreviewServer(
            (preview_host, preview_port), preview, latest_result=latest_result,
            sign_preview=sign_preview,
        ) as preview_server:
            Thread(target=preview_server.serve_forever, daemon=True).start()
            logging.info(
                "Camera UDP listening on %s:%d, driving HTTP target %s",
                udp_host,
                udp_port,
                drive_url,
            )
            try:
                while True:
                    now = monotonic()
                    router.sweep(now)
                    drive_http.sweep(now)
                    try:
                        data, address = sock.recvfrom(MAX_DATAGRAM_BYTES + 1)
                    except TimeoutError:
                        continue
                    router.receive(address, data, monotonic())
            finally:
                preview_server.shutdown()


if __name__ == "__main__":
    main()
