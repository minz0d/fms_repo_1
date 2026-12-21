"""Send continuous Pinky camera frames as UDP JPEGs and print Vision receipts."""

import argparse
import math
import signal
import socket
from contextlib import nullcontext
from dataclasses import dataclass, field
from itertools import islice
from pathlib import Path
from select import select
from time import monotonic, monotonic_ns, time_ns
from uuid import UUID, uuid4

from common.protocol import (
    ALL_VISIONS,
    PREVIEW_ONLY,
    digest,
)
from pinky.capture import CAMERA_FPS, camera_id, jpeg_frames, open_camera
from pinky.latency import UDPLatency
from pinky.receipts import report_replies
from pinky.send_image import MAX_ATTEMPTS, send_chunks

REPLY_SECONDS = 8
RETRY_SECONDS = 0.65


@dataclass
class PendingFrame:
    image: bytes
    checksum: str
    deadline: float
    retry_at: float
    attempts: int = 1
    reply_bytes: int = 0
    reply_parts: dict[int, bytes] = field(default_factory=dict)


def update_pending(sock, pending, measurement, retransmit):
    now = monotonic()
    for frame_id, frame in tuple(pending.items()):
        if now >= frame.deadline:
            del pending[frame_id]
            print(f"Vision 응답 시간 초과 frame={frame_id}", flush=True)
        elif retransmit and frame.attempts < MAX_ATTEMPTS and now >= frame.retry_at:
            frame.attempts += 1
            if measurement is not None:
                measurement.mark_retry(frame_id)
            send_chunks(sock, UUID(hex=frame_id), ALL_VISIONS, frame.image)
            frame.retry_at = monotonic() + RETRY_SECONDS
            print(
                f"UDP 재전송 frame={frame_id} attempt={frame.attempts}/{MAX_ATTEMPTS}",
                flush=True,
            )


def stream_frames(
    camera, sock, interval, measurement, frame_limit, robot_id, show_lane=False
):
    lane_robot = robot_id if show_lane else None
    snapshot = Path("live.jpg")
    temporary_snapshot = snapshot.with_suffix(".jpg.tmp")
    pending = {}
    next_vision = 0.0
    sent_count = 0
    clock_origin = time_ns() - monotonic_ns()
    for image in islice(jpeg_frames(camera.stdout), frame_limit):
        now = monotonic()
        frame_id = uuid4()
        if robot_id is not None:
            sequence = clock_origin + monotonic_ns()
            frame_id = UUID(bytes=frame_id.bytes[:8] + sequence.to_bytes(8, "big"))
        if now >= next_vision:
            next_vision = now + interval
            temporary_snapshot.write_bytes(image)
            temporary_snapshot.replace(snapshot)
            pending[frame_id.hex] = PendingFrame(
                image, digest(image), now + REPLY_SECONDS, now + RETRY_SECONDS
            )
            print(
                f"UDP Vision 전송 frame={frame_id.hex} bytes={len(image)}", flush=True
            )
            route = ALL_VISIONS
        else:
            route = PREVIEW_ONLY
        if measurement is not None:
            measurement.prepare(sock, frame_id.hex)
        send_chunks(sock, frame_id, route, image, robot_id)
        sent_count += 1
        if measurement is not None:
            print(f"UDP 측정 송신 frame={frame_id.hex} bytes={len(image)}", flush=True)
        report_replies(sock, pending, measurement, lane_robot)
        update_pending(sock, pending, measurement, retransmit=robot_id is None)
    report_replies(sock, pending, measurement, lane_robot)
    if frame_limit is not None:
        # A small grace window receives timing replies for the final preview frames.
        timing_deadline = monotonic() + (3.5 if show_lane else 0.35)
        while pending or (
            measurement is not None
            and measurement.frames
            and monotonic() < timing_deadline
        ):
            if robot_id is not None and monotonic() >= timing_deadline:
                break
            select([sock], [], [], 0.05)
            report_replies(sock, pending, measurement, lane_robot)
            update_pending(sock, pending, measurement, retransmit=robot_id is None)
    return sent_count


def stop_on_signal(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--vision-interval", type=float, default=1.0)
    parser.add_argument("--measure-udp", action="store_true")
    parser.add_argument(
        "--lane-results",
        action="store_true",
        help="Print the lane result returned to this Pinky",
    )
    mode_options = parser.add_mutually_exclusive_group()
    mode_options.add_argument(
        "--robot-id", help="Unique Pinky ID (defaults to its configured hotspot name)"
    )
    mode_options.add_argument(
        "--legacy-retry",
        action="store_true",
        help="Use the previous UDP diagnostic replay mode",
    )
    parser.add_argument("--fps", type=int, default=CAMERA_FPS)
    parser.add_argument(
        "--frames", type=int, help="Stop after sending this many camera frames"
    )
    args = parser.parse_args()
    if not math.isfinite(args.vision_interval) or args.vision_interval < 0:
        parser.error("Choose a nonnegative Vision interval")
    if args.frames is not None and args.frames < 1:
        parser.error("Choose a positive frame count")
    if args.lane_results and args.legacy_retry:
        parser.error("--lane-results requires the live Pinky camera protocol")
    if args.fps < 1:
        parser.error("Choose a positive camera FPS")
    if not 1 <= args.port <= 65535:
        parser.error("Port must be 1–65535")

    signal.signal(signal.SIGHUP, stop_on_signal)
    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        robot_id = None if args.legacy_retry else camera_id(args.robot_id)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((args.host, args.port))
            mode = UDPLatency(sock.getpeername()) if args.measure_udp else nullcontext()
            with mode as measurement:
                with open_camera(args.fps) as camera:
                    print(
                        f"UDP 미리보기 {args.fps} FPS, Vision 전송 간격 {args.vision_interval:g}초",
                        flush=True,
                    )
                    print(f"UDP 모드 {robot_id or 'legacy-retry'}", flush=True)
                    sent_count = stream_frames(
                        camera,
                        sock,
                        args.vision_interval,
                        measurement,
                        args.frames,
                        robot_id,
                        show_lane=args.lane_results,
                    )
                    if args.frames is not None:
                        if sent_count != args.frames:
                            raise ValueError(
                                f"Camera ended after {sent_count}/{args.frames} frames"
                            )
                        print(f"UDP 프레임 전송 완료: {sent_count}장", flush=True)
                        return 0
                    print("카메라 스트림이 종료됐습니다.", flush=True)
                    return camera.wait()
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        parser.exit(1, f"Pinky camera stream failed: {error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
