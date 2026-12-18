"""Send continuous Pinky camera frames as UDP JPEGs and print Vision receipts."""

import argparse
from contextlib import contextmanager, nullcontext
from dataclasses import dataclass
from itertools import islice
import json
import math
from pathlib import Path
from select import select
import signal
import socket
import subprocess
from time import monotonic, monotonic_ns, time_ns
from uuid import UUID, uuid4

from protocol import ALL_VISIONS, MAX_IMAGE_BYTES, PREVIEW_ONLY, SERVICES, digest, validate_robot_id
from send_image import MAX_ATTEMPTS, send_chunks
from udp_latency import UDPLatency


REPLY_SECONDS = 8
RETRY_SECONDS = 0.65
CAMERA_FPS = 5


@dataclass
class PendingFrame:
    image: bytes
    checksum: str
    deadline: float
    retry_at: float
    attempts: int = 1


def jpeg_frames(stream):
    start_marker = b"\xff\xd8\xff"
    end_marker = b"\xff\xd9"
    buffer = bytearray()
    while chunk := stream.read1(65536):
        buffer.extend(chunk)
        while buffer:
            start = buffer.find(start_marker)
            if start < 0:
                del buffer[:-2]
                break
            del buffer[:start]
            end = buffer.find(end_marker, len(start_marker))
            if end < 0:
                if len(buffer) > MAX_IMAGE_BYTES:
                    raise ValueError("Camera JPEG exceeds the UDP image size limit")
                break
            end += len(end_marker)
            yield bytes(buffer[:end])
            del buffer[:end]


def report_replies(sock, pending, measurement):
    while select([sock], [], [], 0)[0]:
        packet = sock.recv(4096)
        if measurement is not None and measurement.handle_reply(packet):
            continue
        try:
            reply = json.loads(packet)
            frame_id = reply["frame_id"]
        except (KeyError, TypeError, ValueError):
            continue
        expected = pending.pop(frame_id, None)
        if expected is None:
            continue
        if error := reply.get("error"):
            label = "UDP 재조립 실패" if error == "incomplete_image" else "Vision 응답 실패"
            print(f"{label} frame={frame_id} {error}", flush=True)
            continue
        results = reply.get("results", {})
        statuses = []
        for vision_id, service in SERVICES.items():
            result = results.get(str(vision_id), {})
            verified = (
                result.get("ok") is True
                and result.get("frame_id") == frame_id
                and result.get("bytes_received") == len(expected.image)
                and result.get("sha256") == expected.checksum
            )
            statuses.append(f"{vision_id}({service})={'OK' if verified else 'FAIL'}")
        print(f"HTTP 수신 확인 frame={frame_id} {' '.join(statuses)}", flush=True)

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
            print(f"UDP 재전송 frame={frame_id} attempt={frame.attempts}/{MAX_ATTEMPTS}", flush=True)


def stream_frames(camera, sock, interval, measurement, frame_limit, robot_id):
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
            pending[frame_id.hex] = PendingFrame(image, digest(image), now + REPLY_SECONDS, now + RETRY_SECONDS)
            print(f"UDP Vision 전송 frame={frame_id.hex} bytes={len(image)}", flush=True)
            route = ALL_VISIONS
        else:
            route = PREVIEW_ONLY
        if measurement is not None:
            measurement.prepare(sock, frame_id.hex)
        send_chunks(sock, frame_id, route, image, robot_id)
        sent_count += 1
        if measurement is not None:
            print(f"UDP 측정 송신 frame={frame_id.hex} bytes={len(image)}", flush=True)
        report_replies(sock, pending, measurement)
        update_pending(sock, pending, measurement, retransmit=robot_id is None)
    report_replies(sock, pending, measurement)
    if frame_limit is not None:
        # A small grace window receives timing replies for the final preview frames.
        timing_deadline = monotonic() + 0.35
        while pending or (measurement is not None and measurement.frames and monotonic() < timing_deadline):
            if robot_id is not None and monotonic() >= timing_deadline:
                break
            select([sock], [], [], 0.05)
            report_replies(sock, pending, measurement)
            update_pending(sock, pending, measurement, retransmit=robot_id is None)
    return sent_count


@contextmanager
def open_camera():
    camera = subprocess.Popen([
        "rpicam-vid", "--nopreview", "--timeout", "0",
        "--width", "640", "--height", "480", "--rotation", "180",
        "--framerate", str(CAMERA_FPS), "--codec", "mjpeg", "--flush", "--output", "-",
    ], stdout=subprocess.PIPE)
    try:
        yield camera
    finally:
        camera.stdout.close()
        if camera.poll() is None:
            camera.terminate()
            try:
                camera.wait(timeout=3)
            except subprocess.TimeoutExpired:
                camera.kill()
                camera.wait()


def stop_on_signal(signum, frame):
    raise KeyboardInterrupt


def camera_id(explicit_id):
    if explicit_id is not None:
        return validate_robot_id(explicit_id)
    try:
        for line in Path("/etc/hostapd/hostapd.conf").read_text().splitlines():
            if line.startswith("ssid=pinky_"):
                return validate_robot_id(line.removeprefix("ssid="))
    except OSError:
        pass
    raise ValueError("Set --robot-id to this Pinky's unique ID")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--vision-interval", type=float, default=1.0)
    parser.add_argument("--measure-udp", action="store_true")
    mode_options = parser.add_mutually_exclusive_group()
    mode_options.add_argument("--robot-id", help="Unique Pinky ID (defaults to its configured hotspot name)")
    mode_options.add_argument("--legacy-retry", action="store_true", help="Use the previous UDP diagnostic replay mode")
    parser.add_argument("--frames", type=int, help="Stop after sending this many camera frames")
    args = parser.parse_args()
    if not math.isfinite(args.vision_interval) or args.vision_interval < 0:
        parser.error("Choose a nonnegative Vision interval")
    if args.frames is not None and args.frames < 1:
        parser.error("Choose a positive frame count")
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
                with open_camera() as camera:
                    print(f"UDP 미리보기 {CAMERA_FPS} FPS, Vision 전송 간격 {args.vision_interval:g}초", flush=True)
                    print(f"UDP 모드 {robot_id or 'legacy-retry'}", flush=True)
                    sent_count = stream_frames(camera, sock, args.vision_interval, measurement, args.frames, robot_id)
                    if args.frames is not None:
                        if sent_count != args.frames:
                            raise ValueError(f"Camera ended after {sent_count}/{args.frames} frames")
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
