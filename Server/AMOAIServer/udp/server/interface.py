"""Receive camera frames and forward them to the selected Vision services over HTTP."""

from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from http.client import HTTPException
import json
import logging
import os
import socket
from threading import Lock, Thread
from time import monotonic, monotonic_ns
from urllib.request import Request, urlopen

from common.preview_server import LatestFrame, PreviewServer
from common.protocol import (
    ALL_VISIONS, CLOCK_PROBE, CLOCK_PROBE_MAGIC, CLOCK_REPLY, CLOCK_REPLY_MAGIC,
    FRAME_TIMING, FRAME_TIMING_MAGIC, MAX_DATAGRAM_BYTES, MAX_VISION_REPLY_BYTES,
    PREVIEW_ONLY, SERVICES, TIMING_ENABLE, Chunk, digest, image_type, parse_datagram, split_image,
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


def send_reply(sock, address, packet):
    try:
        sock.sendto(packet, address)
    except OSError:
        logging.warning("Could not send a UDP test reply")


def vision_receipt(result):
    return {key: value for key, value in result.items() if key not in ("lane", "robot_id")}


def reply(sock, address, response, *, lane_results=False):
    if lane_results:
        packet = json.dumps(response, separators=(",", ":")).encode()
        if len(packet) <= MAX_DATAGRAM_BYTES:
            send_reply(sock, address, packet)
            return
        if len(packet) <= MAX_VISION_REPLY_BYTES:
            frame_id = bytes.fromhex(response["frame_id"])
            for datagram in split_image(frame_id, 1, packet):
                send_reply(sock, address, datagram)
            return
        logging.warning("Vision reply too large for Pinky frame=%s", response["frame_id"])

    if "results" in response:
        response = {**response, "results": {key: vision_receipt(value)
                                            for key, value in response["results"].items()}}
    else:
        response = vision_receipt(response)
    send_reply(sock, address, json.dumps(response).encode())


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


class Receiver:
    def __init__(self, sock, pool, preview):
        self.sock = sock
        self.lane_results = os.getenv("AMO_PINKY_LANE_RESULTS") == "1"
        self.pool = pool
        self.preview = preview
        self.latest_preview_started_at = 0.0
        self.preview_lock = Lock()
        self.partial = {}
        self.running = {}
        self.recent = {}
        self.timing_senders = {}
        self.frame_timings = {}
        self.live_assemblies = {}
        self.latest_vision = LatestVision(self.dispatch)

    def accept_frame(self, frame_id, route, image, started_at, on_received, source,
                     *, camera=None, sequence=0, complete=None):
        """Both transports reach this point with exactly one complete image."""
        content_type = image_type(image)
        on_received(monotonic_ns())
        if content_type == "image/jpeg":
            with self.preview_lock:
                if started_at >= self.latest_preview_started_at:
                    self.latest_preview_started_at = started_at
                    self.preview.publish(image)
        if route == PREVIEW_ONLY:
            return {}
        if camera is not None:
            self.latest_vision.offer(LiveFrame(camera, sequence, frame_id, image, route,
                                               source, monotonic(), complete))
            return {}
        return self.dispatch(frame_id, route, image, source)

    def dispatch(self, frame_id, route, image, source, robot_id=None):
        destinations = SERVICES if route == ALL_VISIONS else (route,)
        return {
            vision_id: self.pool.submit(forward, frame_id, vision_id, image, source, robot_id)
            for vision_id in destinations
        }

    def remember(self, key, result):
        self.recent[key] = (monotonic() + RESULT_CACHE_SECONDS, result)
        if len(self.recent) > MAX_RECENT:
            del self.recent[next(iter(self.recent))]

    def finish(self, key, response):
        result = {"frame_id": key[1].hex(), **response}
        self.remember(key, result)
        reply(self.sock, key[0], result)

    def record_timing(self, key, now, completed_ns, cache=False):
        address, frame_id = key
        if address not in self.timing_senders:
            return
        timing = FRAME_TIMING.pack(FRAME_TIMING_MAGIC, frame_id, completed_ns)
        if cache:
            self.frame_timings[key] = (now + RESULT_CACHE_SECONDS, timing)
            if len(self.frame_timings) > MAX_RECENT:
                del self.frame_timings[next(iter(self.frame_timings))]
        send_reply(self.sock, address, timing)

    def discard_live_assembly(self, state, reason):
        frame = state.frame
        if frame is None:
            return
        state.frame = None
        first = frame.first
        if first.vision_id != PREVIEW_ONLY:
            logging.info("UDP live incomplete frame=%s robot=%s chunks=%d/%d reason=%s",
                         first.frame_id.hex(), first.robot_id, len(frame.parts), first.count, reason)
            reply(self.sock, state.address, {"frame_id": first.frame_id.hex(), "ok": False, "error": reason})

    def receive_live(self, address, chunk, now):
        robot_id, sequence, route = chunk.robot_id, chunk.sequence, chunk.vision_id
        if sequence <= 0 or (route not in (ALL_VISIONS, PREVIEW_ONLY) and route not in SERVICES):
            return
        state = self.live_assemblies.get(robot_id)
        if state is None or sequence > state.sequence:
            if state is None and len(self.live_assemblies) >= MAX_ACTIVE:
                return
            if state is not None:
                self.discard_live_assembly(state, "frame_superseded")
            frame = Assembly(chunk, now, now + LIVE_ASSEMBLY_SECONDS)
            state = LiveAssembly(sequence, now, address, frame)
            self.live_assemblies[robot_id] = state
        assembly = state.frame
        if (sequence != state.sequence or address != state.address or assembly is None
                or chunk.frame_id != assembly.first.frame_id):
            return

        def record_timing(completed_ns):
            self.record_timing((address, chunk.frame_id), now, completed_ns)
            logging.info("UDP live received frame=%s bytes=%d robot=%s",
                         chunk.frame_id.hex(), len(image), robot_id)

        def complete(result):
            reply(self.sock, address, {"frame_id": chunk.frame_id.hex(), **result}, lane_results=self.lane_results)

        try:
            image = assembly.add(chunk)
            if image is None:
                return
            state.frame = None
            self.accept_frame(chunk.frame_id, route, image, assembly.started_at, record_timing,
                              "UDP image assembled", camera=("udp", robot_id), sequence=sequence, complete=complete)
        except ValueError:
            state.frame = None
            if route != PREVIEW_ONLY:
                complete({"ok": False, "error": "invalid_image"})

    def sweep(self, now):
        self.latest_vision.sweep(now)
        for robot_id, state in tuple(self.live_assemblies.items()):
            if state.frame is not None and now >= state.frame.deadline:
                self.discard_live_assembly(state, "incomplete_image")
            if now - state.last_seen >= CAMERA_IDLE_SECONDS:
                del self.live_assemblies[robot_id]
        for address, deadline in tuple(self.timing_senders.items()):
            if now >= deadline:
                del self.timing_senders[address]
        for key, (deadline, _) in tuple(self.frame_timings.items()):
            if now >= deadline:
                del self.frame_timings[key]
        for key, (deadline, _) in tuple(self.recent.items()):
            if now >= deadline:
                del self.recent[key]
        for key, assembly in tuple(self.partial.items()):
            if now >= assembly.deadline:
                del self.partial[key]
                if assembly.first.vision_id != PREVIEW_ONLY:
                    logging.warning(
                        "UDP image incomplete frame=%s received_chunks=%d expected_chunks=%d",
                        key[1].hex(), len(assembly.parts), assembly.first.count,
                    )
                    self.finish(key, {"ok": False, "error": "incomplete_image"})
        for key, (route, jobs) in tuple(self.running.items()):
            if any(not job.done() for job in jobs.values()):
                continue
            del self.running[key]
            self.finish(key, collect_results(key[1], route, jobs))

    def receive(self, address, data, now):
        if data == TIMING_ENABLE:
            if address in self.timing_senders or len(self.timing_senders) < MAX_ACTIVE:
                self.timing_senders[address] = now + 25
            return
        if data.startswith(CLOCK_PROBE_MAGIC) and len(data) == CLOCK_PROBE.size:
            server_receive = monotonic_ns()
            _, client_send = CLOCK_PROBE.unpack(data)
            send_reply(self.sock, address, CLOCK_REPLY.pack(
                CLOCK_REPLY_MAGIC, client_send, server_receive, monotonic_ns(),
            ))
            return
        try:
            chunk = parse_datagram(data)
        except ValueError:
            return
        if chunk.robot_id is not None:
            self.receive_live(address, chunk, now)
            return
        key = (address, chunk.frame_id)
        if chunk.index == 0 and key in self.frame_timings:
            send_reply(self.sock, address, self.frame_timings[key][1])
        if key in self.running:
            return
        if key in self.recent:
            result = self.recent[key][1]
            if chunk.index == 0 and result is not None:
                reply(self.sock, address, result)
            return
        route = chunk.vision_id
        if route not in (ALL_VISIONS, PREVIEW_ONLY) and route not in SERVICES:
            if chunk.index == 0:
                self.partial.pop(key, None)
                self.finish(key, {"ok": False, "error": "unknown_vision_id", "vision_id": chunk.vision_id})
            return
        if key not in self.partial:
            if len(self.partial) + len(self.running) >= MAX_ACTIVE:
                if route != PREVIEW_ONLY:
                    self.finish(key, {"ok": False, "error": "interface_busy"})
                return
            timeout = PREVIEW_ASSEMBLY_SECONDS if route == PREVIEW_ONLY else ASSEMBLY_SECONDS
            self.partial[key] = Assembly(chunk, now, now + timeout)

        assembly = self.partial[key]

        def record_timing(completed_ns):
            self.record_timing(key, now, completed_ns, cache=True)

        try:
            image = assembly.add(chunk)
            if image is None:
                return
            jobs = self.accept_frame(
                chunk.frame_id, route, image, assembly.started_at, record_timing, "UDP image assembled",
            )
        except ValueError as error:
            del self.partial[key]
            if route != PREVIEW_ONLY:
                self.finish(key, {"ok": False, "error": str(error)})
            return
        del self.partial[key]
        if jobs:
            self.running[key] = (route, jobs)
        else:
            self.remember(key, None)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    udp_host = os.getenv("AMO_INTERFACE_UDP_HOST", "0.0.0.0")
    udp_port = int(os.getenv("AMO_INTERFACE_UDP_PORT", "5000"))
    preview_host = os.getenv("AMO_INTERFACE_PREVIEW_HOST", "0.0.0.0")
    preview_port = int(os.getenv("AMO_INTERFACE_PREVIEW_PORT", "8080"))
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock, ThreadPoolExecutor(max_workers=3) as pool:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind((udp_host, udp_port))
        sock.settimeout(0.02)
        preview = LatestFrame()
        router = Receiver(sock, pool, preview)
        with PreviewServer((preview_host, preview_port), preview) as preview_server:
            Thread(target=preview_server.serve_forever, daemon=True).start()
            logging.info("AMO AI Interface listening on UDP port %d and HTTP preview port %d", udp_port, preview_port)
            try:
                while True:
                    router.sweep(monotonic())
                    try:
                        data, address = sock.recvfrom(MAX_DATAGRAM_BYTES + 1)
                    except TimeoutError:
                        continue
                    router.receive(address, data, monotonic())
            finally:
                preview_server.shutdown()


if __name__ == "__main__":
    main()
