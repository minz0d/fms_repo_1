"""The AMO1/AMO2 UDP receiver and the process entry point."""

import logging
import os
import socket
from concurrent.futures import ThreadPoolExecutor
from threading import Lock, Thread
from time import monotonic, monotonic_ns

from common.preview_server import LatestFrame, PreviewServer
from common.protocol import (
    ALL_VISIONS,
    MAX_DATAGRAM_BYTES,
    PREVIEW_ONLY,
    SERVICES,
    image_type,
)

from server.ingress import PacketIngress
from server.interface import (
    CAMERA_IDLE_SECONDS,
    LIVE_ASSEMBLY_SECONDS,
    MAX_ACTIVE,
    MAX_RECENT,
    RESULT_CACHE_SECONDS,
    Assembly,
    LatestVision,
    LiveAssembly,
    LiveFrame,
    collect_results,
    forward,
)
from server.replies import reply


class Receiver(PacketIngress):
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
