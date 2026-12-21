"""Measure JPEG delivery time with receiver timestamps and UDP clock probes."""

from contextlib import closing
from dataclasses import dataclass
from math import ceil
import socket
from statistics import median
from threading import Event, Thread
from time import monotonic_ns

from common.protocol import (
    CLOCK_PROBE, CLOCK_PROBE_MAGIC, CLOCK_REPLY, CLOCK_REPLY_MAGIC,
    FRAME_TIMING, FRAME_TIMING_MAGIC, TIMING_ENABLE,
)


NS_PER_MS = 1_000_000
NS_PER_SECOND = 1_000_000_000
CLOCK_REFRESH_SECONDS = 5
MAX_CLOCK_AGE_NS = 20 * NS_PER_SECOND
FRAME_RETENTION_NS = 10 * NS_PER_SECOND


@dataclass(frozen=True)
class ClockSample:
    measured_ns: int
    offset_ns: int
    uncertainty_ns: int


def sample_clock(sock):
    client_send = monotonic_ns()
    sock.send(CLOCK_PROBE.pack(CLOCK_PROBE_MAGIC, client_send))
    try:
        message = sock.recv(CLOCK_REPLY.size + 1)
        client_receive = monotonic_ns()
    except TimeoutError:
        return None
    if len(message) != CLOCK_REPLY.size:
        return None
    magic, sent, server_receive, server_send = CLOCK_REPLY.unpack(message)
    if magic != CLOCK_REPLY_MAGIC or sent != client_send or server_send < server_receive:
        return None

    # The unknown offset lies between these bounds if the clocks do not drift.
    lower = server_send - client_receive
    upper = server_receive - client_send
    if upper < lower:
        return None
    return ClockSample(client_receive, (lower + upper) // 2, (upper - lower + 1) // 2)


@dataclass
class TimedFrame:
    started_ns: int
    clock: ClockSample
    retry_ns: int | None = None


class UDPLatency:
    def __init__(self, peer):
        self.peer = peer
        self.clock = None
        self.frames = {}
        self.register_at_ns = 0
        self.timing_seen = False
        self.stopped = Event()
        self.thread = Thread(target=self.refresh_clock, daemon=True)

    def update_clock(self):
        with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as sock:
            sock.connect(self.peer)
            sock.settimeout(0.2)
            samples = [sample for _ in range(6) if (sample := sample_clock(sock)) is not None]
        if samples:
            self.clock = min(samples, key=lambda sample: sample.uncertainty_ns)

    def refresh_clock(self):
        while not self.stopped.wait(CLOCK_REFRESH_SECONDS):
            try:
                self.update_clock()
            except OSError:
                # A later refresh can recover after a temporary network interruption.
                continue

    def __enter__(self):
        self.update_clock()
        if self.clock is None:
            raise ValueError("UDP 시계 보정 응답을 받지 못했습니다. 최신 AI Interface가 실행 중인지 확인하세요.")
        print(f"UDP 시계 보정 probe_rtt_ms={2 * self.clock.uncertainty_ns / NS_PER_MS:.3f}", flush=True)
        self.thread.start()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.stopped.set()
        self.thread.join(timeout=2)

    def prepare(self, sock, frame_id):
        now = monotonic_ns()
        if not self.timing_seen or now >= self.register_at_ns:
            sock.send(TIMING_ENABLE)
            self.register_at_ns = now + CLOCK_REFRESH_SECONDS * NS_PER_SECOND

        for expired in [key for key, frame in self.frames.items() if now - frame.started_ns > FRAME_RETENTION_NS]:
            del self.frames[expired]

        clock = self.clock
        started = monotonic_ns()
        if clock is not None and started - clock.measured_ns <= MAX_CLOCK_AGE_NS:
            self.frames[frame_id] = TimedFrame(started, clock)

    def mark_retry(self, frame_id):
        frame = self.frames.get(frame_id)
        if frame is not None and frame.retry_ns is None:
            frame.retry_ns = monotonic_ns()

    def handle_reply(self, packet):
        if not packet.startswith(FRAME_TIMING_MAGIC):
            return False
        if len(packet) == FRAME_TIMING.size:
            _, frame_id, server_finish = FRAME_TIMING.unpack(packet)
            self.timing_seen = True
            key = frame_id.hex()
            frame = self.frames.pop(key, None)
            if frame is not None:
                finish = server_finish - frame.clock.offset_ns
                elapsed_ms = (finish - frame.started_ns) / NS_PER_MS
                error_ms = frame.clock.uncertainty_ns / NS_PER_MS
                phase = "after_retry" if frame.retry_ns is not None and finish >= frame.retry_ns else "first"
                print(f"UDP 지연 frame={key} ms={elapsed_ms:.3f} clock_error_ms={error_ms:.3f} phase={phase}",
                      flush=True)
        return True


def format_latency(values):
    ordered = sorted(values)
    return (f"중앙값 {median(ordered):.3f} ms, "
            f"p95 {ordered[ceil(len(ordered) * 0.95) - 1]:.3f} ms, "
            f"최대 {ordered[-1]:.3f} ms")
