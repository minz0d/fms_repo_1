"""Camera frames over UDP: one JPEG per frame, split into datagrams.

Each datagram carries a 32 byte header (big endian):

    magic 'AMV1' | vehicle u8 | flags u8 | chunk u16 | chunks u16 | pad u16
    frame_seq u32 | capture_ns i64 | send_ns i64

capture_ns is the sender's clock when the image was taken, send_ns when it
was sent; the receiver uses them to find the delay and the clock offset.
There is no retransmission: a frame missing a chunk is dropped, and only the
newest complete frame matters.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass, field

MAGIC = b'AMV1'
HEADER = struct.Struct('>4sBBHHHIqq')
CHUNK = 1200  # Payload bytes; header plus payload stays under a 1500 byte MTU.
MAX_CHUNKS = 400  # 480 kB; larger frames are refused.


@dataclass(frozen=True, slots=True)
class Frame:
    vehicle: int
    seq: int
    capture_ns: int
    send_ns: int
    jpeg: bytes


def split(frame: Frame, chunk: int = CHUNK) -> list[bytes]:
    parts = [frame.jpeg[i : i + chunk] for i in range(0, len(frame.jpeg), chunk)]
    if not parts or len(parts) > MAX_CHUNKS:
        raise ValueError(f'frame of {len(frame.jpeg)} bytes cannot be sent')
    n, f = len(parts), frame
    return [
        HEADER.pack(MAGIC, f.vehicle, 0, i, n, 0, f.seq, f.capture_ns, f.send_ns) + part
        for i, part in enumerate(parts)
    ]


@dataclass(slots=True)
class _Partial:
    chunks: int
    capture_ns: int
    send_ns: int
    vehicle: int
    parts: dict[int, bytes] = field(default_factory=dict)


class Assembler:
    """Rebuilds frames; keeps at most `window` frames in flight.

    Frames older than the newest delivered one are ignored, so a late
    datagram never moves the picture backwards. Sequence numbers wrap at 2^32.
    """

    def __init__(self, window: int = 4) -> None:
        self.window = window
        self.partial: dict[int, _Partial] = {}
        self.last_seq: int | None = None
        self.dropped = 0
        self.bad = 0

    def _newer(self, seq: int) -> bool:
        return self.last_seq is None or self._after(seq, self.last_seq)

    def push(self, datagram: bytes) -> Frame | None:
        """Add one datagram; returns a frame when it completes one."""
        if len(datagram) < HEADER.size:
            self.bad += 1
            return None
        magic, v, _, i, n, _, seq, cap, sent = HEADER.unpack_from(datagram)
        if magic != MAGIC or not 0 < n <= MAX_CHUNKS or i >= n:
            self.bad += 1
            return None
        if not self._newer(seq):
            return None
        part = self.partial.setdefault(seq, _Partial(n, cap, sent, v))
        part.parts[i] = datagram[HEADER.size :]
        if len(part.parts) < part.chunks:
            if len(self.partial) > self.window:
                # The arriving chunk may be out of order, including at wraparound.
                oldest = seq
                for pending_seq in self.partial:
                    if self._after(oldest, pending_seq):
                        oldest = pending_seq
                del self.partial[oldest]
                self.dropped += 1
            return None
        jpeg = b''.join(part.parts[k] for k in range(part.chunks))
        stale = [k for k in self.partial if k == seq or not self._after(k, seq)]
        self.dropped += sum(1 for k in stale if k != seq)
        for k in stale:
            del self.partial[k]
        self.last_seq = seq
        return Frame(part.vehicle, seq, part.capture_ns, part.send_ns, jpeg)

    @staticmethod
    def _after(a: int, b: int) -> bool:
        return 0 < (a - b) % (1 << 32) < (1 << 31)


class ClockWatch:
    """Estimates the receiver-minus-sender clock offset from send times.

    The smallest (arrival - send) seen recently is the offset plus the shortest
    network delay; with synchronised clocks it is a few milliseconds.
    """

    def __init__(self, size: int = 60) -> None:
        self.size = size
        self.samples: list[int] = []

    def add(self, arrival_ns: int, send_ns: int) -> None:
        self.samples.append(arrival_ns - send_ns)
        del self.samples[: -self.size]

    @property
    def offset_ns(self) -> int:
        return min(self.samples) if self.samples else 0

    def synced(self, tolerance_ns: int = 30_000_000) -> bool:
        return abs(self.offset_ns) <= tolerance_ns
