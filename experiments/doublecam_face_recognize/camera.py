"""camera adapter for the local stereo experiment."""

import collections
import threading
import time
from typing import Any

import cv2


class Camera:
    def __init__(self, index: int, width: int = 640, height: int = 480) -> None:
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(
                f'Cannot open camera {index}; close other camera apps or try --camera 2'
            )
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frames = collections.deque(maxlen=45)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self) -> None:
        seq = 0
        while not self.stop.is_set():
            ok, frame = self.cap.read()
            # Host delivery timestamp, NOT a hardware exposure timestamp.
            stamp = time.monotonic_ns()
            if not ok:
                time.sleep(0.02)
                continue
            seq += 1
            with self.lock:
                self.frames.append((stamp, seq, frame))

    def latest(self) -> Any:
        """Return the newest delivery-timestamped frame, or None."""
        with self.lock:
            return self.frames[-1] if self.frames else None

    def nearest(self, stamp: int) -> Any:
        """Return the nearest buffered frame to a local monotonic nanosecond stamp."""
        with self.lock:
            return (
                min(self.frames, key=lambda f: abs(f[0] - stamp))
                if self.frames
                else None
            )

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=2)
        self.cap.release()
