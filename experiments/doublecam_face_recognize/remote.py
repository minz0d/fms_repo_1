"""remote adapter for the local stereo experiment."""

import json
import threading
import time
import urllib.request
from typing import Any

import cv2
import numpy as np


class Remote:
    def __init__(self, url: str, token: str) -> None:
        self.url, self.token = url.rstrip('/'), token
        self._estimate = (
            None  # Atomic tuple: offset ns, RTT uncertainty ns, local time s.
        )
        self._frame_uncertainty = None
        self._sync_thread = None
        self._sync_lock = threading.Lock()
        self._last_sync_attempt = 0
        self.synced_at = 0

    def _clock(self, now=None):
        estimate = self._estimate
        if estimate is None:
            return 0, float('inf')
        now = time.monotonic() if now is None else now
        age = max(0, now - estimate[2])
        # Conservative relative drift budget: 500 ppm. Stale estimates fail closed.
        return estimate[0], estimate[1] + age * 500_000 if age <= 60 else float('inf')

    @property
    def offset(self) -> Any:
        """Return the estimated remote-minus-local clock offset in nanoseconds."""
        return self._clock()[0]

    @property
    def uncertainty(self) -> Any:
        """Return the current software clock uncertainty estimate in nanoseconds."""
        return (
            self._frame_uncertainty
            if self._frame_uncertainty is not None
            else self._clock()[1]
        )

    def get(self, path: Any) -> Any:
        req = urllib.request.Request(
            self.url + path, headers={'X-Lab-Token': self.token}
        )
        return urllib.request.urlopen(req, timeout=2)

    def sync(self) -> None:
        if not self._sync_lock.acquire(blocking=False):
            return
        try:
            self._last_sync_attempt = time.monotonic()
            candidates = []
            for _ in range(9):
                start = time.monotonic_ns()
                try:
                    with self.get('/clock') as response:
                        remote_ns = json.loads(response.read())['remote_ns']
                except (OSError, ValueError):
                    if self._estimate is None and not candidates:
                        raise
                    continue
                end = time.monotonic_ns()
                candidates.append(
                    (end - start, remote_ns - (start + end) / 2, end / 1e9)
                )
            if candidates:
                rtt, offset, measured_at = min(candidates)
                _, existing_uncertainty = self._clock()
                if self._estimate is None or rtt / 2 <= existing_uncertainty:
                    self._estimate = (offset, rtt / 2, measured_at)
                    self.synced_at = time.monotonic()
        finally:
            self._sync_lock.release()

    def _sync_background(self):
        try:
            self.sync()
        except (OSError, ValueError):
            pass

    def frame(self) -> Any:
        if self._estimate is None:
            self.sync()
        _, clock_uncertainty = self._clock()
        interval = 2 if clock_uncertainty > 10_000_000 else 15
        if time.monotonic() - self._last_sync_attempt > interval and (
            self._sync_thread is None or not self._sync_thread.is_alive()
        ):
            self._sync_thread = threading.Thread(
                target=self._sync_background, daemon=True
            )
            self._sync_thread.start()
        with self.get('/frame.jpg') as response:
            remote_stamp = int(response.headers['X-Capture-Ns'])
            seq = int(response.headers['X-Sequence'])
            frame = cv2.imdecode(
                np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR
            )
        offset, uncertainty = self._clock()
        stamp = remote_stamp - offset
        self._frame_uncertainty = uncertainty
        if frame is None:
            raise RuntimeError('Remote JPEG decode failed')
        return int(stamp), seq, frame
