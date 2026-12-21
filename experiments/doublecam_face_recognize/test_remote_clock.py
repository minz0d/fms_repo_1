import io
import json
import threading
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from stereo_lab import Remote


class Response(io.BytesIO):
    def __init__(self, data, headers=None):
        super().__init__(data)
        self.headers = headers or {}


class ClockTests(unittest.TestCase):
    def test_uncertainty_includes_drift_and_stale_clock_fails_closed(self):
        remote = Remote('http://test', 'token')
        remote._estimate = (123, 1_000_000, 100.0)
        self.assertEqual(remote._clock(110)[1], 6_000_000)
        self.assertTrue(np.isinf(remote._clock(161)[1]))

    def simulate_sync(self, remote, rtt_ns):
        times = []
        for i in range(9):
            start = 105_000_000_000 + i * 50_000_000
            times.extend([start, start + rtt_ns])
        remote.get = lambda path: Response(
            json.dumps({'remote_ns': 105_000_000_000 + rtt_ns / 2 + 2000}).encode()
        )
        with (
            patch('remote.time.monotonic', return_value=105.5),
            patch('remote.time.monotonic_ns', side_effect=times),
        ):
            remote.sync()

    def test_slow_new_sync_does_not_replace_better_bounded_estimate(self):
        remote = Remote('http://test', 'token')
        remote._estimate = (1000, 1_000_000, 100.0)
        original = remote._estimate
        self.simulate_sync(remote, 40_000_000)
        self.assertEqual(remote._estimate, original)

    def test_lower_latency_sample_can_refresh_estimate(self):
        remote = Remote('http://test', 'token')
        remote._estimate = (1000, 20_000_000, 100.0)
        self.simulate_sync(remote, 2_000_000)
        self.assertEqual(remote._estimate[1], 1_000_000)

    def test_background_sync_does_not_block_frame_reception(self):
        remote = Remote('http://test', 'token')
        remote._estimate = (0, 1_000_000, 199.0)
        entered, release = threading.Event(), threading.Event()

        def blocked_sync():
            entered.set()
            release.wait(2)

        remote.sync = blocked_sync
        jpeg = cv2.imencode('.jpg', np.zeros((20, 20, 3), np.uint8))[1].tobytes()
        remote.get = lambda path: Response(
            jpeg, {'X-Capture-Ns': '200000000000', 'X-Sequence': '5'}
        )
        try:
            with patch('remote.time.monotonic', return_value=200.0):
                _, seq, frame = remote.frame()
            self.assertTrue(entered.wait(0.2))
            self.assertEqual(seq, 5)
            self.assertEqual(frame.shape, (20, 20, 3))
        finally:
            release.set()
            if remote._sync_thread:
                remote._sync_thread.join(0.2)


if __name__ == '__main__':
    unittest.main(verbosity=2)
