import io
import unittest
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from threading import Thread
from time import monotonic
from unittest.mock import patch

from common.drive_results import DRIVE_STATE_PATH
from drive_receiver import DriveServer
from proximity_floor_drive import ProximityFloorController, read_proximity_state
from red_floor_drive import read_drive_state
from server.drive_http import DriveHttp


class ProximityTests(unittest.TestCase):
    def setUp(self):
        self.ctrl = ProximityFloorController(60)

    def step(self, t, sign=None, height=None, floor="clear", speed=.08):
        with patch("proximity_floor_drive.monotonic", return_value=t):
            state = self.ctrl.update({
                "limit_kmh": sign, "sign_height_px": height,
                "floor": {"entry": "red", "exit": floor},
            }, speed)
        return state["applied_limit_kmh"]

    def test_general_floor_only_slows_for_three_near_forward_frames(self):
        for i in range(5):
            self.assertEqual(self.step(i, 30, 15), 50)
        self.assertEqual(self.step(5), 50)
        for i in range(3):
            self.assertEqual(self.step(6+i, 30, 60, speed=-.03), 50)
        for i in range(2):
            self.assertEqual(self.step(9+i, 30, 60), 50)
        self.assertEqual(self.step(11), 50)
        self.assertEqual([self.step(x, 30, 60) for x in (12, 13, 14)], [50, 50, 30])

    def test_exit_does_not_require_sign_loss_and_timer_needs_uninterrupted_clear(self):
        for i in range(3):
            self.assertEqual(self.step(i, 50, 24, "red"), 30)
        for t, floor in ((3, "clear"), (5, "red"), (6, "clear"), (8, "uncertain"), (9, "clear")):
            self.assertEqual(self.step(t, 50, 24, floor), 30)
        self.assertEqual(self.step(11.99, 50, 24), 30)
        self.assertEqual(self.step(12, 50, 24), 50)

    def test_prior_50_and_outside_50_do_not_authorize_exit(self):
        for i in range(3):
            self.step(i, 50, 24)
        self.assertEqual(self.step(3, floor="red"), 30)
        for i in range(4, 10):
            self.assertEqual(self.step(i, 50, 24), 30)

    def test_optional_pass_mode_requires_near_then_three_fresh_misses(self):
        self.ctrl = ProximityFloorController(160, after_loss=True)
        for height in (40, 50, 55, None, None, None):
            self.assertEqual(self.step(0, 30 if height else None, height), 50)
        for height in (160, 164, 180, None, None, 120, None, None):
            self.assertEqual(self.step(0, 30 if height else None, height), 50)
        self.assertEqual(self.step(0), 30)

    def test_stale_discards_exit_memory(self):
        for i in range(3):
            self.step(i, 50, 24, "red")
        self.ctrl.invalidate()
        self.assertEqual(self.step(3), 30)
        self.assertEqual(self.step(9), 30)

    def test_wire_pairs_height_with_winning_sign_and_keeps_original_json(self):
        with DriveServer(("127.0.0.1", 0), None, "pinky_test") as drive, ThreadPoolExecutor(1) as pool:
            worker = Thread(target=drive.serve_forever, daemon=True)
            worker.start()
            try:
                url = f"http://127.0.0.1:{drive.server_port}{DRIVE_STATE_PATH}"
                sender = DriveHttp(url, pool)
                signs = [{"limit_kmh": 50, "confidence": .9, "box": [0, 0, 10, 80]},
                         {"limit_kmh": 30, "confidence": .95, "box": [4, 5, 35, 65]}]
                for stamp, detections, expected in ((1, signs, 60), (2, [], None)):
                    frame = b"drive123" + stamp.to_bytes(8, "big")
                    floor = {"entry": "clear", "exit": "red"}
                    report = {"results": {"3": {"ok": True, "speed_signs": detections, "floor": floor}}}
                    with redirect_stdout(io.StringIO()):
                        sender.offer(frame, "pinky_test", stamp, report)
                        sender.sweep(monotonic())
                        sender.running.result(timeout=2)
                    token, seen, enriched = read_proximity_state(url)
                    self.assertEqual((token, seen), (frame.hex(), stamp))
                    self.assertEqual(enriched.pop("sign_height_px"), expected)
                    self.assertEqual(enriched["limit_kmh"], 30 if detections else None)
                    self.assertEqual(read_drive_state(url)[2], enriched)
            finally:
                drive.shutdown()
                worker.join()


if __name__ == "__main__":
    unittest.main()
