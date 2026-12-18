"""Stop line detection on synthetic camera images (simulated only)."""

import math
import unittest

import numpy as np
from Vision.driving_perception.stopline import Ground, find


def _calib(tilt_deg=7.8, z=0.062, x=0.04, f=637.0) -> dict:
    """Close to a Pinky lane camera: 640x480, 62 mm high, tilted down."""
    th = math.radians(tilt_deg)
    r0 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    c, s = math.cos(th), math.sin(th)
    t = np.eye(4)
    t[:3, :3] = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) @ r0
    t[:3, 3] = (x, 0.0, z)
    return {'camera_matrix': [[f, 0, 320], [0, f, 240], [0, 0, 1]],
            'optical_to_base': t.tolist(), 'image_size': [640, 480]}  # fmt: skip


def _row(g: Ground, ahead: float) -> int:
    return min(range(g.horizon, 480), key=lambda v: abs(g.point(320, v)[0] - ahead))


class StopLineTest(unittest.TestCase):
    def setUp(self) -> None:
        self.g = Ground(_calib())
        self.img = np.full((480, 640, 3), 45, np.uint8)  # Dark board.
        self.img[300:480, 300:318] = 220  # An arrow stem: narrow, vertical.
        for u in range(40, 600, 90):  # Short lane dashes.
            self.img[400:404, u : u + 40] = 220

    def test_finds_the_line_and_its_distance(self) -> None:
        near, far = _row(self.g, 0.30), _row(self.g, 0.325)
        self.img[far : near + 1, 60:600] = 225
        line = find(self.img, self.g)
        self.assertIsNotNone(line)
        self.assertAlmostEqual(line.distance, 0.30, delta=0.01)
        self.assertAlmostEqual(line.thickness, 0.025, delta=0.008)
        self.assertLess(abs(line.yaw), 0.05)

    def test_a_line_beside_the_path_is_not_a_stop_line(self) -> None:
        near, far = _row(self.g, 0.30), _row(self.g, 0.325)
        left = max(u for u in range(640) if self.g.point(u, near)[1] > 0.06)
        self.img[far : near + 1, 0:left] = 225  # Only left of the path.
        self.assertIsNone(find(self.img, self.g))

    def test_dashes_and_arrows_are_not_stop_lines(self) -> None:
        self.assertIsNone(find(self.img, self.g))

    def test_the_wall_above_the_floor_is_ignored(self) -> None:
        self.img[: self.g.horizon + 5] = 235  # White wall down to the floor.
        self.assertIsNone(find(self.img, self.g))
