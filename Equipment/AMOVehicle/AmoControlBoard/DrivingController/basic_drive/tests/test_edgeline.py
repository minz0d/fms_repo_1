"""Edge line lane guess and the lane source choice (simulated only)."""

import math
import unittest

import numpy as np
from amode_drive.edgeline import centre_guess
from amode_drive.lanechoice import LaneChoice
from amode_drive.stopline import Ground

from .test_stopline import _calib

CARPET, ROAD, PAINT = (170, 180, 185), (95, 100, 98), (245, 248, 250)


def _floor(g: Ground, paint) -> np.ndarray:
    """Render a floor: paint(x, y) -> BGR or None (carpet), per pixel."""
    v, u = np.mgrid[0:480, 0:640].astype(float)
    k = np.linalg.inv(g.k)
    rays = g.r @ (k @ np.stack([u.ravel(), v.ravel(), np.ones(u.size)]))
    down = rays[2] < -1e-3
    s = np.where(down, -g.t[2] / np.where(down, rays[2], -1.0), 0.0)
    x, y = g.t[0] + s * rays[0], g.t[1] + s * rays[1]
    img = np.zeros((480 * 640, 3), np.uint8)
    img[:] = (200, 205, 210)  # Walls above the horizon.
    img[down] = CARPET
    for colour, mask in paint(x, y):
        img[down & mask] = colour
    return img.reshape(480, 640, 3)


def _right_bend(x, y):
    """A lane bending right (centre radius 0.25 m), the inner line out of view."""
    r = np.hypot(x - 0.1, y + 0.25)
    ahead = x > 0.1
    road = ahead & (r > 0.16) & (r < 0.34)
    road |= ~ahead & (np.abs(y) < 0.09)
    line = ahead & (r >= 0.34) & (r < 0.36)
    line |= ~ahead & (y >= 0.09) & (y < 0.11)
    return [(ROAD, road), (PAINT, line)]


def _across(x, y):
    """Road ahead with a white band straight across it."""
    road = (np.abs(y) < 0.3) & (x < 0.5)
    return [(ROAD, road), (PAINT, road & (x > 0.3) & (x < 0.33))]


class EdgeLineTest(unittest.TestCase):
    def setUp(self) -> None:
        self.g = Ground(_calib())

    def test_outer_line_gives_a_centre_inside_the_bend(self) -> None:
        found = centre_guess(_floor(self.g, _right_bend), self.g)
        self.assertIsNotNone(found)
        line, centre = found
        self.assertLess(math.hypot(*line[0]), math.hypot(*line[-1]))
        for (lx, ly), (cx, cy) in zip(line, centre, strict=True):
            if lx > 0.15:
                self.assertAlmostEqual(
                    math.hypot(lx - 0.1, ly + 0.25), 0.34, delta=0.02
                )
                self.assertAlmostEqual(
                    math.hypot(cx - 0.1, cy + 0.25), 0.26, delta=0.03
                )

    def test_a_line_across_the_way_is_not_an_edge(self) -> None:
        self.assertIsNone(centre_guess(_floor(self.g, _across), self.g))

    def test_carpet_alone_gives_nothing(self) -> None:
        self.assertIsNone(centre_guess(_floor(self.g, lambda x, y: []), self.g))


class LaneChoiceTest(unittest.TestCase):
    def test_edge_leads_after_a_loss_until_the_stack_agrees(self) -> None:
        good = [(0.2 + 0.05 * i, 0.0) for i in range(6)]
        junk = [(x, y + 0.09) for x, y in good]  # Paired with the board edge.
        c = LaneChoice()
        self.assertEqual(c.pick(1.0, good, 1.0, good, 1.0)[2], 'vision')
        self.assertEqual(c.pick(1.1, None, -1.0, good, 1.1)[2], 'edge')
        self.assertEqual(c.pick(1.2, junk, 1.2, good, 1.2)[2], 'edge')
        for t in (1.3, 1.4):
            self.assertEqual(c.pick(t, good, t, good, t)[2], 'edge')
        self.assertEqual(c.pick(1.5, good, 1.5, good, 1.5)[2], 'vision')

    def test_edge_never_overrides_a_steady_stack(self) -> None:
        good = [(0.2 + 0.05 * i, 0.0) for i in range(6)]
        side = [(x, -2 * (x - 0.2)) for x, _ in good]  # Edge into a side road.
        c = LaneChoice()
        for t in (1.0, 1.1, 1.2):
            self.assertEqual(c.pick(t, good, t, side, t)[2], 'vision')

    def test_lost_edge_hands_back_to_the_stack(self) -> None:
        good = [(0.2 + 0.05 * i, 0.0) for i in range(6)]
        c = LaneChoice()
        c.pick(1.0, None, -1.0, good, 1.0)
        self.assertEqual(c.pick(1.5, good, 1.5, None, -1.0)[2], 'none')
        self.assertEqual(c.pick(2.1, good, 2.1, None, -1.0)[2], 'vision')

    def test_an_edge_guess_off_the_last_path_is_another_line(self) -> None:
        good = [(0.2 + 0.05 * i, 0.0) for i in range(6)]
        other = [(x, y - 0.09) for x, y in good]  # Side road line at a junction.
        c = LaneChoice()
        self.assertEqual(c.pick(1.0, None, -1.0, good, 1.0)[2], 'edge')
        self.assertEqual(c.pick(1.1, None, -1.0, other, 1.1)[2], 'none')
        self.assertEqual(c.pick(2.7, None, -1.0, other, 2.7)[2], 'edge')  # Old path.

    def test_in_a_tight_corner_the_edge_line_leads(self) -> None:
        good = [(0.2 + 0.05 * i, 0.0) for i in range(6)]
        other = [(x, y + 0.02) for x, y in good]
        c = LaneChoice()
        self.assertEqual(c.pick(1.0, good, 1.0, other, 1.0, True)[2], 'edge')
        self.assertEqual(c.pick(1.1, good, 1.1, other, 1.1)[2], 'edge')  # Agree 1/3.


if __name__ == '__main__':
    unittest.main()
