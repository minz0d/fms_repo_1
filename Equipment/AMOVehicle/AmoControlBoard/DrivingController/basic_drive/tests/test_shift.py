"""Lane change and overtaking without a map (vision mode, functions 4 and 5)."""

import math
import unittest
from types import SimpleNamespace

from amode_drive import commands
from amode_drive.follow import Limits
from amode_drive.geometry import Polyline
from amode_drive.shift import Lead, ShiftConfig, Shifter, change_path, extend

STRAIGHT = Polyline([(x * 0.02 - 0.15, 0.0) for x in range(26)])  # -0.15 .. 0.35


def sense(scan, t=0.0):
    return SimpleNamespace(t=t, scan=scan, odom=(0.0, 0.0, 0.0))


class ChangePathTest(unittest.TestCase):
    def test_ends_one_lane_over_without_a_corner(self):
        cfg = ShiftConfig()
        pts = change_path((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 'right', cfg)
        self.assertAlmostEqual(pts[0][1], 0.0)
        self.assertAlmostEqual(pts[-1][1], -cfg.width_m, places=6)
        steps = [
            math.atan2(b[1] - a[1], b[0] - a[0])
            for a, b in zip(pts, pts[1:], strict=False)
        ]
        self.assertLess(max(abs(y) for y in steps), math.radians(40))
        turn = max(abs(b - a) for a, b in zip(steps, steps[1:], strict=False))
        self.assertLess(turn / 0.02, 6.0)  # Curvature 1/m: radius above 0.17 m.

    def test_follows_the_anchor_heading(self):
        pts = change_path((1.0, 2.0, math.pi / 2), (1.0, 2.0, math.pi / 2), 'left',
                          ShiftConfig())  # fmt: skip
        self.assertAlmostEqual(pts[-1][0], 1.0 - 0.195, places=6)
        self.assertGreater(pts[-1][1], 2.9)

    def test_extend_goes_straight_past_the_seen_ends(self):
        line = extend(STRAIGHT.points, 0.7, 0.6)
        self.assertLessEqual(line.points[0][0], -0.69)
        self.assertGreaterEqual(line.points[-1][0], 0.59)
        self.assertTrue(all(abs(y) < 1e-9 for _, y in line.points))


class FreeLaneTest(unittest.TestCase):
    def test_car_beside_or_behind_blocks_that_side_only(self):
        sh = Shifter(ShiftConfig())
        car = [(-0.25, -0.135), (-0.2, -0.135), (-0.15, -0.135)]  # Near side seen.
        self.assertFalse(sh.free(sense(car), STRAIGHT, 'right'))
        self.assertTrue(sh.free(sense(car), STRAIGHT, 'left'))
        self.assertTrue(sh.free(sense([(-0.9, -0.15)]), STRAIGHT, 'right'))
        self.assertTrue(sh.free(sense([(0.4, 0.0)]), STRAIGHT, 'right'))  # Own lane.
        self.assertFalse(sh.free(sense(None), STRAIGHT, 'left'))  # No LiDAR.

    def test_parked_car_ahead_caps_speed_and_counts_as_blocking(self):
        sh = Shifter(ShiftConfig())
        lim = Limits()
        box = [(0.45, y / 100) for y in range(-5, 6)]
        for k in range(30):
            caps = sh.caps(sense(box, k * 0.05), STRAIGHT, 0.0, lim, True)
        self.assertIn('vehicle', caps)
        self.assertIsNotNone(sh.blocked_since)
        held = sh.caps(sense([], 1.55), STRAIGHT, 0.0, lim, True)  # One scan missed.
        self.assertIn('vehicle', held)
        self.assertEqual(sh.caps(sense([], 2.5), STRAIGHT, 0.0, lim, True), {})
        self.assertEqual(Shifter().caps(sense([]), STRAIGHT, 0.0, lim, True), {})

    def test_planned_change_waits_for_a_gap(self):
        sh = Shifter(ShiftConfig())
        sh.reset([(0.2, 'left')])
        busy = sense([(-0.1, 0.14), (0.0, 0.14)])
        self.assertIsNone(sh.decide(busy, STRAIGHT, None, 0.3, 0.0, None))
        self.assertEqual(sh.waits, 1)
        self.assertIsNone(sh.decide(sense([]), STRAIGHT, None, 0.1, 0.0, None))
        self.assertEqual(sh.decide(sense([]), STRAIGHT, None, 0.3, 0.0, None), 'change')
        self.assertEqual(sh.side, 'left')
        self.assertEqual(sh.room, [0, 1])  # One lane back to the right now.

    def test_no_change_in_a_bend_or_before_a_stop_line(self):
        sh = Shifter(ShiftConfig())
        sh.reset([(0.0, 'left')])
        self.assertIsNone(sh.decide(sense([]), STRAIGHT, None, 0.3, 2.5, None))
        self.assertIsNone(sh.decide(sense([]), STRAIGHT, None, 0.3, 0.0, 0.2))


class LeadTest(unittest.TestCase):
    def test_parked_vehicle_reads_still_despite_noise(self):
        lead, gap = Lead(), 0.5
        for k in range(40):  # Robot at 0.05 m/s closing on a parked box.
            noise = 0.005 * (1 if k % 2 else -1)
            v = lead.update(k * 0.05, gap - 0.05 * k * 0.05 + noise, 0.05)
        self.assertLess(abs(v), 0.02)


class CommandTest(unittest.TestCase):
    def test_change_command(self):
        self.assertEqual(
            commands.parse('{"cmd": "change", "side": "left"}').side, 'left'
        )
        with self.assertRaises(ValueError):
            commands.parse('{"cmd": "change"}')


if __name__ == '__main__':
    unittest.main()
