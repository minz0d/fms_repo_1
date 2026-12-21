"""Junction crossing without a map: signal at the stop line, then the turn."""

import math
import unittest
from types import SimpleNamespace

from amode_drive.follow import Limits
from amode_drive.junction import (
    TURNS,
    Junction,
    JunctionConfig,
    TurnShape,
    turn_path,
)


def _sense(t, heads=None, heads_t=-math.inf, odom=(0.0, 0.0, 0.0)):
    return SimpleNamespace(t=t, heads=heads or {}, heads_t=heads_t, odom=odom)


class TurnPathTest(unittest.TestCase):
    def test_a_right_turn_ends_on_the_exit_lane_heading_right(self) -> None:
        pts = turn_path((0.0, 0.0, 0.0), (0.3, 0.05), 'right', TurnShape(0.2, 0.05))
        end_arc = (0.35 + 0.2, -0.2)
        self.assertTrue(any(math.dist(p, end_arc) < 0.005 for p in pts))
        (ax, ay), (bx, by) = pts[-2], pts[-1]
        self.assertAlmostEqual(math.atan2(by - ay, bx - ax), -math.pi / 2, 3)

    def test_a_left_turn_bends_left_from_the_anchor_heading(self) -> None:
        anchor = (1.0, 1.0, math.pi / 2)
        pts = turn_path(anchor, (1.0, 1.3), 'left', TURNS['left'])
        r, lead = TURNS['left'].radius, TURNS['left'].lead_m
        self.assertLess(math.dist(pts[-1], (1.0 - r - 0.6, 1.3 + lead + r)), 0.01)


class SignalTest(unittest.TestCase):
    def setUp(self) -> None:
        self.lim = Limits()

    def test_red_waits_and_green_goes(self) -> None:
        j = Junction(JunctionConfig(turn='left', gate='signal'))
        self.assertFalse(j.go(_sense(1.0, {'TL-W': 'RED'}, 1.0), 0.0, 0.0, self.lim))
        self.assertTrue(j.go(_sense(2.0, {'TL-W': 'GREEN'}, 2.0), 0.0, 0.0, self.lim))

    def test_without_a_signal_it_stops_waits_and_goes(self) -> None:
        j = Junction(JunctionConfig(turn='right', gate='auto'))
        self.assertFalse(j.go(_sense(1.0), 0.0, 0.0, self.lim))
        self.assertTrue(j.go(_sense(3.0), 0.0, 0.0, self.lim))

    def test_a_run_without_a_turn_never_enters(self) -> None:
        j = Junction(JunctionConfig(turn=''))
        self.assertFalse(j.go(_sense(1.0, {'TL-W': 'GREEN'}, 1.0), 0.0, 0.0, self.lim))


class LeaveTest(unittest.TestCase):
    def _turning(self) -> Junction:
        j = Junction(JunctionConfig(turn='right'))
        j.lines.line, j.anchor = (0.3, 0.0), (0.0, 0.0, 0.0)
        j.begin((0.0, 0.0, 0.0))
        return j

    def test_the_exit_lane_takes_over_once_turned_and_on_the_path(self) -> None:
        j = self._turning()
        shape = TURNS['right']
        cx = 0.3 + shape.lead_m + shape.radius
        lane = [(cx, -shape.radius - 0.05 - 0.02 * k) for k in range(6)]
        odom = (cx - 0.02, -shape.radius + 0.02, -math.radians(70))
        j.at = j.line.project(odom[:2])[0]
        self.assertTrue(j.leave(_sense(5.0, odom=odom), lane))
        aside = [(x + 0.12, y) for x, y in lane]
        self.assertFalse(j.leave(_sense(5.0, odom=odom), aside))

    def test_no_hand_over_early_in_the_turn(self) -> None:
        j = self._turning()
        lane = [(0.5, -0.1 - 0.02 * k) for k in range(6)]
        self.assertFalse(j.leave(_sense(5.0, odom=(0.4, -0.02, -0.5)), lane))


if __name__ == '__main__':
    unittest.main()
