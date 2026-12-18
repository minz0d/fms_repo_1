"""Stop lines count only when they stay put on the floor (simulated only)."""

import unittest

from amode_drive.linememory import LineMemory


class LineMemoryTest(unittest.TestCase):
    def test_a_painted_line_counts_after_a_few_sightings(self) -> None:
        m = LineMemory()
        for i, x in enumerate((0.0, 0.02, 0.04)):
            m.add((1.0 + 0.005 * (-1) ** i, 0.0), (x, 0.0))
        self.assertIsNotNone(m.line)
        self.assertAlmostEqual(m.line[0], 1.005, places=3)

    def test_a_shine_moving_with_the_camera_never_counts(self) -> None:
        m = LineMemory()
        for i in range(20):
            x = 0.01 * i
            m.add((x + 0.3, 0.0), (x, 0.0))  # Always 30 cm ahead.
        self.assertIsNone(m.line)

    def test_sightings_while_standing_do_not_count(self) -> None:
        m = LineMemory()
        for _ in range(5):
            m.add((1.0, 0.0), (0.0, 0.0))
        self.assertIsNone(m.line)

    def test_a_confirmed_line_ignores_other_spots(self) -> None:
        m = LineMemory()
        for x in (0.0, 0.02, 0.05):
            m.add((1.0, 0.0), (x, 0.0))
        m.add((0.6, 0.0), (0.1, 0.0))
        self.assertEqual(m.line, (1.0, 0.0))


if __name__ == '__main__':
    unittest.main()
