"""Poses, polylines and the UDP camera frame format."""

import math
import random
import unittest

from amode_drive.frames import Assembler, ClockWatch, Frame, split
from amode_drive.geometry import Polyline, apply, compose, crossing, inverse


class GeometryTest(unittest.TestCase):
    def test_compose_and_inverse_cancel(self) -> None:
        a = (0.3, -0.2, 0.7)
        x, y, yaw = compose(a, inverse(a))
        self.assertAlmostEqual(math.hypot(x, y) + abs(yaw), 0.0)
        self.assertAlmostEqual(apply((1.0, 0.0, math.pi / 2), (1.0, 0.0))[1], 1.0)

    def test_project_is_signed_left_positive(self) -> None:
        line = Polyline([(0.0, 0.0), (1.0, 0.0)])
        self.assertEqual(line.project((0.4, 0.1)), (0.4, 0.1))
        self.assertAlmostEqual(line.project((0.4, -0.1))[1], -0.1)
        self.assertAlmostEqual(line.at(1.2)[0], 1.2)  # Extends past the end.

    def test_bend_and_crossing(self) -> None:
        r = 0.25
        arc = Polyline(
            [(r * math.sin(k / 50), r - r * math.cos(k / 50)) for k in range(60)]
        )
        self.assertAlmostEqual(arc.bend(0.1), 1 / r, delta=0.05)
        self.assertEqual(len(crossing(arc, (0.1, -1.0), (0.1, 1.0))), 1)


class FramesTest(unittest.TestCase):
    def test_frames_survive_reordering(self) -> None:
        jpeg = bytes(random.Random(1).randrange(256) for _ in range(5000))
        parts = split(Frame(2, 7, 10, 20, jpeg))
        random.Random(2).shuffle(parts)
        asm = Assembler()
        out = [f for f in map(asm.push, parts) if f]
        self.assertEqual(len(out), 1)
        self.assertEqual((out[0].vehicle, out[0].seq, out[0].jpeg), (2, 7, jpeg))

    def test_old_and_broken_frames_are_ignored(self) -> None:
        asm = Assembler()
        self.assertIsNotNone(asm.push(split(Frame(1, 5, 0, 0, b'a'))[0]))
        self.assertIsNone(asm.push(split(Frame(1, 4, 0, 0, b'b'))[0]))
        self.assertIsNone(asm.push(b'junk'))
        wrap = split(Frame(1, 2**32 - 1, 0, 0, b'c'))[0]
        asm.last_seq = 2**32 - 2
        self.assertIsNotNone(asm.push(wrap))
        self.assertIsNotNone(asm.push(split(Frame(1, 0, 0, 0, b'd'))[0]))

    def test_incomplete_frame_is_dropped_for_a_newer_one(self) -> None:
        asm = Assembler()
        first = split(Frame(1, 1, 0, 0, bytes(3000)))
        asm.push(first[0])
        new = [f for f in map(asm.push, split(Frame(1, 2, 0, 0, b'x'))) if f]
        self.assertEqual(new[0].seq, 2)
        self.assertIsNone(asm.push(first[1]))  # The late part of frame 1.
        self.assertEqual(asm.dropped, 1)

    def test_clock_watch(self) -> None:
        watch = ClockWatch()
        for delay in (9, 5, 7):
            watch.add(1_000_000_000 + delay * 1_000_000, 1_000_000_000)
        self.assertEqual(watch.offset_ns, 5_000_000)
        self.assertTrue(watch.synced())
        watch.add(0, 2_000_000_000)
        self.assertFalse(watch.synced())


class SeenLaneTest(unittest.TestCase):
    """The lane centre from a vision LaneObservation (simulated messages)."""

    def _msg(self, left=(), right=(), centre=()):
        from types import SimpleNamespace as N

        def curve(pts):
            return N(valid=len(pts) >= 3, points=[N(x=x, y=y) for x, y in pts])

        return N(valid=bool(centre), lane_width_m=0.18, centerline=curve(centre),
                 left_boundary=curve(left), right_boundary=curve(right))  # fmt: skip

    def test_centre_line_when_seen(self) -> None:
        from amode_drive.ros.convert import _centre

        pts = [(0.2 + 0.05 * i, 0.01) for i in range(5)]
        self.assertEqual(_centre(self._msg(centre=pts)), pts)

    def test_one_boundary_is_shifted_into_the_lane(self) -> None:
        from amode_drive.ros.convert import _centre

        line = [(0.2 + 0.05 * i, 0.09) for i in range(5)]  # Left line only.
        got = _centre(self._msg(left=line))
        self.assertAlmostEqual(got[0][1], 0.0, places=6)
        line = [(0.2 + 0.05 * i, -0.09) for i in range(5)]  # Right line only.
        got = _centre(self._msg(right=line))
        self.assertAlmostEqual(got[0][1], 0.0, places=6)
        self.assertIsNone(_centre(self._msg()))

    def test_a_mislabelled_line_still_gives_the_centre(self) -> None:
        from amode_drive.ros.convert import _centre

        # The outer (left) line of a right-hand corner, labelled "right".
        r = 0.4
        line = [(r * math.sin(a), r * math.cos(a) - r + 0.09)
                for a in (0.45 + 0.05 * i for i in range(6))]  # fmt: skip
        got = _centre(self._msg(right=line))
        self.assertLess(abs(got[0][1] - (line[0][1] - 0.09)), 0.02)

    def test_a_line_across_the_way_puts_the_centre_on_the_robot_side(self) -> None:
        from amode_drive.ros.convert import _centre

        # Deep in a right-hand corner: the outer line runs across ahead.
        line = [(0.25 + 0.03 * i, 0.12 - 0.06 * i) for i in range(6)]
        for label in ('left', 'right'):
            got = _centre(self._msg(**{label: line}))
            nearer = [
                math.hypot(*p) < math.hypot(*q) for p, q in zip(got, line, strict=True)
            ]
            self.assertTrue(all(nearer), label)
