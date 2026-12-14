"""Signals, stop lines, mission commands and the driving plan on F-17."""

import json
import unittest

from amode_drive import commands
from amode_drive.mission import Mission
from amode_drive.plan import DriveMap, DrivePlan
from amode_drive.scenarios import SCENARIOS
from amode_drive.signals import GREEN, RED, YELLOW, GateRule, parse, phase_at
from amode_map.export import to_dict


class SignalTest(unittest.TestCase):
    phases = {'TL-N': ('NORTH_GREEN', 'NORTH_YELLOW'), 'TL-W': ('EAST_GREEN', 'X')}

    def test_parse_formats(self) -> None:
        self.assertEqual(parse('{"heads": {"TL-N": "green"}}', self.phases),
                         {'TL-N': GREEN})  # fmt: skip
        both = parse('{"phase": "NORTH_YELLOW"}', self.phases)
        self.assertEqual(both, {'TL-N': YELLOW, 'TL-W': RED})
        latest = json.dumps([{'state': {'phase': 'EAST_GREEN'}}])
        self.assertEqual(parse(latest, self.phases)['TL-W'], GREEN)
        self.assertEqual(parse('nonsense', self.phases), {})
        self.assertEqual(phase_at(0.0), 'NORTH_GREEN')
        self.assertEqual(phase_at(13.0), 'NORTH_YELLOW')

    def test_gate_rule(self) -> None:
        rule = GateRule('signal')
        self.assertFalse(rule.go(1.0, RED, 0.3, False, 0.1, 0.25, 0.0))
        self.assertTrue(rule.go(1.0, GREEN, 0.3, False, 0.1, 0.25, 0.0))
        self.assertFalse(rule.go(1.0, YELLOW, 0.3, False, 0.1, 0.25, 0.0))
        self.assertTrue(rule.go(1.0, YELLOW, 0.005, False, 0.1, 0.25, 0.0))
        self.assertTrue(rule.go(1.0, RED, 0.005, False, 0.0, 0.25, 0.0))  # Kept.
        stop = GateRule('stop_and_go', wait_s=1.0)
        self.assertFalse(stop.go(2.0, RED, 0.01, False, 0.0, 0.25, 5.0))
        self.assertTrue(stop.go(2.0, RED, 0.01, False, 0.0, 0.25, 6.1))


class CommandTest(unittest.TestCase):
    def test_commands(self) -> None:
        lanes = frozenset({'a', 'b'})
        c = commands.parse('{"cmd": "start", "scenario": "F3"}', lanes)
        self.assertEqual(c.stops, SCENARIOS['F3'].stops)
        c = commands.parse('{"cmd": "start", "stops": [["a", 0.1], ["b", 1]]}', lanes)
        self.assertEqual(c.stops, (('a', 0.1), ('b', 1.0)))
        self.assertEqual(commands.parse('{"cmd": "stop"}').cmd, 'stop')
        for bad in ('{', '{"cmd": "fly"}', '{"cmd": "start", "stops": [["z", 1]]}',
                    '{"cmd": "close", "lanes": ["z"]}'):  # fmt: skip
            with self.assertRaises(ValueError):
                commands.parse(bad, lanes)


class PlanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.dmap = DriveMap(to_dict())

    def plan(self, key: str) -> DrivePlan:
        return Mission(self.dmap, list(SCENARIOS[key].stops)).plan

    def test_every_scenario_plans(self) -> None:
        for key, sc in SCENARIOS.items():
            if sc.road:
                continue  # Tape roads have their own maps (TestRoadTest).
            p = self.plan(key)
            gaps = [b - a for a, b in zip(p.path.cum, p.path.cum[1:], strict=False)]
            self.assertLess(max(gaps), 0.03, key)

    def test_stop_lines_turns_and_zones(self) -> None:
        f2 = self.plan('F2')
        self.assertEqual([g.line for g in f2.gates], ['SL-N', 'YL-W', 'SL-N'])
        # The yield line has no signal head: it is always stop, look, go.
        self.assertEqual([g.signal for g in f2.gates], ['TL-N', None, 'TL-N'])
        self.assertTrue(f2.map_only(f2.gates[0].at + 0.05))
        f3 = self.plan('F3')
        self.assertEqual([g.signal for g in f3.gates], ['TL-W'])
        limits = {round(f3.zone_limit(d / 10), 2) for d in range(30)}
        self.assertEqual(limits, {0.06, 0.1})

    def test_lane_change_is_smooth_and_map_guided(self) -> None:
        f4 = self.plan('F4')
        self.assertEqual([c.side for c in f4.changes], ['left', 'right'])
        for c in f4.changes:
            self.assertTrue(f4.map_only((c.start + c.end) / 2))
            # Radius 0.13 m or more; a change right after a corner adds its bend.
            self.assertLess(f4.path.curvature(c.start, c.end), 7.7)


class TestRoadTest(unittest.TestCase):
    def test_every_tape_road_plans_its_runs(self) -> None:
        from amode_drive.testroads import BUILD, prepare, tape

        for key in BUILD:
            self.assertTrue(tape(key), key)
        runs = [sc for sc in SCENARIOS.values() if sc.road]
        self.assertEqual({sc.function for sc in runs}, {1, 2, 3, 4, 5})
        for sc in runs:
            dmap, stops, _ = prepare(sc)
            self.assertGreater(Mission(dmap, stops, sc.key).plan.length, 0.3, sc.key)

    def test_stopped_at_a_red_line_stays_stopped(self) -> None:
        rule = GateRule('signal')
        for room in (0.03, 0.01, 0.0):  # Bumper creeping up to the line.
            self.assertFalse(rule.go(3.0, RED, room, False, 0.0, 0.25, 0.0))
            self.assertFalse(rule.go(3.0, YELLOW, room, False, 0.01, 0.25, 0.0))


class LaneKeepTest(unittest.TestCase):
    def test_standing_still_does_not_use_up_the_distance(self) -> None:
        import random

        from amode_drive.brain import Sense
        from amode_drive.lanekeep import LaneKeeper

        keeper, rng = LaneKeeper(1.5), random.Random(1)
        keeper.start((), (0.0, 0.0, 0.0))
        lane = [(0.2 + 0.02 * i, 0.0) for i in range(12)]
        for i in range(2000):  # 100 s waiting, odometry drifting 2 cm/s.
            pose = (0.02 * i * 0.05 + rng.gauss(0, 0.002), rng.gauss(0, 0.002), 0.0)
            keeper.v = 0.0  # The guard is disarmed: nothing moves it.
            out = keeper.step(Sense(i * 0.05, pose, lane, i * 0.05))
        self.assertEqual(out.state, 'cruise')
        self.assertLess(keeper.travelled, 0.01)

    def test_after_a_lost_lane_it_waits_for_a_steady_one(self) -> None:
        from amode_drive.brain import Sense
        from amode_drive.lanekeep import LaneKeeper

        keeper = LaneKeeper(3.0)
        keeper.start((), (0.0, 0.0, 0.0))

        def lane(y):
            return [(0.2 + 0.02 * i, y) for i in range(12)]

        t, x = 0.0, 0.0
        for _ in range(40):  # Driving, lane seen.
            t, x = t + 0.05, x + 0.004
            out = keeper.step(Sense(t, (x, 0.0, 0.0), lane(0.0), t))
        for _ in range(40):  # Lane lost: bridged a little, then stopped.
            t, x = t + 0.05, x + 0.004 * (out.v > 0)
            out = keeper.step(Sense(t, (x, 0.0, 0.0), None, -1.0))
        self.assertEqual(out.state, 'no_lane')
        for i in range(10):  # Line pairs jumping 10 cm: keep standing.
            t += 0.07
            out = keeper.step(Sense(t, (x, 0.0, 0.0), lane(0.1 * (i % 2)), t))
            self.assertEqual(out.v, 0.0)
        for _ in range(5):  # A steady lane: drive on.
            t += 0.07
            out = keeper.step(Sense(t, (x, 0.0, 0.0), lane(0.0), t))
        self.assertGreater(out.v, 0.0)
