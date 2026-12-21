"""Routes on the F-17 lane graph."""

import math
import unittest

from amode_map.export import to_dict
from amode_map.graph import RoadGraph
from amode_map.route import (
    NoRoute,
    change_now,
    crossings,
    plan,
    plan_via,
    position,
    waypoints,
)

STOPS = ('S1', 'S2', 'S3', 'S4', 'DEPOT')


class RouteTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.graph = RoadGraph(to_dict())

    def route(self, a: str, b: str, closed=frozenset()):
        return plan(self.graph, self.graph.access(a), self.graph.access(b), closed)

    def test_every_place_reaches_every_other(self) -> None:
        for a in STOPS:
            for b in STOPS:
                if a != b:
                    r = self.route(a, b)
                    self.assertGreater(r.length, 0.0, (a, b))
                    self.assertLess(r.length, 8.0, (a, b))

    def test_route_is_continuous_and_ends_at_the_place(self) -> None:
        r = self.route('S2', 'S3')
        gaps = [math.dist(p, q) for p, q in zip(r.points, r.points[1:], strict=False)]
        self.assertLess(max(gaps), 0.05)
        end = position(r, r.length)
        self.assertLess(math.dist(end[:2], self.graph.places['S3'][0]), 1e-6)

    def test_junction_turns_and_stop_lines_are_reported(self) -> None:
        r = self.route('S4', 'S3')  # Round the loop, then west road and left turn.
        kinds = [m.kind for m in r.maneuvers]
        self.assertIn('left', kinds)
        lines = crossings(r, self.graph)  # The east yield line, then the signal.
        self.assertEqual([line for _, line in lines], ['YL-E', 'SL-W'])
        left = next(m for m in r.maneuvers if m.kind == 'left')
        self.assertAlmostEqual(left.at_m, lines[1][0], delta=0.01)

    def test_closed_lane_is_avoided_by_changing_lane(self) -> None:
        closed = frozenset({'right_in_b'})
        r = plan(self.graph, ('right_in_a', 0.02), ('right_in_c', 0.33), closed)
        self.assertNotIn('right_in_b', [leg.lane for leg in r.legs])
        kinds = [m.kind for m in r.maneuvers]
        self.assertIn('change_left', kinds)
        self.assertIn('change_right', kinds)

    def test_closing_the_only_way_fails(self) -> None:
        with self.assertRaises(NoRoute):
            self.route('S1', 'S4', frozenset({'turn_w_to_left'}))

    def test_locate_respects_heading(self) -> None:
        # The middle of the west road: eastbound below, westbound above.
        lane, _, _ = self.graph.locate((0.8, 1.015), heading=math.pi)
        self.assertEqual(lane, 'w_wb_b')
        lane, _, _ = self.graph.locate((0.8, 0.82), heading=0.0)
        self.assertEqual(lane, 'w_eb')

    def test_held_start_changes_lane_later(self) -> None:
        start, goal = ('left_in_b', 0.1), ('left_out_d', 0.35)
        held = plan(self.graph, start, goal, change_at_start=False)
        self.assertEqual(held.maneuvers[0].kind, 'change_left')
        self.assertGreater(held.maneuvers[0].at_m, 0.2)  # In the next lanelet.

    def test_via_points_are_visited_in_order(self) -> None:
        stops = [('top_in_a', 0.05), ('x_n_w', 0.2), ('top_in_a', 0.3), ('e_eb', 0.2)]
        r = plan_via(self.graph, stops)
        kinds = [m.kind for m in r.maneuvers]
        self.assertLess(kinds.index('right'), kinds.index('left'))
        self.assertEqual([x for _, x in crossings(r, self.graph)], ['SL-N', 'YL-W'])
        gaps = [math.dist(p, q) for p, q in zip(r.points, r.points[1:], strict=False)]
        self.assertLess(max(gaps), 0.4)

    def test_change_now_starts_with_the_change(self) -> None:
        r = change_now(self.graph, ('top_out_b', 0.1), 'right', ('top_in_c', 0.1))
        self.assertEqual(r.maneuvers[0].kind, 'change_right')
        self.assertAlmostEqual(r.maneuvers[0].at_m, 0.0)
        with self.assertRaises(NoRoute):
            change_now(self.graph, ('top_out_b', 0.1), 'left', ('top_in_c', 0.1))

    def test_every_stop_reaches_every_other_stop(self) -> None:
        self.assertEqual(self.graph.cargo_lanes, frozenset())  # No cargo yard.
        stops = [*(f'S{n}' for n in range(1, 13)), 'DEPOT']
        for a in stops:
            for b in stops:
                if a != b:
                    r = plan(self.graph, self.graph.access(a), self.graph.access(b))
                    self.assertGreater(r.length, 0.0, f'{a}->{b}')

    def test_stop_order_changes_the_route_length(self) -> None:
        """Dispatch has real choices: the nearest stop is not the same for all."""

        def length(a: str, b: str) -> float:
            return plan(self.graph, self.graph.access(a), self.graph.access(b)).length

        self.assertLess(length('S5', 'S6'), length('S5', 'S2'))
        self.assertNotAlmostEqual(length('S1', 'S4'), length('S4', 'S1'), places=1)
        self.assertLess(length('S8', 'DEPOT'), 1.0)  # The depot gate is on the way.
        self.assertGreater(length('S1', 'DEPOT'), 5.0)  # Nearly a full loop.

    def test_waypoints_pin_the_route_down_with_few_stops(self) -> None:
        """Planning through the waypoints gives the same lanes as the route."""
        for a in self.graph.places:
            for b in self.graph.places:
                if a == b:
                    continue
                start = self.graph.access(a)
                r = plan(self.graph, start, self.graph.access(b))
                w = waypoints(self.graph, r)
                again = plan_via(self.graph, [start, *w])
                lanes = [leg.lane for leg in r.legs]
                self.assertEqual([leg.lane for leg in again.legs], lanes, (a, b))
                self.assertAlmostEqual(again.length, r.length, places=2, msg=(a, b))
                self.assertLess(len(w), len(lanes) + 1, (a, b))
                self.assertEqual(w[-1][0], r.legs[-1].lane)

    def test_waypoints_skip_lanes_with_one_way_on(self) -> None:
        r = self.route('S9', 'S2')
        w = waypoints(self.graph, r)
        chosen = {lane for lane, _ in w[:-1]}
        for before, leg in zip(r.legs, r.legs[1:], strict=False):
            if len(self.graph.lanes[before.lane].successors) == 1:
                self.assertNotIn(leg.lane, chosen - {r.legs[-1].lane})


if __name__ == '__main__':
    unittest.main()


class YardTest(unittest.TestCase):
    """The depot yard is a dead end with a turn on the spot: never a detour."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.graph = RoadGraph(to_dict())

    def test_depot_is_not_a_shortcut_when_a_loop_lane_is_closed(self) -> None:
        g = self.graph
        with self.assertRaises(NoRoute):
            plan(g, g.access('S9'), g.access('S2'), frozenset({'bottom_e'}))

    def test_depot_lanes_are_used_to_and_from_the_depot(self) -> None:
        g = self.graph
        into = plan(g, g.access('S8'), g.access('DEPOT'))
        out = plan(g, g.access('DEPOT'), g.access('S2'))
        self.assertIn('depot_in', [leg.lane for leg in into.legs])
        self.assertIn('depot_out', [leg.lane for leg in out.legs])
        self.assertTrue(
            g.depot_lanes >= {'depot_in', 'depot_aisle', 'depot_exit', 'depot_out'}
        )


class ConflictZoneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.graph = RoadGraph(to_dict())

    def test_junction_and_each_merge_are_zones_with_their_entries(self) -> None:
        zones = {z.key: z for z in self.graph.conflict_zones()}
        self.assertEqual(
            set(zones), {'junction', 'merge-YL-W', 'merge-YL-N', 'merge-YL-E'}
        )
        junction = zones['junction']
        self.assertEqual(junction.entries, {'w_eb', 'n_sb', 'e_wb'})
        self.assertTrue(all(lane.startswith('x_') for lane in junction.lanes))
        north = zones['merge-YL-N']
        self.assertEqual(north.entries, {'n_nb_b'})
        self.assertEqual(north.lanes, {'turn_n_to_top', 'top_in_c', 'top_in_b'})

    def test_a_vehicle_waiting_at_the_kerb_past_the_merge_does_not_block_it(
        self,
    ) -> None:
        north = next(z for z in self.graph.conflict_zones() if z.key == 'merge-YL-N')
        self.assertTrue(north.occupies('top_in_c', 0.05))
        self.assertFalse(north.occupies('top_in_c', 0.4))  # S11 is here.
        self.assertTrue(north.occupies('top_in_b', 0.4))  # Priority traffic coming.
        self.assertFalse(north.occupies('top_in_a', 0.1))
