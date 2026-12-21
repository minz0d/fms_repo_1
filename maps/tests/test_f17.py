"""F-17 lane graph, features and JSON export."""

import json
import unittest

from amode_map import export
from amode_map import f17_features as feat
from amode_map.f17 import build
from amode_map.graph import RoadGraph
from amode_map.validate import KNOWN_TIGHT, check, signal_distances, to_polyline


class F17MapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.reg = build()
        cls.report = check(cls.reg)

    def test_map_has_no_problems(self) -> None:
        self.assertEqual(self.report.problems, [])

    def test_known_issues_are_listed(self) -> None:
        for line in self.report.known:
            self.assertTrue(any(k in line for k in KNOWN_TIGHT), line)

    def test_lane_change_pairs_are_symmetric(self) -> None:
        for lane in self.reg.lanelets.values():
            if lane.right:
                self.assertEqual(self.reg.lanelets[lane.right].left, lane.id)
            if lane.left:
                self.assertEqual(self.reg.lanelets[lane.left].right, lane.id)

    def test_every_junction_movement_is_present(self) -> None:
        moves = {
            k: v.maneuver for k, v in self.reg.lanelets.items() if v.road == 'junction'
        }
        self.assertEqual(
            moves,
            {
                'x_w_e': 'straight',
                'x_w_n': 'left',
                'x_n_w': 'right',
                'x_n_e': 'left',
                'x_e_w': 'straight',
                'x_e_n': 'right',
            },
        )

    def test_stop_lines_cross_their_lanelets(self) -> None:
        for name, _, at, _, lanes, _ in feat.STOP_LINES:
            for lane in lanes:
                gap = to_polyline(at, self.reg.lanelets[lane].piece.points)
                self.assertLess(gap, 1.0, f'{name} vs {lane}')

    def test_places_sit_on_their_lanelets(self) -> None:
        for name, _, point, lane in feat.PLACES:
            if lane is None:
                continue
            gap = to_polyline(point, self.reg.lanelets[lane].piece.points)
            self.assertLess(gap, 1.0, name)

    def test_signal_heads_are_in_camera_range(self) -> None:
        for name, (at, before) in signal_distances().items():
            self.assertTrue(550 <= at <= 800 and 550 <= before <= 800, name)


class ExportTest(unittest.TestCase):
    def test_export_is_deterministic_json(self) -> None:
        first = export.dumps()
        self.assertEqual(first, export.dumps())
        data = json.loads(first)
        self.assertEqual(data['map_id'], 'amode-g3')
        ids = {lane['id'] for lane in data['lanelets']}
        for lane in data['lanelets']:
            self.assertTrue(set(lane['successors']) <= ids, lane['id'])

    def test_frame_puts_origin_at_lower_left(self) -> None:
        self.assertEqual(export.pt((0.0, 2225.0)), [0.0, 0.0])
        self.assertEqual(export.pt((2440.0, 0.0)), [2.44, 2.225])

    def test_stops_and_depot_are_exported(self) -> None:
        places = {p['id']: p for p in json.loads(export.dumps())['places']}
        stops = [f'S{n}' for n in range(1, 13)]
        bays = [f'D{n}' for n in range(1, 5)]
        stands = [f'W{n}' for n in range(1, 5)]
        self.assertEqual(sorted(places), sorted([*stops, *bays, *stands, 'DEPOT']))
        self.assertEqual(places['S1']['point'], [0.76, 1.015])
        self.assertEqual(places['S3']['name'], '지하철역')
        for stop in stops:  # Kerbside stops sit on a lane; names are unique.
            self.assertIsNotNone(places[stop]['lanelet'], stop)
        names = [places[k]['name'] for k in [*stops, 'DEPOT']]
        self.assertEqual(len(set(names)), len(names))
        kinds = {p['kind'] for p in places.values()}
        # No parking, no cargo; stands are where idle vehicles wait.
        self.assertEqual(kinds, {'stop', 'stand', 'depot', 'depot_bay'})
        self.assertEqual(places['DEPOT']['lanelet'], 'depot_aisle')

    def test_stands_are_on_outer_lanes_clear_of_stops_and_merges(self) -> None:
        graph = RoadGraph(json.loads(export.dumps()))
        stands = graph.places_of('stand')
        self.assertEqual(stands, ('W1', 'W2', 'W3', 'W4'))
        stop_lanes = {graph.places[s][1] for s in graph.places_of('stop')}
        zones = graph.conflict_zones()
        lanes = [graph.places[w][1] for w in stands]
        self.assertEqual(len(set(lanes)), len(lanes))  # One stand per lane.
        for stand, lane_id in zip(stands, lanes, strict=True):
            lane = graph.lanes[lane_id]
            self.assertIsNotNone(lane.right, stand)  # Traffic passes inside.
            self.assertNotIn(lane_id, stop_lanes, stand)
            self.assertNotIn(lane.right, stop_lanes, stand)
            _, s = graph.access(stand)
            for zone in zones:
                self.assertFalse(zone.occupies(lane_id, s), (stand, zone.key))
                self.assertNotIn(lane_id, zone.entries, (stand, zone.key))

    def test_depot_turns_are_the_only_known_tight_bends(self) -> None:
        known = json.loads(export.dumps())['known_issues']
        self.assertEqual(len(known), 2)
        self.assertTrue(all(k.startswith('depot_') for k in known))


if __name__ == '__main__':
    unittest.main()
