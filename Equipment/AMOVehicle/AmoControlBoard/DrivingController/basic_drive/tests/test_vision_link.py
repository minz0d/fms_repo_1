"""Link to the AI Interface PC: AMO2 frames out, vision results in."""

import json
import sys
import unittest
from pathlib import Path

from amode_drive.vision_link import (
    AMO2,
    DATAGRAM,
    SignalFilter,
    amo2_datagrams,
    nearest_light,
    nearest_sign,
    read_result,
)

AI = Path(__file__).resolve().parents[6] / 'experiments' / 'ai_interface' / 'udp'
JPEG = b'\xff\xd8\xff' + bytes(range(256)) * 20 + b'\xff\xd9'


def light(state, box, kind='vehicle_signal'):
    return {'type': kind, 'state': state, 'box': box, 'box_confidence': 0.9}


class Amo2Test(unittest.TestCase):
    def test_frames_split_under_the_datagram_size(self):
        parts = amo2_datagrams(JPEG, 'pinky_1', 123_456_789, b'abcdefgh')
        self.assertTrue(all(len(p) <= DATAGRAM for p in parts))
        self.assertEqual(b''.join(p[AMO2.size :] for p in parts), JPEG)
        magic, frame_id, vision, index, count, size, robot = AMO2.unpack_from(parts[-1])
        self.assertEqual(
            (magic, vision, index, count), (b'AMO2', 0, len(parts) - 1, len(parts))
        )
        self.assertEqual(int.from_bytes(frame_id[8:], 'big'), 123_456_789)
        self.assertEqual(robot.rstrip(b'\0'), b'pinky_1')

    def test_bad_robot_names_are_refused(self):
        with self.assertRaises(ValueError):
            amo2_datagrams(JPEG, 'pinky 1', 1)

    @unittest.skipUnless(AI.is_dir(), 'AI Interface code not in this checkout')
    def test_the_ai_interface_parser_accepts_them(self):
        sys.path.insert(0, str(AI))
        try:
            from common.protocol import parse_datagram
        finally:
            sys.path.remove(str(AI))
        chunks = [parse_datagram(p) for p in amo2_datagrams(JPEG, 'pinky_1', 42)]
        self.assertEqual(b''.join(c.payload for c in chunks), JPEG)
        self.assertEqual({(c.robot_id, c.sequence) for c in chunks}, {('pinky_1', 42)})


class ResultTest(unittest.TestCase):
    def test_nearest_vehicle_light_wins(self):
        lights = [
            light('green', [0, 0, 10, 10]),
            light('red', [0, 0, 40, 40]),
            light('green', [0, 0, 90, 90], 'pedestrian_signal'),
            light('unknown', [0, 0, 99, 99]),
        ]
        self.assertEqual(nearest_light({'traffic_lights': lights}), 'RED')
        self.assertIsNone(
            nearest_light({'traffic_lights': [light('off', [0, 0, 5, 5])]})
        )
        self.assertIsNone(nearest_light({}))

    def test_known_speed_signs_only(self):
        signs = [
            {'limit_kmh': 30, 'box': [0, 0, 20, 20]},
            {'limit_kmh': 70, 'box': [0, 0, 80, 80]},
        ]
        self.assertEqual(nearest_sign({'speed_signs': signs}), 30)
        self.assertIsNone(nearest_sign({'speed_signs': []}))

    def test_documents_are_checked(self):
        with self.assertRaises(ValueError):
            read_result(b'{"schema": "other"}')
        with self.assertRaises(ValueError):
            read_result(b'not json')

    @unittest.skipUnless(AI.is_dir(), 'AI Interface code not in this checkout')
    def test_the_ai_interface_output_is_read(self):
        sys.path.insert(0, str(AI))
        try:
            from common.drive_results import encode_result
        finally:
            sys.path.remove(str(AI))
        report = {'results': {
            '1': {'ok': False, 'error': 'vision_request_failed'},
            '2': {'ok': True, 'traffic_lights': [light('yellow', [1, 2, 30, 60])]},
            '3': {'ok': True, 'speed_signs': [{'limit_kmh': 50, 'box': [0, 0, 9, 9]}]},
        }}  # fmt: skip
        frame_id = b'abcdefgh' + (77).to_bytes(8, 'big')
        doc = read_result(encode_result(frame_id, 'pinky_1', 77, report))
        self.assertEqual(nearest_light(doc['results']), 'YELLOW')
        self.assertEqual(nearest_sign(doc['results']), 50)
        self.assertIn('lane', json.loads(json.dumps(doc['errors'])))


class SignalFilterTest(unittest.TestCase):
    def test_red_at_once_green_after_two(self):
        f = SignalFilter(confirm=2, hold_s=1.0)
        f.update('RED', 0.0)
        self.assertEqual(f.current(0.0), 'RED')
        f.update('GREEN', 0.2)
        self.assertEqual(f.current(0.2), 'RED')  # One green frame is not enough.
        f.update('GREEN', 0.4)
        self.assertEqual(f.current(0.4), 'GREEN')
        f.update('YELLOW', 0.6)
        self.assertEqual(f.current(0.6), 'YELLOW')

    def test_a_flicker_does_not_count(self):
        f = SignalFilter(confirm=2)
        for t, seen in enumerate(['RED', 'GREEN', None, 'GREEN', 'RED']):
            f.update(seen, t * 0.1)
        self.assertEqual(f.current(0.5), 'RED')

    def test_nothing_after_the_hold_time(self):
        f = SignalFilter(hold_s=1.0)
        f.update('RED', 0.0)
        f.update(None, 0.5)
        self.assertEqual(f.current(0.9), 'RED')
        self.assertIsNone(f.current(1.2))


if __name__ == '__main__':
    unittest.main()
