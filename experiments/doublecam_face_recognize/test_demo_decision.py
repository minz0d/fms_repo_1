import math
import unittest

from demo_decision import DemoDecision


def surface(yaw):
    a = math.radians(yaw)
    return {
        'normal_outward': [math.sin(a), 0, -math.cos(a)],
        'normal_uncertainty_ratio': 0.1,
    }


class DecisionTests(unittest.TestCase):
    def sequence(self, engine, scores):
        now = 100
        for yaw in [0] * 6 + [12] * 3 + [0] * 3 + [-12] * 3 + [0] * 3:
            result = engine.update(
                scores, 'NONPLANAR_SURFACE_EVIDENCE', surface(yaw), now
            )
            now += 0.1
        return result, now

    def test_owner_photo_can_match_identity_but_cannot_pass_liveness(self):
        engine = DemoDecision(first_direction=1)
        for i in range(20):
            result = engine.update(
                {'A': 0.9, 'B': 0.9}, 'FLAT_SURFACE_SUSPECT', surface(0), 100 + i * 0.1
            )
        self.assertEqual(result['identity_verdict'], 'PASS')
        self.assertEqual(result['liveness_verdict'], 'REJECT')
        self.assertEqual(result['combined_verdict'], 'REJECT')

    def test_static_nonplanar_face_does_not_skip_turn_challenge(self):
        engine = DemoDecision(first_direction=1)
        for i in range(50):
            result = engine.update(
                {'A': 0.9, 'B': 0.9},
                'NONPLANAR_SURFACE_EVIDENCE',
                surface(0),
                100 + i * 0.1,
            )
        self.assertEqual(result['liveness_verdict'], 'REJECT')

    def test_bilateral_challenge_and_identity_can_pass_experimental_rule(self):
        result, _ = self.sequence(DemoDecision(first_direction=1), {'A': 0.9, 'B': 0.9})
        self.assertEqual(result['combined_verdict'], 'PASS')
        self.assertTrue(result['experimental_only'])

    def test_liveness_does_not_override_wrong_identity(self):
        result, _ = self.sequence(DemoDecision(first_direction=1), {'A': 0.1, 'B': 0.9})
        self.assertEqual(result['identity_verdict'], 'REJECT')
        self.assertEqual(result['combined_verdict'], 'REJECT')

    def test_flat_frame_immediately_revokes_previous_liveness_pass(self):
        engine = DemoDecision(first_direction=1)
        self.sequence(engine, {'A': 0.9, 'B': 0.9})
        result = engine.update(
            {'A': 0.9, 'B': 0.9}, 'FLAT_SURFACE_SUSPECT', surface(0), 105
        )
        self.assertEqual(result['liveness_verdict'], 'REJECT')

    def test_responsive_profile_accepts_smaller_shorter_movements(self):
        fast = DemoDecision(first_direction=1, sensitivity='responsive')
        standard = DemoDecision(first_direction=1, sensitivity='standard')
        for i, yaw in enumerate([0] * 3 + [7.5] * 2 + [0] * 2 + [-7.5] * 2 + [0] * 2):
            f = fast.update(
                {'A': 0.9, 'B': 0.9},
                'NONPLANAR_SURFACE_EVIDENCE',
                surface(yaw),
                100 + i * 0.1,
            )
            s = standard.update(
                {'A': 0.9, 'B': 0.9},
                'NONPLANAR_SURFACE_EVIDENCE',
                surface(yaw),
                100 + i * 0.1,
            )
        self.assertEqual(f['combined_verdict'], 'PASS')
        self.assertEqual(s['liveness_verdict'], 'REJECT')

    def test_responsive_profile_still_rejects_owner_photo(self):
        fast = DemoDecision(first_direction=1, sensitivity='responsive')
        for i in range(20):
            result = fast.update(
                {'A': 0.9, 'B': 0.9}, 'FLAT_SURFACE_SUSPECT', surface(i), 100 + i * 0.1
            )
        self.assertEqual(result['identity_verdict'], 'PASS')
        self.assertEqual(result['liveness_verdict'], 'REJECT')

    def test_either_single_direction_is_enough_without_opposite_turn(self):
        for direction in (-1, 1):
            engine = DemoDecision(
                first_direction=1, sensitivity='responsive', turn_mode='either'
            )
            for i, yaw in enumerate([0] * 3 + [direction * 7.5] * 2):
                result = engine.update(
                    {'A': 0.9, 'B': 0.9},
                    'NONPLANAR_SURFACE_EVIDENCE',
                    surface(yaw),
                    100 + i * 0.1,
                )
            self.assertEqual(result['combined_verdict'], 'PASS')

    def test_either_mode_still_requires_movement_and_rejects_flat_photo(self):
        engine = DemoDecision(sensitivity='responsive', turn_mode='either')
        for i in range(10):
            result = engine.update(
                {'A': 0.9, 'B': 0.9},
                'NONPLANAR_SURFACE_EVIDENCE',
                surface(0),
                100 + i * 0.1,
            )
        self.assertEqual(result['liveness_verdict'], 'REJECT')
        for i in range(10):
            result = engine.update(
                {'A': 0.9, 'B': 0.9},
                'FLAT_SURFACE_SUSPECT',
                surface(i * 5),
                102 + i * 0.1,
            )
        self.assertEqual(result['liveness_verdict'], 'REJECT')


if __name__ == '__main__':
    unittest.main(verbosity=2)
