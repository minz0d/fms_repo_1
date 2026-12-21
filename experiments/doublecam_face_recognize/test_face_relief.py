"""Independent geometric expectations for dense facial delta-h measurements."""

import unittest

import cv2
import numpy as np

from face_relief import GROUPS, geometry_evidence, summarize_surface, triangulate_dense
from face_shape_app import choose_face
from stereo_lab import ROOT


class FaceSelectionTests(unittest.TestCase):
    def test_registered_identity_is_preferred_to_larger_background_face(self):
        frame = np.zeros((120, 220, 3), np.uint8)
        frame[:, 120:] = 200
        large = np.array([[10.0, 10.0], [100.0, 100.0]])
        small = np.array([[145.0, 30.0], [195.0, 80.0]])
        template = np.zeros(128)
        template[0] = 1

        class Model:
            def extract(self, crop):
                vector = np.zeros(128)
                vector[0 if crop.mean() > 100 else 1] = 1
                return vector, None, 'FACE_READY'

        points, score, _, count = choose_face(
            frame, [large, small], Model(), template, 0.5
        )
        np.testing.assert_array_equal(points, small)
        self.assertEqual(score, 1)
        self.assertEqual(count, 2)


class GeometryEvidenceTests(unittest.TestCase):
    def screenshot_photo(self):
        return {
            'status': 'HEIGHTS_AVAILABLE',
            'delta_h_mm': {
                'tip_minus_brow_L': -1.88,
                'tip_minus_brow_R': None,
                'tip_minus_cheek_L': -2.37,
                'tip_minus_cheek_R': -1.99,
                'tip_minus_chin_tip': 0.48,
            },
            'surface_nonplanarity_rms_mm': 1.44,
            'surface_relief_p05_p95_mm': 4.02,
        }

    def test_user_screen_photo_has_flat_surface_evidence(self):
        self.assertEqual(
            geometry_evidence(self.screenshot_photo()), 'FLAT_SURFACE_SUSPECT'
        )

    def test_identity_and_operator_label_do_not_drive_shape_hint(self):
        photo = self.screenshot_photo()
        for label in ('real', 'photo', 'replay', 'unlabelled'):
            photo.update(label=label, identity_match=True)
            self.assertEqual(geometry_evidence(photo), 'FLAT_SURFACE_SUSPECT')

    def test_nonplanar_shape_does_not_return_live_pass(self):
        surface = self.screenshot_photo()
        surface['delta_h_mm'] = {k: 30 for k in surface['delta_h_mm']}
        surface.update(surface_nonplanarity_rms_mm=14, surface_relief_p05_p95_mm=40)
        self.assertEqual(geometry_evidence(surface), 'NONPLANAR_SURFACE_EVIDENCE')

    def test_missing_measurements_are_not_a_spoof_or_live_verdict(self):
        self.assertEqual(geometry_evidence(None), 'NO_RELIABLE_EVIDENCE')


class ReliefTests(unittest.TestCase):
    def setUp(self):
        v = np.array(
            [
                [float(x) for x in line.split()[1:4]]
                for line in (ROOT / 'models/canonical_face_model.obj')
                .read_text()
                .splitlines()
                if line.startswith('v ')
            ]
        )
        # Only XY topology from the canonical file; all depths explicitly controlled.
        self.flat = np.c_[v[:, 0] * 10, -v[:, 1] * 10, np.full(len(v), 800.0)]
        k = np.array([[700.0, 0, 320], [0, 700, 240], [0, 0, 1]])
        t = np.array([[-120.0], [0], [0]])
        tx = np.array([[0.0, 0, 0], [0, 0, 120], [0, -120, 0]])
        self.cal = dict(
            K1=k,
            K2=k,
            D1=np.zeros(5),
            D2=np.zeros(5),
            R=np.eye(3),
            T=t,
            F=np.linalg.inv(k).T @ tx @ np.linalg.inv(k),
        )

    def project(self, xyz):
        left = cv2.projectPoints(
            xyz, np.zeros(3), np.zeros(3), self.cal['K1'], self.cal['D1']
        )[0].reshape(-1, 2)
        right = cv2.projectPoints(
            xyz, np.zeros(3), self.cal['T'], self.cal['K2'], self.cal['D2']
        )[0].reshape(-1, 2)
        return left, right

    def test_flat_photo_tilt_has_zero_relative_height(self):
        rotation = cv2.Rodrigues(np.array([0.15, 0.25, 0.1]))[0]
        xyz = (self.flat - [0, 0, 800]) @ rotation.T + [0, 0, 800]
        points, valid, _, _ = triangulate_dense(
            self.cal, *self.project(xyz), (640, 480)
        )
        surface = summarize_surface(points, valid, [-60, 0, 0])
        self.assertEqual(surface['status'], 'HEIGHTS_AVAILABLE')
        for value in surface['delta_h_mm'].values():
            if value is not None:
                self.assertAlmostEqual(value, 0, places=6)
        self.assertLess(surface['surface_nonplanarity_rms_mm'], 1e-6)

    def test_40mm_nose_protrusion_and_rotation_invariance(self):
        xyz = self.flat.copy()
        xyz[1, 2] = 760
        for angle in [-20, 0, 20]:
            rotation = cv2.Rodrigues(np.array([0.1, np.radians(angle), 0.05]))[0]
            moved = (xyz - [0, 0, 800]) @ rotation.T + [10, 5, 800]
            points, valid, _, _ = triangulate_dense(
                self.cal, *self.project(moved), (640, 480)
            )
            surface = summarize_surface(points, valid, [-60, 0, 0])
            for name in [
                'brow_L',
                'brow_R',
                'cheek_L',
                'cheek_R',
                'jaw_L',
                'jaw_R',
                'chin_tip',
            ]:
                self.assertAlmostEqual(
                    surface['delta_h_mm']['tip_minus_' + name], 40, places=6
                )

    def test_bad_correspondence_removes_only_that_point(self):
        left, right = self.project(self.flat)
        right[1, 1] += 30
        xyz, valid, _, _ = triangulate_dense(self.cal, left, right, (640, 480))
        self.assertFalse(valid[1])
        self.assertTrue(valid[105])
        self.assertTrue(valid[334])
        surface = summarize_surface(xyz, valid, [-60, 0, 0])
        self.assertEqual(surface['status'], 'NOSE_TIP_UNRELIABLE')
        self.assertTrue(all(v is None for v in surface['delta_h_mm'].values()))

    def test_missing_one_brow_does_not_fabricate_its_height(self):
        xyz = self.flat.copy()
        xyz[1, 2] = 760
        valid = np.ones(len(xyz), bool)
        valid[GROUPS['brow_L']] = False
        surface = summarize_surface(xyz, valid, [-60, 0, 0])
        self.assertIsNone(surface['delta_h_mm']['tip_minus_brow_L'])
        self.assertAlmostEqual(surface['delta_h_mm']['tip_minus_brow_R'], 40)
        self.assertIsNone(surface['delta_h_mm']['tip_minus_brow_mean'])

    def test_negative_delta_is_not_clamped_to_human_expectation(self):
        xyz = self.flat.copy()
        xyz[1, 2] = 810
        surface = summarize_surface(xyz, np.ones(len(xyz), bool), [-60, 0, 0])
        self.assertAlmostEqual(surface['delta_h_mm']['tip_minus_chin_tip'], -10)


if __name__ == '__main__':
    unittest.main(verbosity=2)
