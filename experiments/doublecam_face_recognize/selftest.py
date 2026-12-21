"""Synthetic geometry, rejection, calibration and HTTP transport checks."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from stereo_lab import (
    PATTERN,
    ROOT,
    align_right_corners,
    corners,
    face_metrics,
    geometry,
)


def test_board_image():
    image = np.full(((PATTERN[1] + 1) * 100, (PATTERN[0] + 1) * 100, 3), 255, np.uint8)
    for y in range(PATTERN[1] + 1):
        for x in range(PATTERN[0] + 1):
            if (x + y) % 2 == 0:
                image[y * 100 : (y + 1) * 100, x * 100 : (x + 1) * 100] = 0
    return image


def calibration():
    k = np.array([[700.0, 0, 320], [0, 700, 240], [0, 0, 1]])
    t = np.array([[-120.0], [0], [0]])
    tx = np.array([[0, 0, 0], [0, 0, 120], [0, -120, 0.0]])
    return dict(
        K1=k,
        K2=k,
        D1=np.zeros(5),
        D2=np.zeros(5),
        R=np.eye(3),
        T=t,
        F=np.linalg.inv(k).T @ tx @ np.linalg.inv(k),
    )


def project(cal, xyz):
    left_pixels = cv2.projectPoints(
        xyz, np.zeros(3), np.zeros(3), cal['K1'], cal['D1']
    )[0].reshape(-1, 2)
    r = cv2.projectPoints(
        xyz, cv2.Rodrigues(cal['R'])[0], cal['T'], cal['K2'], cal['D2']
    )[0].reshape(-1, 2)
    return (left_pixels, r)


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.cal = calibration()
        self.xyz = np.array(
            [
                [0, 0, 660],
                [-35, -25, 700],
                [35, -25, 700],
                [-25, 25, 700],
                [25, 25, 700],
                [-70, 0, 700],
                [70, 0, 700],
                [0, -65, 700],
                [0, 70, 700],
            ],
            np.float64,
        )

    def test_real_depth_rotates_without_changing_nose_or_width(self):
        for yaw in (-20, 0, 20):
            r = cv2.Rodrigues(np.array([0, np.radians(yaw), 0.0]))[0]
            xyz = (self.xyz - np.array([0, 0, 700])) @ r.T + [0, 0, 700]
            left, right = project(self.cal, xyz)
            measured, reproj, epi = geometry(self.cal, left, right)
            np.testing.assert_allclose(measured, xyz, atol=1e-07)
            metrics = face_metrics(self.cal, left, right)
            self.assertAlmostEqual(metrics['nose_protrusion_mm'], 40, places=6)
            self.assertAlmostEqual(metrics['face_width_mm'], 140, places=6)
            self.assertLess(reproj, 1e-07)
            self.assertLess(epi, 1e-07)

    def test_tilted_flat_photo_remains_planar(self):
        self.xyz[0, 2] = 700
        r = cv2.Rodrigues(np.array([0.1, 0.3, -0.05]))[0]
        xyz = (self.xyz - [0, 0, 700]) @ r.T + [30, 15, 900]
        metrics = face_metrics(self.cal, *project(self.cal, xyz))
        self.assertAlmostEqual(metrics['nose_protrusion_mm'], 0, places=6)
        self.assertAlmostEqual(metrics['nonplanarity_rms_mm'], 0, places=6)

    def test_vertical_mismatch_is_visible(self):
        left, right = project(self.cal, self.xyz)
        right[0, 1] += 20
        _, reproj, epi = geometry(self.cal, left, right)
        self.assertGreater(reproj, 2.5)
        self.assertGreater(epi, 3)

    def test_swapped_views_rejected(self):
        left, right = project(self.cal, self.xyz)
        with self.assertRaises(ValueError):
            geometry(self.cal, right, left)

    def test_reversed_corner_order_is_corrected(self):
        left, right = project(self.cal, self.xyz)
        aligned, flipped, _, _ = align_right_corners(self.cal['F'], left, right[::-1])
        self.assertTrue(flipped)
        np.testing.assert_allclose(aligned, right)

    def test_correct_corner_order_is_preserved(self):
        left, right = project(self.cal, self.xyz)
        aligned, flipped, _, _ = align_right_corners(self.cal['F'], left, right)
        self.assertFalse(flipped)
        np.testing.assert_allclose(aligned, right)

    def test_printed_board_is_detectable(self):
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(
                [sys.executable, str(ROOT / 'stereo_lab.py'), 'board', '--output', tmp],
                check=True,
                capture_output=True,
            )
            image = cv2.imread(str(Path(tmp) / 'chessboard.png'))
        image = cv2.copyMakeBorder(
            image, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=(255, 255, 255)
        )
        points = corners(image)
        self.assertIsNotNone(points)
        self.assertEqual(len(points), PATTERN[0] * PATTERN[1])

    def test_cli_and_summary(self):
        subprocess.run(
            [sys.executable, str(ROOT / 'stereo_lab.py'), '--help'],
            check=True,
            capture_output=True,
        )
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(
                [
                    sys.executable,
                    str(ROOT / 'stereo_lab.py'),
                    'summarize',
                    '--data',
                    tmp,
                ],
                check=True,
                capture_output=True,
            )
            self.assertEqual(
                json.loads((Path(tmp) / 'summary.json').read_text())['decision'],
                'NO_LIVENESS_THRESHOLD_VALIDATED',
            )


if __name__ == '__main__':
    unittest.main(verbosity=2)
