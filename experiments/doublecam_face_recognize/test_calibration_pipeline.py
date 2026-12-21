"""End-to-end synthetic camera calibration; no human recognition evaluation."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from selftest import calibration, project, test_board_image
from stereo_lab import PATTERN, ROOT


class CalibrationPipelineTests(unittest.TestCase):
    def setUp(self):
        self.cal = calibration()

    def test_calibration_pipeline_on_rendered_stereo_board(self):
        # Exercise the actual board detector, per-camera fit, stereo fit and held-out checks.
        rng = np.random.default_rng(7)
        board_image = test_board_image()
        height, width = board_image.shape[:2]
        source = np.float32(
            [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]]
        )
        # Current physical board has rectangular 30 x 29 mm cells.
        square_x, square_y = 30, 29
        outer = np.float64(
            [
                [-square_x, -square_y, 0],
                [PATTERN[0] * square_x, -square_y, 0],
                [PATTERN[0] * square_x, PATTERN[1] * square_y, 0],
                [-square_x, PATTERN[1] * square_y, 0],
            ]
        )
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for i in range(30):
                rvec = rng.uniform([-0.45, -0.45, -0.15], [0.45, 0.45, 0.15])
                rotation = cv2.Rodrigues(rvec)[0]
                shift = rng.uniform([-140, -110, 650], [-60, -30, 950])
                xyz = outer @ rotation.T + shift
                ls, rs = project(self.cal, xyz)
                names = []
                for side, destination in [('left', ls), ('right', rs)]:
                    transform = cv2.getPerspectiveTransform(
                        source, destination.astype(np.float32)
                    )
                    image = cv2.warpPerspective(
                        board_image, transform, (640, 480), borderValue=(255, 255, 255)
                    )
                    name = f'pair_{i:03d}_{side}.png'
                    cv2.imwrite(str(folder / name), image)
                    names.append(name)
                (folder / f'pair_{i:03d}.json').write_text(
                    json.dumps(dict(left=names[0], right=names[1]))
                )
            completed = subprocess.run(
                [
                    sys.executable,
                    str(ROOT / 'stereo_lab.py'),
                    'calibrate',
                    '--data',
                    tmp,
                    '--square-x-mm',
                    str(square_x),
                    '--square-y-mm',
                    str(square_y),
                    '--output',
                    str(folder / 'calibration.npz'),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(
                completed.returncode, 0, completed.stdout + completed.stderr
            )
            report = json.loads((folder / 'calibration.json').read_text())
            self.assertTrue(report['accepted'])
            self.assertLess(abs(report['baseline_mm'] - 120), 3)
