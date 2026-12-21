"""Exercise the extracted measured-stereo UI and local DB without real cameras."""

import argparse
import collections
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from demo_decision import DemoDecision
from face_database import FaceDatabase
from selftest import calibration, project
from shape_acquire import shape_acquire
from shape_evaluate import shape_evaluate
from shape_render import shape_render
from shape_state import ShapeState


class PipelineTests(unittest.TestCase):
    def test_flat_pair_remains_rejected_after_ui_module_extraction(self):
        vertices = np.array(
            [
                [float(x) for x in line.split()[1:4]]
                for line in (Path(__file__).parent / 'models/canonical_face_model.obj')
                .read_text()
                .splitlines()
                if line.startswith('v ')
            ]
        )
        xyz = np.c_[
            vertices[:, 0] * 10, -vertices[:, 1] * 10, np.full(len(vertices), 800.0)
        ]
        cal = calibration()
        cal['image_size'] = np.array([640, 480])
        left, right = project(cal, xyz)
        image = np.zeros((480, 640, 3), np.uint8)
        vector = np.zeros(128)
        vector[0] = 1

        class Camera:
            def latest(self):
                return time.monotonic_ns(), 1, image

            def nearest(self, stamp):
                return stamp, 1, image

        class Remote:
            uncertainty = 1_000_000
            sequence = 0

            def frame(self):
                self.sequence += 1
                return time.monotonic_ns(), self.sequence, image

        class Detector:
            turn = 0

            def detect_faces(self, frame):
                self.turn += 1
                return [left if self.turn % 2 else right]

        class Identity:
            def extract(self, frame):
                return vector, None, 'FACE_READY'

        state = ShapeState(
            args=argparse.Namespace(identity_threshold=0.5, user_id='synthetic'),
            cal=cal,
            camera=Camera(),
            remote=Remote(),
            detector=Detector(),
            identity=Identity(),
            template=vector,
            midpoint=np.array([-60.0, 0, 0]),
            identity_scores={'A': None, 'B': None},
            identity_quality={'A': 'WAITING', 'B': 'WAITING'},
            evidence_frames=3,
            evidence_history=collections.deque(maxlen=3),
            decision_engine=DemoDecision(sensitivity='responsive', turn_mode='either'),
        )
        for _ in range(3):
            self.assertIsNone(shape_acquire(state))
            shape_evaluate(state)
        self.assertEqual(state.surface['status'], 'HEIGHTS_AVAILABLE')
        self.assertEqual(state.evidence, 'FLAT_SURFACE_SUSPECT')
        self.assertEqual(state.decision['combined_verdict'], 'REJECT')
        self.assertAlmostEqual(
            state.surface['delta_h_mm']['tip_minus_chin_tip'], 0, places=6
        )
        state.display_name = 'Synthetic test'
        state.label = 'unlabelled'
        state.logging_enabled = True
        with patch('shape_render.cv2.imshow') as show:
            shape_render(state)
            self.assertEqual(show.call_args.args[1].shape, (1125, 1280, 3))

    def test_local_profile_round_trip_does_not_grant_operational_liveness(self):
        with tempfile.TemporaryDirectory() as tmp:
            db = FaceDatabase(Path(tmp) / 'profiles/users.sqlite3')
            vector = np.zeros(128)
            vector[0] = 1
            db.enroll('synthetic', 'Test User', [vector] * 5, 'test-model')
            self.assertEqual(db.display_name('synthetic', 'fallback'), 'Test User')
            np.testing.assert_array_equal(
                db.template('synthetic', 'test-model'), vector
            )
            with self.assertRaises(ValueError):
                db.template('synthetic', 'another-model')
            session = db.new_session('synthetic', 0.9)
            row = db.connection.execute(
                'SELECT scope,liveness_verified FROM demo_sessions WHERE session_id=?',
                (session,),
            ).fetchone()
            self.assertEqual(row, ('LOCAL_FACE_IDENTITY_DEMO', 0))
            db.end_session(session)
            db.close()
