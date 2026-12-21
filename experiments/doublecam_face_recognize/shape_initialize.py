"""One stage of the local measured-stereo UI pipeline."""

import collections
import hashlib
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np

from camera import Camera
from demo_decision import SENSITIVITY_PROFILES, DemoDecision
from face_database import FaceDatabase
from face_relief import EVIDENCE_THRESHOLDS, GROUPS, NOSE_PROFILE, TARGETS
from identity_model import IdentityModel
from landmarks import Landmarks
from remote import Remote
from settings import ROOT, WINDOW, write_json
from shape_state import ShapeState


def shape_initialize(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    state.cal = dict(np.load(state.args.calibration))
    state.accepted = bool(state.cal.get('accepted', False))
    if not state.accepted and (not state.args.allow_experimental_calibration):
        raise ValueError(
            'Calibration is experimental; explicit --allow-experimental-calibration required'
        )
    state.db = FaceDatabase(state.args.database)
    state.identity = IdentityModel()
    state.template = state.db.template(state.args.user_id, state.identity.model_sha)
    if state.template is None:
        raise ValueError('Enroll the user before starting shape tests')
    state.row = state.db.connection.execute(
        'SELECT display_name FROM users WHERE user_id=?', (state.args.user_id,)
    ).fetchone()
    state.display_name = state.row[0]
    state.detector = Landmarks(ROOT / 'models/face_landmarker.task')
    state.camera = Camera(state.args.camera)
    state.remote = Remote(state.args.remote, os.environ.get('STEREO_LAB_TOKEN', ''))
    state.midpoint = -state.cal['R'].T @ state.cal['T'].reshape(3) / 2
    state.folder = ROOT / 'results'
    state.folder.mkdir(exist_ok=True)
    state.session = time.strftime('%Y%m%d_%H%M%S') + '_dense_relief'
    state.label = state.args.label
    state.scalar_keys = ['tip_minus_' + x for x in TARGETS] + [
        'tip_minus_' + x + '_mean' for x in ('brow', 'cheek', 'jaw')
    ]
    state.csv_path = state.folder / (state.session + '.csv')
    state.json_path = state.folder / (state.session + '.jsonl')
    state.header = [
        'elapsed_s',
        'label',
        'user_id',
        'display_name',
        'status',
        'geometry_evidence',
        'identity_verdict',
        'liveness_verdict',
        'combined_verdict',
        'challenge_stage',
        'yaw_delta_deg',
        'experimental_only',
        'sensitivity_profile',
        'calibration_accepted',
        'pair_gap_ms',
        'clock_uncertainty_ms',
        'valid_landmarks',
        'total_landmarks',
        'tip_valid',
        'identity_A_similarity',
        'identity_B_similarity',
        'detected_faces_A',
        'detected_faces_B',
        'surface_nonplanarity_rms_mm',
        'surface_relief_p05_p95_mm',
    ] + state.scalar_keys
    write_json(
        state.folder / (state.session + '_config.json'),
        {
            'user_id': state.args.user_id,
            'display_name': state.display_name,
            'calibration_sha256': hashlib.sha256(
                Path(state.args.calibration).read_bytes()
            ).hexdigest(),
            'calibration_accepted': state.accepted,
            'identity_threshold': state.args.identity_threshold,
            'region_landmarks': GROUPS,
            'nose_profile': NOSE_PROFILE,
            'delta_definition': '(P_tip - P_region) dot outward face-plane normal; mm',
            'face_selection': 'Registered-identity match preferred; ambiguous multi-person views are not mixed',
            'experimental_geometry_evidence_thresholds': EVIDENCE_THRESHOLDS,
            'evidence_stability_frames': SENSITIVITY_PROFILES[state.args.sensitivity][
                'geometry_frames'
            ],
            'sensitivity_profile': state.args.sensitivity,
            'sensitivity_parameters': SENSITIVITY_PROFILES[state.args.sensitivity],
            'turn_mode': state.args.turn_mode,
            'experimental_pass_rule': 'identity: both cameras >= threshold for 5 frames; liveness: nonplanar evidence plus configured turn challenge; no production authentication claim',
            'raw_images_saved': False,
            'ground_truth_source': 'operator R/P/V/U keys',
            'note': 'Landmarks are skin surface proxies. Experimental thresholds only; no independently validated accuracy or production authentication.',
        },
    )
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1260, 940)
    if os.environ.get('LAB_WINDOW_X'):
        cv2.moveWindow(
            WINDOW,
            int(os.environ['LAB_WINDOW_X']),
            int(os.environ.get('LAB_WINDOW_Y', '1320')),
        )
    state.start = time.monotonic()
    state.last_log = 0
    state.last_pair = None
    state.logging_enabled = True
    state.fullscreen = False
    state.evidence_frames = SENSITIVITY_PROFILES[state.args.sensitivity][
        'geometry_frames'
    ]
    state.evidence_history = collections.deque(maxlen=state.evidence_frames)
    state.decision_engine = DemoDecision(
        state.args.identity_threshold,
        sensitivity=state.args.sensitivity,
        turn_mode=state.args.turn_mode,
    )
    state.identity_scores = {'A': None, 'B': None}
    state.identity_quality = {'A': 'WAITING', 'B': 'WAITING'}
    print(
        json.dumps(
            {
                'event': 'dense_shape_started',
                'user_id': state.args.user_id,
                'display_name': state.display_name,
                'csv': str(state.csv_path),
                'label': state.label,
            }
        ),
        flush=True,
    )
