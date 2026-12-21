"""One stage of the local measured-stereo UI pipeline."""

import time

import cv2
import numpy as np

from face_relief import summarize_surface, triangulate_dense
from shape_selection import choose_face
from shape_state import ShapeState


def shape_acquire(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    state.now = time.monotonic()
    state.left = state.camera.latest()
    if state.left is None:
        time.sleep(0.01)
        return False
    state.surface = None
    state.points_l = state.points_r = None
    state.valid = np.zeros(478, bool)
    state.xyz = np.full((478, 3), np.nan)
    state.face_counts = {'A': 0, 'B': 0}
    state.good_time = False
    state.pair_gap = None
    state.uncertainty = state.remote.uncertainty / 1000000.0
    state.status = 'WAITING_REMOTE'
    state.right_frame = np.zeros_like(state.left[2])
    try:
        state.rt, state.rseq, state.right_frame = state.remote.frame()
        state.left = state.camera.nearest(state.rt)
        if state.left is None:
            return False
        state.lt, state.lseq, state.left_frame = state.left
        if (
            state.left_frame.shape != state.right_frame.shape
            or tuple(state.cal['image_size']) != state.left_frame.shape[1::-1]
        ):
            raise ValueError('Image size changed after calibration')
        state.pair_gap = abs(state.lt - state.rt) / 1000000.0
        state.uncertainty = state.remote.uncertainty / 1000000.0
        state.age = (time.monotonic_ns() - state.rt) / 1000000.0
        state.good_time = (
            state.pair_gap <= 40 and state.uncertainty <= 20 and (0 <= state.age < 400)
        )
        if state.last_pair == (state.lseq, state.rseq):
            if cv2.waitKey(1) & 255 == ord('q'):
                raise StopIteration()
            return False
        state.last_pair = (state.lseq, state.rseq)
        state.candidates_l = state.detector.detect_faces(state.left_frame)
        state.candidates_r = state.detector.detect_faces(state.right_frame)
        (
            state.points_l,
            state.identity_scores['A'],
            state.identity_quality['A'],
            state.face_counts['A'],
        ) = choose_face(
            state.left_frame,
            state.candidates_l,
            state.identity,
            state.template,
            state.args.identity_threshold,
        )
        (
            state.points_r,
            state.identity_scores['B'],
            state.identity_quality['B'],
            state.face_counts['B'],
        ) = choose_face(
            state.right_frame,
            state.candidates_r,
            state.identity,
            state.template,
            state.args.identity_threshold,
        )
        state.ambiguous = any(
            (
                state.face_counts[s] > 1
                and (
                    state.identity_scores[s] is None
                    or state.identity_scores[s] < state.args.identity_threshold
                )
                for s in ('A', 'B')
            )
        )
        if state.points_l is None or state.points_r is None:
            state.status = 'NEED_ONE_FACE_IN_BOTH_VIEWS'
            for side, pts in [('A', state.points_l), ('B', state.points_r)]:
                if pts is None:
                    state.identity_scores[side] = None
                    state.identity_quality[side] = 'NO_FACE'
        elif not state.good_time:
            state.status = 'TIME_QUALITY_INSUFFICIENT'
        elif state.ambiguous:
            state.status = 'REGISTERED_FACE_NOT_CONFIRMED_IN_CROWD'
        else:
            state.xyz, state.valid, epi, reproj = triangulate_dense(
                state.cal, state.points_l, state.points_r, state.left_frame.shape[1::-1]
            )
            state.surface = summarize_surface(state.xyz, state.valid, state.midpoint)
            state.status = state.surface['status']
    except (OSError, ValueError) as error:
        state.status = 'WAITING_REMOTE_OR_BAD_PAIR: ' + str(error)[:70]
