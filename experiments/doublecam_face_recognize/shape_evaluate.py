"""One stage of the local measured-stereo UI pipeline."""

import numpy as np

from face_relief import geometry_evidence
from shape_state import ShapeState


def shape_evaluate(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    state.left_frame = state.left[2]
    if not state.good_time:
        state.identity_scores = {'A': None, 'B': None}
        state.identity_quality = {
            'A': 'TIME_OR_CONNECTION_UNRELIABLE',
            'B': 'TIME_OR_CONNECTION_UNRELIABLE',
        }
    state.candidate_evidence = geometry_evidence(state.surface)
    if state.candidate_evidence in (
        'FLAT_SURFACE_SUSPECT',
        'NONPLANAR_SURFACE_EVIDENCE',
    ):
        state.evidence_history.append(state.candidate_evidence)
        state.evidence = (
            state.candidate_evidence
            if len(state.evidence_history) == state.evidence_frames
            and len(set(state.evidence_history)) == 1
            else 'COLLECTING_STABLE_EVIDENCE'
        )
    else:
        state.evidence_history.clear()
        state.evidence = state.candidate_evidence
    state.decision = state.decision_engine.update(
        state.identity_scores, state.evidence, state.surface, state.now
    )
    if state.points_l is not None and len(state.valid) != len(state.points_l):
        state.valid = np.zeros(len(state.points_l), bool)
