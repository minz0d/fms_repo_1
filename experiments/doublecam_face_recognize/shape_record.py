"""One stage of the local measured-stereo UI pipeline."""

import json
import time

import numpy as np

from settings import ROOT, write_json
from shape_state import ShapeState


def shape_record(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    if state.now - state.last_log >= 0.5:
        state.record = {
            'elapsed_s': round(state.now - state.start, 3),
            'label': state.label,
            'user_id': state.args.user_id,
            'display_name': state.display_name,
            'status': state.status,
            'geometry_evidence': state.evidence,
            **{
                k: state.decision[k]
                for k in [
                    'identity_verdict',
                    'liveness_verdict',
                    'combined_verdict',
                    'challenge_stage',
                    'yaw_delta_deg',
                    'experimental_only',
                    'sensitivity_profile',
                ]
            },
            'calibration_accepted': state.accepted,
            'pair_gap_ms': state.pair_gap,
            'clock_uncertainty_ms': state.uncertainty
            if np.isfinite(state.uncertainty)
            else None,
            'valid_landmarks': int(state.valid.sum()),
            'total_landmarks': len(state.valid),
            'tip_valid': bool(state.valid[1]),
            'identity_A_similarity': state.identity_scores['A'],
            'identity_B_similarity': state.identity_scores['B'],
            'detected_faces_A': state.face_counts['A'],
            'detected_faces_B': state.face_counts['B'],
            'surface_nonplanarity_rms_mm': state.surface['surface_nonplanarity_rms_mm']
            if state.surface
            else None,
            'surface_relief_p05_p95_mm': state.surface['surface_relief_p05_p95_mm']
            if state.surface
            else None,
        }
        state.record.update(
            {
                k: state.surface['delta_h_mm'].get(k) if state.surface else None
                for k in state.scalar_keys
            }
        )
        state.full = {
            **state.record,
            'surface': state.surface,
            'decision_details': state.decision,
        }
        if state.logging_enabled:
            try:
                state.writer.writerow(state.record)
                state.csv_stream.flush()
                state.json_stream.write(json.dumps(state.full, allow_nan=False) + '\n')
                state.json_stream.flush()
            except OSError as error:
                state.logging_enabled = False
                print(
                    json.dumps(
                        {
                            'event': 'logging_paused',
                            'reason': str(error),
                            'live_measurements_continue': True,
                        }
                    ),
                    flush=True,
                )
                for stream in (state.csv_stream, state.json_stream):
                    try:
                        stream.close()
                    except OSError:
                        pass
        try:
            write_json(
                ROOT / '.state/shape_status.json',
                {
                    'updated_at': time.time(),
                    'logging_enabled': state.logging_enabled,
                    **state.full,
                },
            )
        except OSError:
            pass
        state.last_log = state.now
