"""One stage of the local measured-stereo UI pipeline."""

import cv2
import numpy as np

from settings import WINDOW
from shape_banner import clear_status_banner
from shape_cloud import cloud_panel
from shape_metrics import metric_panel
from shape_overlay import overlay
from shape_state import ShapeState


def shape_render(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    state.top = np.hstack(
        [
            overlay(state.left_frame, state.points_l, state.valid),
            overlay(state.right_frame, state.points_r, state.valid),
        ]
    )
    state.bottom = np.hstack(
        [
            metric_panel(state.surface),
            cloud_panel(state.xyz, state.valid, state.surface),
        ]
    )
    state.banner = clear_status_banner(
        state.display_name,
        state.args.user_id,
        state.identity_scores,
        state.identity_quality,
        state.args.identity_threshold,
        state.status,
        state.evidence,
        int(state.valid.sum()),
        state.label,
        state.pair_gap,
        state.uncertainty,
        state.logging_enabled,
        state.decision,
    )
    cv2.imshow(WINDOW, np.vstack([state.banner, state.top, state.bottom]))
