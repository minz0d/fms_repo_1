"""One stage of the local measured-stereo UI pipeline."""

import json

import cv2

from settings import WINDOW
from shape_state import ShapeState


def shape_keys(state: ShapeState) -> bool | None:
    """Update the owned session; return False to skip a missing/duplicate frame."""
    key = cv2.waitKey(1) & 255
    if key == ord('q'):
        raise StopIteration()
    if key == ord('f'):
        state.fullscreen = not state.fullscreen
        cv2.setWindowProperty(
            WINDOW,
            cv2.WND_PROP_FULLSCREEN,
            cv2.WINDOW_FULLSCREEN if state.fullscreen else cv2.WINDOW_NORMAL,
        )
    if key == ord('c'):
        state.decision_engine.reset()
        state.evidence_history.clear()
    new_label = {
        ord('r'): 'real',
        ord('p'): 'photo',
        ord('v'): 'replay',
        ord('u'): 'unlabelled',
    }.get(key)
    if new_label:
        state.label = new_label
        print(
            json.dumps(
                {
                    'event': 'ground_truth_label',
                    'label': state.label,
                    'source': 'operator_key',
                }
            ),
            flush=True,
        )
