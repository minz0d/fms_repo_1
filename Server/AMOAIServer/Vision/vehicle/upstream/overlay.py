"""Render one intention label on the selected body and ordinary boxes elsewhere."""

import cv2

from .pipeline import Image

COLORS = {
    'BRAKING_OR_STOPPED': (0, 0, 255),
    'NORMAL': (40, 220, 80),
    'EMERGENCY': (0, 115, 255),
    'LEFT_TURN': (0, 225, 255),
    'RIGHT_TURN': (0, 225, 255),
    'REVERSING': (240, 85, 190),
}


def draw(image: Image, result: dict, debug: bool = False) -> Image:
    canvas = image.copy()
    for v in result['vehicles']:
        active = v['is_target_vehicle']
        state = result['driving_intention']
        label = (
            f'Pinky #{v["vehicle_id"]:02d} | {state}'
            if active
            else f'Pinky Pro {v["vehicle_confidence"]:.2f}'
        )
        if active and result['intention_valid'] and not result['observation_valid']:
            label += ' | STALE'
        color = COLORS.get(state, (185, 185, 185)) if active else (170, 190, 160)
        x1, y1, x2, y2 = (round(i) for i in v['vehicle_bbox'])
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
        caption(canvas, label, x1, max(21, y1 - 5), color)
    if not result['is_target_vehicle']:
        caption(canvas, 'NO FRONT TARGET', 7, 23, (185, 185, 185))
    if debug:
        if result['taillight_bbox']:
            x1, y1, x2, y2 = (round(i) for i in result['taillight_bbox'])
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (255, 240, 70), 1)
        age = result['state_duration_s']
        state_s = '-' if age is None else f'{age:.2f}s'
        caption(
            canvas,
            f'{result["taillight_state"]} {result["taillight_confidence"]:.2f}'
            f'  stable {result["stable_taillight_state"]} {state_s}'
            f'  edges {result["transition_count"]}',
            5,
            canvas.shape[0] - 31,
            (234, 236, 240),
        )
        caption(
            canvas,
            f'candidate {result["candidate_intention"]}  range unavailable',
            5,
            canvas.shape[0] - 9,
            (234, 236, 240),
        )
    return canvas


def caption(
    image: Image, value: str, x: int, y: int, color: tuple[int, int, int]
) -> None:
    (w, h), base = cv2.getTextSize(value, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
    x = max(0, min(x, image.shape[1] - w - 7))
    cv2.rectangle(image, (x, y - h - 4), (x + w + 6, y + base), (18, 18, 18), -1)
    cv2.putText(
        image, value, (x + 3, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA
    )
