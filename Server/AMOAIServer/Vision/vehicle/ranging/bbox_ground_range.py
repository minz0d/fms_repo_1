"""Extracted from PinkyVision scene.py object_info() and gap()."""


def estimate_bbox_range(projector, bbox):
    """Project the bottom midpoint of an xyxy box in a 640x480 frame."""
    x_min, y_min, x_max, y_max = bbox
    if not (1 < x_min < x_max < 639 and 0 < y_min < y_max < 478):
        return None

    ground_point = projector.xy((x_min + x_max) / 2, y_max)
    if ground_point is None:
        return None

    forward_m, lateral_m = ground_point
    return {
        "axle_forward_m": forward_m,
        "lateral_left_m": lateral_m,
        "front_bumper_gap_cm": round((forward_m - 0.060) * 100, 2),
    }
