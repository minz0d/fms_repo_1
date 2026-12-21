"""Korean stereo demo rendering and selection adapter."""

from typing import Any

import cv2
import numpy as np

from face_relief import GROUPS, color_for
from shape_banner import text


def overlay(frame: Any, points: Any, valid: Any) -> Any:
    view = frame.copy()
    if points is None:
        return view
    height, width = frame.shape[:2]
    for i, p in enumerate(points):
        if 0 <= p[0] < width and 0 <= p[1] < height:
            cv2.circle(
                view,
                tuple(np.rint(p).astype(int)),
                1,
                (65, 150, 65) if valid[i] else (85, 85, 85),
                -1,
            )
    for name, ids in GROUPS.items():
        for i in ids:
            p = points[i]
            if 0 <= p[0] < width and 0 <= p[1] < height:
                cv2.circle(
                    view,
                    tuple(np.rint(p).astype(int)),
                    2,
                    color_for(name) if valid[i] else (110, 110, 110),
                    -1,
                )
    for i, label in [
        (1, 'N1'),
        (168, '코뿌리'),
        (152, '턱끝'),
        (105, '우눈썹'),
        (334, '좌눈썹'),
        (117, '우광대'),
        (346, '좌광대'),
        (136, '우턱선'),
        (365, '좌턱선'),
    ]:
        p = np.rint(points[i]).astype(int)
        if 0 <= p[0] < width and 0 <= p[1] < height:
            text(view, label, tuple(p + [3, -4]), (240, 240, 240), 0.31)
    return view
