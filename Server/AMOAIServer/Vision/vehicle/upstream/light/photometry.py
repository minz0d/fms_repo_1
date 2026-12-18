"""Conservative strip photometry. Vehicle-side mapping assumes an unmirrored rear view."""

import cv2
import numpy as np

NAMES = ['red_light', 'light_off', 'left_yellow', 'right_yellow']


def observe(image, box, housing_visible=False):
    x1, y1, x2, y2 = np.rint(box).astype(int)
    x1 = max(0, x1)
    y1 = max(0, y1)
    x2 = min(image.shape[1], x2)
    y2 = min(image.shape[0], y2)
    patch = image[y1 + 1 : y2 - 1, x1 + 1 : x2 - 1]
    if patch.size == 0 or patch.shape[1] < 6:
        return 'unknown', 0.0, {}
    hue, sat, value = cv2.split(cv2.cvtColor(patch, cv2.COLOR_BGR2HSV))
    red = ((hue < 12) | (hue > 170)) & (sat > 90) & (value > 120)
    red_fraction = float(red.mean())
    w = value.shape[1]
    diff = float(value[:, : w // 2].mean() - value[:, w // 2 :].mean())
    features = {
        'red_fraction': red_fraction,
        'left_minus_right_v': diff,
        'overexposed_fraction': float((value >= 248).mean()),
        'aspect': (x2 - x1) / max(y2 - y1, 1),
    }
    if red_fraction > 0.08:
        return 'red_light', min(0.98, 0.78 + red_fraction * 0.2), features
    if np.quantile(value, 0.85) > 210 and abs(diff) > 30 and features['aspect'] >= 2.7:
        return (
            'left_yellow' if diff > 0 else 'right_yellow',
            min(0.96, 0.68 + abs(diff) / 260),
            features,
        )
    # Only an independently localized strip or a tracked housing may be off.
    gray_fraction = float(((sat < 110) & (value > 65) & (value < 200)).mean())
    if (
        housing_visible
        and np.quantile(value, 0.95) < 200
        and gray_fraction > 0.65
        and red_fraction < 0.04
    ):
        return 'light_off', 0.72, features
    return 'unknown', 0.0, features
