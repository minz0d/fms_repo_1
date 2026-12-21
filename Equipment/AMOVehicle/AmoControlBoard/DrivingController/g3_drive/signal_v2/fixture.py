"""Fixture and lamp checks from feature/pinky-pro-autodrive pc_perception.py.
Only the one-housing classifier is needed for G3. See SOURCES.md.
"""
from collections import deque

import cv2
import numpy as np

if __package__:
    from .inference import lamp_state, square_crop
else:
    from inference import lamp_state, square_crop

WIDTH, HEIGHT = 640, 480
MAX_AGE_NS = 400_000_000


def overlap(a, b):
    return max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(
        0, min(a[3], b[3]) - max(a[1], b[1])
    )


def area(box):
    return (box[2] - box[0]) * (box[3] - box[1])


def iou(a, b):
    shared = overlap(a, b)
    return shared / (area(a) + area(b) - shared)


def supported_color(image, box, *, allow_red_reflection=False, allow_clipped_green=True):
    """Independently verify hue, location and brightness of the active bulb."""
    x1, y1, x2, y2 = box
    crop = image[y1:y2, x1:x2]
    height, width = crop.shape[:2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    y0, y1 = round(height * 0.20), round(height * 0.80)
    slots = [
        hsv[y0:y1, round(width * lo) : round(width * hi)]
        for lo, hi in (
            (0.07, 0.34),
            (0.37, 0.63),
            (0.66, 0.93),
        )
    ]
    bright = [
        np.mean(
            np.sort(slot[..., 2], axis=None)[
                -max(2, slot.shape[0] * slot.shape[1] // 8) :
            ]
        )
        for slot in slots
    ]
    if allow_red_reflection:
        hue, saturation, value = np.moveaxis(slots[0], -1, 0)
        red = ((hue <= 9) | (hue >= 172)) & (saturation >= 90) & (value >= 125)
        hue, saturation, value = np.moveaxis(slots[1], -1, 0)
        amber = (hue >= 14) & (hue <= 41) & (saturation >= 90) & (value >= 150)
        if (
            bright[0] >= 232
            and bright[0] - bright[2] >= 65
            and bright[0] + 4 >= bright[1]
            and red.mean() >= 0.18
            and amber.mean() < 0.08
        ):
            return 'RED'
    order = np.argsort(bright)
    winner = int(order[-1])
    # The installed red LED has a stronger clipped center and a lower contrast
    # to the yellow lens. Require its position and connected red surround too.
    required_gap = (16, 25, 40)[winner]
    required_peak = 195 if winner == 0 else 172
    if (
        bright[winner] < required_peak
        or bright[winner] - bright[order[-2]] < required_gap
    ):
        return 'UNKNOWN'
    h, s, v = np.moveaxis(slots[winner], -1, 0)
    hues = ((h <= 9) | (h >= 172), (h >= 14) & (h <= 41), (h >= 43) & (h <= 99))
    minimum_color_value = 172 if winner == 2 else 117
    mask = (hues[winner] & (s >= 82) & (v >= minimum_color_value)).astype(np.uint8)
    _, _, components, _ = cv2.connectedComponentsWithStats(mask)
    required = max(3, int(mask.size * (0.08 if winner == 0 else 0.045)))
    if len(components) <= 1 or int(components[1:, cv2.CC_STAT_AREA].max()) < required:
        if (
            winner != 2
            or not allow_clipped_green
            or bright[winner] - bright[order[-2]] < 54
            or not clipped_green_led(s, v, slots[:2])
        ):
            return 'UNKNOWN'
    return ('RED', 'YELLOW', 'GREEN')[winner]


def clipped_green_led(saturation, value, other_slots):
    """Verify a localized bright emitter in the installed fixture's right lamp slot."""
    white_core = ((value >= 242) & (saturation <= 65)).astype(np.uint8)
    count, _, stats, centers = cv2.connectedComponentsWithStats(white_core)
    if count <= 1 or any((slot[..., 2] >= 242).mean() > 0.07 for slot in other_slots):
        return False
    index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    height, width = value.shape
    x, y = centers[index]
    fraction = stats[index, cv2.CC_STAT_AREA] / value.size
    return (
        0.21 <= fraction <= 0.65
        and 0.13 <= x / width <= 0.88
        and 0.15 <= y / height <= 0.85
    )


def red_housing(image: np.ndarray, roi: tuple[int, ...]) -> list[int] | None:
    # Saturated red lamps can disappear from V2. Localize only a stop
    # indication, never infer permission to depart from an unclassified blob.
    x0, y0, x1, y1 = roi
    hsv = cv2.cvtColor(image[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    red = ((h <= 10) | (h >= 170)) & (s >= 95) & (v >= 140)
    core = ((v >= 243) & (s < 85)).astype(np.uint8)
    _, _, stats, centers = cv2.connectedComponentsWithStats(core)
    candidates = []
    for (_x, _y, w, height, size), (cx, cy) in zip(stats[1:], centers[1:], strict=True):
        if not (
            5 <= w <= 40 and 0.65 <= w / height <= 1.55 and size >= w * height * 0.5
        ):
            continue
        radius = int(max(w, height))
        left, top = round(cx - radius), round(cy - radius)
        right, bottom = round(cx + 4 * radius), round(cy + 1.35 * radius)
        if left < 0 or top < 0 or right > v.shape[1] or bottom > v.shape[0]:
            continue
        surround = red[top : top + 2 * radius, left : left + 2 * radius]
        adjacent = v[top:bottom, round(cx + radius) : right]
        # North head in the field has a saturated white core and projects
        # a small red patch onto the adjacent lens (17:42:26 at 21.875s).
        # Recognize this only as a reason to stop, never as a release.
        neighbor = red[round(cy - radius*.5):round(cy + radius*.5),
                       round(cx + radius*.5):round(cx + 2*radius)]
        reflected = (neighbor.mean() >= .12 and (adjacent < 110).mean() > .65)
        if (
            (surround.mean() >= 0.18 or reflected)
            and (adjacent < 110).mean() > 0.30
            and (adjacent >= 243).mean() < 0.08
        ):
            candidates.append([x0 + left, y0 + top, x0 + right, y0 + bottom])
    return candidates[0] if len(candidates) == 1 else None


def unlit_housing(image, box):
    """Require a visible housing in an exposed scene, with all slots dark.

    The model's OFF label alone can also result from a dim red LED. Use
    peak value on the original crop in addition to its resized grayscale.
    """
    x1, y1, x2, y2 = box
    if x2 - x1 < 32 or y2 - y1 < 12:
        return False
    # Do not classify a black camera frame or a covered lens as a dark head.
    scene = cv2.cvtColor(image[::8, ::8], cv2.COLOR_BGR2GRAY)
    if np.percentile(scene, 80) < 80:
        return False
    crop = image[y1:y2, x1:x2]
    height, width = crop.shape[:2]
    middle = crop[round(height*.15):round(height*.85), round(width*.05):round(width*.95)]
    h, s, v = cv2.split(cv2.cvtColor(middle, cv2.COLOR_BGR2HSV))
    if np.percentile(v, 90) - np.percentile(v, 10) < 12:
        return False
    vivid = ((h <= 100) | (h >= 168)) & (s >= 80) & (v >= 106)
    if np.count_nonzero(vivid) >= 3 or np.count_nonzero(v >= 172) >= 2:
        return False
    # A completely flat patch over any single bulb is also ambiguous.
    for cell in np.array_split(v, 3, axis=1):
        if np.ptp(cell) < 8 or np.percentile(cell, 95) >= 139:
            return False
    return True


class NorthHousing:
    """Remember only raw housing coordinates at a confirmed stationary stop."""

    def __init__(self):
        self.samples = deque(maxlen=3)

    def crop_box(self, stamp, box, confidence, model, independent):
        x1, y1, x2, y2 = box
        # Width can drift to the right while the three other edges stay put.
        # Never feed corrected coordinates or a lamp vote back into this history.
        if (confidence < .70 or y2 > 150 or model in ('OFF', 'RED')
                or independent == 'RED'):
            self.samples.clear()
            return None
        while self.samples and stamp - self.samples[0][0] > 3_000_000_000:
            self.samples.popleft()
        if any(abs(x1-a) > 2 or abs(y1-b) > 3 or abs(y2-d) > 3 or not -5 <= x2-c <= 20
               for _, (a, b, c, d) in self.samples):
            self.samples.clear()
        width = x2 - x1
        if (38 <= width <= 46 and model == independent
                and model in ('GREEN', 'YELLOW')):
            self.samples.append((stamp, tuple(box)))
            return None
        if len(self.samples) != 3 or model != 'YELLOW' or independent != 'YELLOW':
            return None
        rights = sorted(sample[2] for _, sample in self.samples)
        right = rights[1]
        if (rights[2] - rights[0] <= 4 and 6 <= x2 - right <= 20
                and 1.65 <= (right - x1) / (y2 - y1)):
            return [x1, y1, right, y2]
        return None


class Fixture:
    """Track one selected horizontal vehicle signal without switching targets."""

    def __init__(self, roi, *, lane=None, thresholds=None):
        self.roi = tuple(roi)
        self.north = NorthHousing() if lane == 'x_n_e' and thresholds else None
        self.thresholds = thresholds
        self.raw_box = self.raw_reason = None
        self.last_box = None
        self.last_seen_ns = 0
        self.recovery = None

    def reset_geometry(self):
        if self.north:
            self.north.samples.clear()

    def observe(self, image, detections, stamp, *, stationary=False):
        self.raw_box = self.raw_reason = None
        if not stationary or not 0 < stamp - self.last_seen_ns <= MAX_AGE_NS:
            self.reset_geometry()
        candidates = []
        for item in detections:
            if item['type'] != 'vehicle_signal':
                continue
            box = item['box']
            if area(box) <= 0:
                continue
            if overlap(self.roi, box) > 0:
                candidates.append(item)
        if len(candidates) == 1:
            self.raw_box = candidates[0]['box']
        # V2 sometimes classifies a saturated red as yellow or misses it
        # entirely. This stop-only indication also vetoes a conflicting green.
        if red_box := red_housing(image, self.roi):
            self.reset_geometry()
            self.recovery = None
            return 'trial_signal', 'RED', red_box, 'RED_CORE_AND_HOUSING'
        if len(candidates) != 1:
            self.reset_geometry()
            self.recovery = None
            return None, 'UNKNOWN', None, 'NO_UNIQUE_FIXTURE'
        item = candidates[0]
        box = item['box']
        x1, y1, x2, y2 = box
        if (
            not (3 <= x1 < x2 <= WIDTH - 3 and 3 <= y1 < y2 <= HEIGHT - 3)
            or overlap(self.roi, box) != area(box)
            or x2 - x1 < 27
            or y2 - y1 < 9
            or not 1.65 <= (x2 - x1) / (y2 - y1) <= 7.5
            or item['box_confidence'] < 0.45
        ):
            self.reset_geometry()
            self.recovery = None
            return None, 'UNKNOWN', box, 'FIXTURE_CROP_OR_LOW_CONFIDENCE'
        # Always locate with V2. Reacquire a shifted housing from distinct
        # consistent detections in the selected single-light corridor.
        if self.last_box is not None and (
            stamp - self.last_seen_ns > MAX_AGE_NS or iou(self.last_box, box) < 0.25
        ):
            self.reset_geometry()
            prior = self.recovery
            if (
                prior is None
                or not 0 < stamp - prior[0] <= MAX_AGE_NS
                or iou(prior[1], box) < 0.65
            ):
                self.recovery = stamp, box
                return None, 'UNKNOWN', box, 'FIXTURE_REACQUIRING'
        self.recovery = None
        self.last_seen_ns, self.last_box = stamp, box
        independent = supported_color(image, box, allow_red_reflection=True)
        model = item['state'].upper()
        if self.north and stationary:
            adjusted = self.north.crop_box(stamp, box, item['box_confidence'], model, independent)
            if adjusted:
                self.raw_reason = f'V2_{model}_COLOR_{independent}'
                box = adjusted
                # Classify this frame again with the original V2 thresholds.
                # A white highlight alone cannot validate the corrected slot.
                model = lamp_state(square_crop(image, box), 'vehicle_signal', self.thresholds).upper()
                independent = supported_color(image, box, allow_red_reflection=True,
                                              allow_clipped_green=False)
        # A stop indication preempts permission even on model disagreement.
        if independent == 'RED' or model == 'RED':
            self.reset_geometry()
            return 'trial_signal', 'RED', box, f'V2_{model}_COLOR_{independent}'
        if (model == 'OFF' and independent == 'UNKNOWN' and y2 <= 150
                and item['box_confidence'] >= .60 and unlit_housing(image, box)):
            return 'trial_signal', 'OFF', box, 'V2_OFF_COLOR_OFF'
        # A single model vote or brightness hotspot cannot authorize movement.
        state = independent if independent == model else 'UNKNOWN'
        return 'trial_signal', state, box, f'V2_{model}_COLOR_{independent}'
