"""Reuse the calibrated ground projection and V2 lamp-box detector."""

import json
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np
from contract import Observation, Stripe
from inference import SignalDetector, SpeedSignDetector
from live_left_lane import LiveLeftLane
from settings import CAMERA_X_M, HEIGHT, LANE_WIDTH_M, MAX_AGE_NS, STRIPE_M, WIDTH
from white_stop_range import estimate_white_stop_ranges


def axle_projection(profile_path: Path):
    from geometry import GroundProjection

    profile = json.loads(profile_path.read_text())
    if (profile['pixel_frame']['width'], profile['pixel_frame']['height']) != (
        WIDTH,
        HEIGHT,
    ) or not np.isfinite(profile['distortion']).all():
        raise ValueError('Unexpected calibration')
    pose = np.eye(4)
    pose[:3, :3] = [
        profile['ground_forward_in_optical_axes'],
        -np.asarray(profile['ground_right_in_optical_axes']),
        -np.asarray(profile['ground_down_in_optical_axes']),
    ]
    pose[0, 3] = CAMERA_X_M
    pose[2, 3] = profile['effective_camera_height_cm'] / 100
    return GroundProjection(
        profile['intrinsic'],
        pose,
        profile['distortion'],
        (WIDTH, HEIGHT),
        'checkerboard_20261211_axle',
    )


def overlap(a, b):
    return max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(
        0, min(a[3], b[3]) - max(a[1], b[1])
    )


def area(box):
    return (box[2] - box[0]) * (box[3] - box[1])


def iou(a, b):
    shared = overlap(a, b)
    return shared / (area(a) + area(b) - shared)


def stop_line_visibility_min(projection, lateral_center):
    """Return the nearest station with enough projected corridor for a full stripe."""
    stations = np.arange(0.035, 0.75, 0.0025)
    offsets = np.linspace(-0.41 * LANE_WIDTH_M, 0.41 * LANE_WIDTH_M, 41)
    # Include dark pavement before the near edge and the full 2.5 cm white stripe.
    x, y, delta = np.meshgrid(
        stations, lateral_center + offsets, [-0.012, 0.0, STRIPE_M], indexing='ij'
    )
    xy = np.column_stack(((x + delta).ravel(), y.ravel()))
    pixels = projection.pixels(xy)
    forward = xy @ projection.ground_to_image[2, :2] + projection.ground_to_image[2, 2]
    visible = (
        (forward > 0)
        & np.isfinite(pixels).all(axis=1)
        & ((pixels >= 1) & (pixels < [WIDTH - 1, HEIGHT - 1])).all(axis=1)
    ).reshape(x.shape)
    supported = (visible.mean(axis=1) >= 0.76).all(axis=1)
    return float(stations[np.flatnonzero(supported)[0]]) if supported.any() else None


def supported_color(image, box, *, allow_red_reflection=False):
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
        if (
            surround.mean() >= 0.18
            and (adjacent < 110).mean() > 0.30
            and (adjacent >= 243).mean() < 0.08
        ):
            candidates.append([x0 + left, y0 + top, x0 + right, y0 + bottom])
    return candidates[0] if len(candidates) == 1 else None


class Fixture:
    """Track one selected horizontal vehicle signal without switching targets."""

    def __init__(self, roi):
        self.roi = tuple(roi)
        self.last_box = None
        self.last_seen_ns = 0
        self.recovery = None

    def observe(self, image, detections, stamp):
        candidates = []
        for item in detections:
            if item['type'] != 'vehicle_signal':
                continue
            box = item['box']
            if area(box) <= 0:
                continue
            if overlap(self.roi, box) > 0:
                candidates.append(item)
        # Even a cropped/conflicting detection invalidates color in the route ROI.
        if len(candidates) != 1:
            self.recovery = None
            if not candidates and (red_box := red_housing(image, self.roi)):
                return 'trial_signal', 'RED', red_box, 'RED_CORE_AND_HOUSING'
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
            self.recovery = None
            return None, 'UNKNOWN', box, 'FIXTURE_CROP_OR_LOW_CONFIDENCE'
        # Always locate with V2. Reacquire a shifted housing from distinct
        # consistent detections in the selected single-light corridor.
        if self.last_box is not None and (
            stamp - self.last_seen_ns > MAX_AGE_NS or iou(self.last_box, box) < 0.25
        ):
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
        # A single model vote or brightness hotspot cannot authorize movement.
        state = independent if independent == model else 'UNKNOWN'
        return 'trial_signal', state, box, f'V2_{model}_COLOR_{independent}'


class SignFilter:
    def __init__(self):
        self.limit = 30
        self.last_ns = 0
        self.candidate = None
        self.count = 0

    def update(self, signs: list[dict], stamp: int) -> int:
        if stamp <= self.last_ns:
            return self.limit
        choices = set()
        for item in signs:
            x, y, r, b = item['box']
            if (
                item['confidence'] >= 0.55
                and 2 < x < r < WIDTH - 2
                and 2 < y < b < HEIGHT - 2
                and min(r - x, b - y) >= 17
            ):
                choices.add(item['limit_kmh'])
        choice = next(iter(choices)) if len(choices) == 1 else None
        consistent = choice == self.candidate and stamp - self.last_ns <= MAX_AGE_NS
        self.count = self.count + 1 if consistent else 1
        self.candidate, self.last_ns = choice, stamp
        # Slow down on the first restrictive or ambiguous reading.
        if 30 in choices:
            self.limit = 30
        elif choice == 50 and self.count >= 3:
            self.limit = 50
        return self.limit


class Perception:
    def __init__(self, models: Path, roi: tuple[int, ...]):
        import torch

        self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        self.projection = axle_projection(
            models / 'ground_projection_checkerboard.json'
        )
        self.lane = LiveLeftLane(
            self.projection, LANE_WIDTH_M, geometry=self.projection.id
        )
        self.fixture = Fixture(roi)
        self.signals = SignalDetector(models, self.device)
        self.signs = SpeedSignDetector(models, self.device)
        self.limits = SignFilter()

    def observe(self, image: np.ndarray, stamp: int) -> dict:
        if image.shape != (HEIGHT, WIDTH, 3) or image.dtype != np.uint8:
            raise ValueError('Expected upright 640x480 BGR')
        detections = self.signals.infer_frame(image)
        x1, y1, x2, y2 = self.fixture.roi
        if not any(
            item['type'] == 'vehicle_signal' and overlap(self.fixture.roi, item['box'])
            for item in detections
        ):
            # Retry the entire designated region at detector resolution for small lamps.
            detections = self.signals.infer_frame(image[y1:y2, x1:x2])
            for item in detections:
                a, b, c, d = item['box']
                item['box'] = [a + x1, b + y1, c + x1, d + y1]
        _, signal, box, reason = self.fixture.observe(image, detections, stamp)
        signs = self.signs.infer_frame(image)
        limit = self.limits.update(signs, stamp)
        lane = self.lane.observe(image)
        left = lane['left_y_m']
        minimum = None
        ranges = ()
        if left is not None:
            center = left - LANE_WIDTH_M / 2
            minimum = stop_line_visibility_min(self.projection, center)
            if minimum is not None:
                ranges = estimate_white_stop_ranges(
                    image,
                    self.projection,
                    center,
                    LANE_WIDTH_M,
                    expected_thickness_m=STRIPE_M,
                    minimum_m=minimum,
                )
        lines = tuple(
            Stripe(r.distance_m, r.far_distance_m, r.width_px) for r in ranges[:4]
        )
        fields = {k: v for k, v in lane.items() if not k.endswith('_pixels')}
        obs = Observation(stamp, signal, reason, box, limit, fields, minimum, lines)
        return dict(
            observation=asdict(obs),
            lamp_box=box,
            lamp_evidence=reason,
            left_lane=lane,
            signs=signs,
            target_evidence=[asdict(r) for r in ranges[:4]],
        )
