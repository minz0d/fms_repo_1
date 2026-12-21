"""Check whether the paint inside a candidate box has an arrow head."""

from collections import Counter
from dataclasses import dataclass, field

import cv2
import numpy as np


LABELS = ("straight", "left", "right", "straight_left", "straight_right", "line")
OPPOSITE = {"left": "right", "right": "left",
            "straight_left": "straight_right", "straight_right": "straight_left"}
SIZE = 24


def _polygon(image, points):
    cv2.fillConvexPoly(image, np.rint(points).astype(np.int32), 255)


def _template(kind, rng):
    image = np.zeros((120, 120), np.uint8)
    x = 60
    stroke = int(rng.integers(7, 18))
    head = int(rng.integers(12, 27))
    bottom = int(rng.integers(92, 111))
    top = int(rng.integers(13, 29))
    bend = int(rng.integers(15, 37))
    junction = int(rng.integers(40, 66))
    wing = int(rng.integers(27, 43))
    if kind.startswith("straight"):
        cv2.rectangle(image, (x - stroke // 2, top + head - 2),
                      (x + stroke // 2, bottom), 255, -1)
        _polygon(image, [(x, top), (x - wing // 2, top + head), (x + wing // 2, top + head)])
    if kind in ("left", "right"):
        tip = int(rng.integers(13, 24))
        branch_y = top + bend // 2
        elbow = x - int(rng.integers(0, 11))
        cv2.line(image, (x, bottom), (elbow, branch_y), 255, stroke)
        cv2.line(image, (elbow, branch_y),
                 (tip + head - 2, branch_y - int(rng.integers(0, 8))), 255, max(4, stroke // 2))
        _polygon(image, [(tip, branch_y - 3), (tip + head, branch_y - wing // 3),
                         (tip + head, branch_y + wing // 3)])
    if kind in ("straight_left", "straight_right"):
        tip = int(rng.integers(11, 31))
        slant = int(rng.integers(-4, 13))
        cv2.line(image, (x, junction + slant), (tip + head - 2, junction), 255, max(4, stroke // 2))
        _polygon(image, [(tip, junction), (tip + head, junction - wing // 3),
                         (tip + head, junction + wing // 3)])
    if kind == "line":
        width = int(rng.integers(6, 40))
        top = 110 - int(rng.integers(48, 95))
        taper = int(rng.integers(0, max(1, width // 4)))
        _polygon(image, [(x - width // 2, 110), (x + width // 2, 110),
                         (x + width // 2 - taper, top), (x - width // 2 + taper, top)])
    if kind in ("right", "straight_right"):
        image = cv2.flip(image, 1)

    # Vary foreshortening and shear, including arrows in neighboring lanes.
    far_width = 58 * rng.uniform(0.56, 1.04)
    shift = rng.uniform(-31, 31) / 2
    near_y = 5 + 112 * rng.uniform(0.55, 1.08)
    source = np.float32([(2, 2), (117, 2), (117, 117), (2, 117)])
    destination = np.float32([(60 - far_width - shift, 5), (60 + far_width - shift, 5),
                              (117 + shift, near_y), (2 + shift, near_y)])
    warped = cv2.warpPerspective(image, cv2.getPerspectiveTransform(source, destination), (140, 130))
    left, top, width, height = cv2.boundingRect(warped)
    return cv2.resize(warped[top:top + height, left:left + width], (SIZE, SIZE),
                      interpolation=cv2.INTER_AREA)


def _extract_mark(frame, box, *, trim_top=False):
    x1, y1, x2, y2 = box
    height, width = frame.shape[:2]
    box_width, box_height = x2 - x1, y2 - y1
    if box_width < 10 or box_height < 8:
        return None, None
    # A direction head may extend beyond the YOLO box.
    left = max(0, x1 - round(box_width * 0.60))
    right = min(width, x2 + round(box_width * 0.60))
    inset = round(box_height * 0.14) if trim_top else -round(box_height * 0.14)
    top = max(0, y1 + inset)
    bottom = min(height, y2 + round(box_height * 0.14))
    crop = frame[top:bottom, left:right]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    saturation = crop.max(axis=2).astype(np.float32) - crop.min(axis=2)
    gray = cv2.GaussianBlur(np.uint8(np.clip(gray - saturation * 0.42, 0, 255)), (3, 3), 0)
    seed_top = max(0, y1 - top)
    seed = gray[seed_top:y2 - top, x1 - left:x2 - left]
    dark, bright = np.percentile(seed, (25, 98))
    if bright - dark < 20:
        return None, None
    threshold, _ = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU)
    mask = np.uint8(gray > max(threshold, dark + 17))
    count, components = cv2.connectedComponents(mask, connectivity=8)
    inside = components[seed_top:y2 - top, x1 - left:x2 - left]
    hits = np.bincount(inside.ravel(), minlength=count)
    hits[0] = 0
    if hits.max() < 8:
        return None, None

    yy, xx = np.nonzero(components == hits.argmax())
    center_x, center_y = (x1 + x2) / 2, (y1 + y2) / 2
    # Compensate approximately for the skew of a fixed, forward-facing camera.
    slope = np.clip((center_x - width * 0.50) / max(center_y - height * 0.52, height * 0.05), -3.2, 3.2)
    aligned_x = np.rint(xx - slope * (yy + top - center_y)).astype(int)
    mark_width = aligned_x.max() - aligned_x.min() + 1
    mark_height = yy.max() - yy.min() + 1
    if mark_width < 4 or mark_height < 5:
        return None, None
    mark = np.zeros((mark_height, mark_width), np.uint8)
    mark[yy - yy.min(), aligned_x - aligned_x.min()] = 255
    silhouette = cv2.resize(mark, (48, 48), interpolation=cv2.INTER_AREA)
    bounds = [int(left + xx.min()), int(top + yy.min()),
              int(left + xx.max() + 1), int(top + yy.max() + 1)]
    return silhouette, bounds


class ShapeVerifier:
    def __init__(self):
        rng = np.random.default_rng(32)
        templates = np.stack([_template(label, rng) for label in LABELS for _ in range(140)])
        self.templates = (templates.reshape(len(templates), -1) > 120).astype(np.float32)
        self.areas = self.templates.sum(axis=1)

    def inspect(self, frame, detection):
        result = self._inspect_mark(*_extract_mark(frame, detection["box"]), detection["label"])
        if result or detection["label"] not in ("left", "right"):
            return result
        # A nearby stop line can attach to the arrow silhouette at the top.
        # Recheck the turn on a tighter crop, and require a visible arrow head.
        result = self._inspect_mark(*_extract_mark(frame, detection["box"], trim_top=True),
                                    detection["label"])
        return result if result.get("shape_label") in ("left", "right") else {}

    def _inspect_mark(self, mark, bounds, current):
        if mark is None:
            return {}
        pixels = (cv2.resize(mark, (SIZE, SIZE), interpolation=cv2.INTER_AREA).ravel() > 120).astype(np.float32)
        intersection = cv2.gemm(self.templates, pixels[:, None], 1, None, 0).ravel()
        iou = intersection / np.maximum(1, self.areas + pixels.sum() - intersection)
        scores = iou.reshape(len(LABELS), -1).max(axis=1)
        if scores[-1] >= 0.68 and scores[-1] - scores[:-1].max() >= 0.09:
            return {"shape_label": "line", "shape_overlap": round(float(scores[-1]), 3)}

        best, runner_up = np.argsort(scores)[-1:-3:-1]
        label = LABELS[best]
        if label not in OPPOSITE or label not in (current, OPPOSITE.get(current)):
            return {}
        if scores[best] < 0.54 or scores[best] - scores[runner_up] < 0.10:
            return {}
        return {"shape_label": label, "shape_overlap": round(float(scores[best]), 3), "shape_box": bounds}


def _box_overlap(a, b):
    x1, y1, x2, y2 = a
    ax1, ay1, ax2, ay2 = b
    shared = max(0, min(x2, ax2) - max(x1, ax1)) * max(0, min(y2, ay2) - max(y1, ay1))
    union = (x2 - x1) * (y2 - y1) + (ax2 - ax1) * (ay2 - ay1) - shared
    return shared / union if union else 0.0


@dataclass
class _Track:
    indices: list = field(default_factory=list)
    votes: Counter = field(default_factory=Counter)


def _apply_direction(detection, label, box=None):
    if detection["label"] == label:
        return
    detection["raw_label"] = detection["label"]
    detection["label"] = label
    if box:
        x1, y1, x2, y2 = detection["box"]
        ax1, ay1, ax2, ay2 = box
        detection["raw_box"] = detection["box"]
        detection["box"] = [min(x1, ax1), min(y1, ay1), max(x2, ax2), max(y2, ay2)]


def verify_frame(frame, detections, verifier, *, video=False):
    kept, rejected = [], []
    for detection in detections:
        detection.update(verifier.inspect(frame, detection))
        choice = detection.get("shape_label")
        if choice == "line":
            rejected.append(detection)
            continue
        if choice and not video:
            _apply_direction(detection, choice, detection.get("shape_box"))
        kept.append(detection)
    return kept, rejected


def verify_video_directions(rows):
    """Use shape agreement for nearby detections of the same visible arrow."""
    active, tracks = [], []
    for frame_index, row in enumerate(rows):
        active = [track for track in active if frame_index - track.indices[-1][0] <= 4]
        available = list(active)
        for index, item in enumerate(row["detections"]):
            label = item["label"]
            if label not in OPPOSITE:
                continue
            best, best_overlap = None, 0.25
            for track in available:
                prior_frame, prior_item = track.indices[-1]
                prior = rows[prior_frame]["detections"][prior_item]
                if prior["label"] not in (label, OPPOSITE[label]):
                    continue
                overlap = _box_overlap(prior["box"], item["box"])
                if overlap > best_overlap:
                    best, best_overlap = track, overlap
            if best is None:
                best = _Track()
                active.append(best)
                tracks.append(best)
            else:
                available.remove(best)
            best.indices.append((frame_index, index))
            if item.get("shape_label"):
                best.votes[item["shape_label"]] += 1

    for track in tracks:
        if not track.votes:
            continue
        label, votes = track.votes.most_common(1)[0]
        agrees = votes >= 3 and votes / track.votes.total() >= 0.70
        for frame_index, detection_index in track.indices:
            item = rows[frame_index]["detections"][detection_index]
            shape_label = item.get("shape_label")
            if agrees and (shape_label is None or shape_label == label):
                _apply_direction(item, label, item.get("shape_box"))
            elif shape_label:
                _apply_direction(item, shape_label, item.get("shape_box"))
