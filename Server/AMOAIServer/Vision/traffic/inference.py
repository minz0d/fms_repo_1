"""Run both traffic-rule detectors on the same decoded image."""

import json
import math
from pathlib import Path

import cv2
import numpy as np

MODELS = Path("/models")
SIGN_LIMITS = {"Speed Limit 30": 30, "Speed Limit 50": 50}
SIGNAL_SLOTS = {
    "vehicle_signal": (
        ("red", 0.23, 0.50),
        ("yellow", 0.50, 0.50),
        ("green", 0.77, 0.50),
    ),
    "pedestrian_signal": (("red", 0.50, 0.30), ("green", 0.50, 0.68)),
}


def decode_jpeg(jpeg):
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Cannot decode the JPEG frame")
    return image


def square_crop(image, box, size=160):
    height, width = image.shape[:2]
    x1, y1, x2, y2 = box
    if x2 <= x1 or y2 <= y1:
        return None
    margin = 0.1 * max(x2 - x1, y2 - y1)
    left, top = max(0, math.floor(x1 - margin)), max(0, math.floor(y1 - margin))
    right, bottom = (
        min(width, math.ceil(x2 + margin)),
        min(height, math.ceil(y2 + margin)),
    )
    if left >= right or top >= bottom:
        return None
    crop = image[top:bottom, left:right]
    crop_h, crop_w = crop.shape[:2]
    side = max(crop_h, crop_w)
    vertical, horizontal = side - crop_h, side - crop_w
    square = cv2.copyMakeBorder(
        crop,
        vertical // 2,
        vertical - vertical // 2,
        horizontal // 2,
        horizontal - horizontal // 2,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )
    interpolation = cv2.INTER_AREA if side > size else cv2.INTER_LINEAR
    return cv2.resize(square, (size, size), interpolation=interpolation)


def lamp_state(crop, signal_type, thresholds):
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape
    slots = SIGNAL_SLOTS[signal_type]
    scores = []
    for _, x, y in slots:
        roi = gray[
            round(height * (y - 0.11)) : round(height * (y + 0.11)),
            round(width * (x - 0.10)) : round(width * (x + 0.10)),
        ]
        pixels = roi.ravel()
        tail = max(1, len(pixels) // 12)
        scores.append(np.partition(pixels, len(pixels) - tail)[-tail:].mean())
    order = np.argsort(scores)
    winner = order[-1]
    peak = scores[winner]
    margin = peak - scores[order[-2]]
    on, gap = thresholds[signal_type]
    if peak <= on - 5:
        return "off"
    if peak >= on and margin >= gap:
        return slots[winner][0]
    return "unknown"


def load_detector(path):
    import torch
    from ultralytics import YOLO

    if not path.is_file():
        raise FileNotFoundError(f"{path} is missing. Check AMO_TRAFFIC_MODELS_DIR.")
    cv2.setNumThreads(1)
    torch.set_num_threads(min(4, torch.get_num_threads()))
    return YOLO(str(path))


class SignalDetector:
    def __init__(self, models_dir=MODELS):
        models_dir = Path(models_dir)
        self.model = load_detector(models_dir / "v2-best-epoch-010.pt")
        self.thresholds = json.loads(
            (models_dir / "signal_thresholds.json").read_text(encoding="utf-8")
        )["thresholds"]
        if (
            self.model.task != "detect"
            or set(self.model.names.values()) != SIGNAL_SLOTS.keys()
        ):
            raise ValueError("Unexpected classes in the signal checkpoint")

    def infer_frame(self, image):
        (result,) = self.model.predict(
            image, imgsz=640, conf=0.30, device="cpu", verbose=False
        )
        signals = []
        for box, class_id, confidence in detections(result):
            signal_type = result.names[class_id]
            crop = square_crop(image, box)
            if crop is not None:
                signals.append(
                    {
                        "type": signal_type,
                        "state": lamp_state(crop, signal_type, self.thresholds),
                        "box": list(map(round, box)),
                        "box_confidence": confidence,
                    }
                )
        return signals


class SpeedSignDetector:
    def __init__(self, models_dir=MODELS):
        self.model = load_detector(Path(models_dir) / "yolov8s-best.pt")
        self.speed_classes = [
            index for index, name in self.model.names.items() if name in SIGN_LIMITS
        ]
        if (
            self.model.task != "detect"
            or {self.model.names[i] for i in self.speed_classes} != SIGN_LIMITS.keys()
        ):
            raise ValueError("Unexpected classes in the speed-sign checkpoint")

    def infer_frame(self, image):
        (result,) = self.model.predict(
            image,
            imgsz=640,
            conf=0.85,
            classes=self.speed_classes,
            device="cpu",
            verbose=False,
        )
        if result.boxes.cls.unique().numel() > 1:
            result = result[result.boxes.conf.argmax().item()]
        return [
            {
                "limit_kmh": SIGN_LIMITS[result.names[class_id]],
                "box": list(map(round, box)),
                "confidence": confidence,
            }
            for box, class_id, confidence in detections(result)
        ]


def detections(result):
    return zip(
        result.boxes.xyxy.tolist(),
        result.boxes.cls.int().tolist(),
        result.boxes.conf.tolist(),
    )
