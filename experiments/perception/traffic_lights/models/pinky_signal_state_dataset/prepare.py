#!/usr/bin/env python3
"""Crop checked signal types from one labeled capture session for classification."""

import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import re


HERE = Path(__file__).resolve().parent
DETECTOR = HERE.parents[1] / "checkpoints/v1-detector.pt"
SPLITS = ("train", "val", "test")
STATES = {
    "vehicle_signal": {"red": "red", "yellow": "yellow", "green": "green", "off": "off"},
    "pedestrian_signal": {"red": "red", "stop": "red", "green": "green", "walk": "green", "off": "off"},
}


def square_crop(image, box, size=160):
    import cv2

    height, width = image.shape[:2]
    x1, y1, x2, y2 = box
    if x2 <= x1 or y2 <= y1:
        return None
    margin = 0.1 * max(x2 - x1, y2 - y1)
    left, top = max(0, math.floor(x1 - margin)), max(0, math.floor(y1 - margin))
    right, bottom = min(width, math.ceil(x2 + margin)), min(height, math.ceil(y2 + margin))
    if left >= right or top >= bottom:
        return None
    crop = image[top:bottom, left:right]
    crop_h, crop_w = crop.shape[:2]
    side = max(crop_h, crop_w)
    v, h = side - crop_h, side - crop_w
    square = cv2.copyMakeBorder(crop, v // 2, v - v // 2, h // 2, h - h // 2,
                               cv2.BORDER_CONSTANT, value=(114, 114, 114))
    interpolation = cv2.INTER_AREA if side > size else cv2.INTER_LINEAR
    return cv2.resize(square, (size, size), interpolation=interpolation)


def candidates(result):
    by_type = defaultdict(list)
    if result.boxes is not None:
        for cls, box in zip(result.boxes.cls.tolist(), result.boxes.xyxy.tolist()):
            by_type[result.names[int(cls)]].append(box)
    return by_type


def prepare(records, detector, session, output):
    import cv2

    counts = Counter()
    for path in records:
        meta = json.loads(path.read_text(encoding="utf-8"))
        states = meta.get("signal_states", {})
        targets = [target for target in meta.get("target_types", []) if target in STATES]
        labels = {target: STATES[target].get(states.get(target)) for target in targets}
        counts["state_missing_or_unknown"] += sum(state is None for state in labels.values())
        if not any(labels.values()):
            continue
        image_path = path.parent.parent / "images" / f"{path.stem}.jpg"
        image = cv2.imread(str(image_path))
        if image is None:
            print(f"읽을 수 없는 원본: {image_path}")
            counts["unreadable"] += 1
            continue

        result, = detector.predict(image, imgsz=640, conf=0.25, verbose=False)
        boxes_by_type = candidates(result)
        for target, state in labels.items():
            if state is None:
                continue
            boxes = boxes_by_type[target]
            if len(boxes) != 1:
                print(f"검출 후보 {len(boxes)}개로 건너뜀: {image_path.name} {target}")
                counts["missing_or_ambiguous_box"] += 1
                continue

            name = f"{session}__{path.stem}__{target}.png"
            if any(output.glob(f"*/{name}")):
                counts["already_present"] += 1
                continue
            crop = square_crop(image, boxes[0])
            if crop is None:
                counts["invalid_box"] += 1
                continue
            destination = output / state / name
            destination.parent.mkdir(parents=True, exist_ok=True)
            if not cv2.imwrite(str(destination), crop):
                raise OSError(f"크롭 저장 실패: {destination}")
            counts[state] += 1
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", required=True, help="Capture session folder, such as e10b_...")
    parser.add_argument("--split", required=True, choices=SPLITS)
    parser.add_argument("--weights", type=Path, default=DETECTOR, help="Existing two-class signal detector")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_-]+", args.session):
        parser.error("--session은 촬영 회차 폴더 이름을 지정하세요.")

    raw = HERE / "data/raw"
    root = HERE / "data/classify"
    records = sorted(raw.glob(f"*/{args.session}/metadata/*.json"))
    if not records:
        parser.error(f"촬영 회차를 찾을 수 없습니다: {raw}/*/{args.session}")
    for other in SPLITS:
        if other != args.split and any((root / other).glob(f"*/{args.session}__*.png")):
            parser.error(f"같은 회차의 일부가 이미 {other}에 있습니다: {args.session}")
    if not args.weights.is_file():
        parser.error(f"신호등 검출 가중치를 찾을 수 없습니다: {args.weights}")

    from ultralytics import YOLO

    detector = YOLO(str(args.weights))
    if detector.task != "detect" or not set(STATES).issubset(detector.names.values()):
        parser.error("pedestrian_signal과 vehicle_signal을 검출하는 가중치가 필요합니다.")
    output = root / args.split
    counts = prepare(records, detector, args.session, output)
    print(f"{len(records)}개 원본 확인. 저장 위치: {output}")
    print(" | ".join(f"{key}={counts[key]}" for key in (
        "red", "yellow", "green", "off", "state_missing_or_unknown",
        "missing_or_ambiguous_box", "unreadable", "invalid_box", "already_present",
    )))
    print("저장된 크롭을 열어 올바른 모형과 실제 점등 상태가 맞는지 검수하세요.")


if __name__ == "__main__":
    main()

