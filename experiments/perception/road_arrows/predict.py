"""Detect painted direction arrows in images and videos."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import cv2
import torch
from ultralytics import YOLO
from shape_verify import ShapeVerifier, verify_frame, verify_video_directions


CLASS_NAMES = {
    "left arrow": "left",
    "right arrow": "right",
    "straight arrow": "straight",
    "forward arrow": "straight",
    "straight left arrow": "straight_left",
    "forward arrow left": "straight_left",
    "straight right arrow": "straight_right",
    "forward arrow right": "straight_right",
}
IMAGE_TYPES = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}
VIDEO_TYPES = {".mp4", ".mov", ".avi", ".mkv"}


def canonical_name(name):
    return CLASS_NAMES.get(name.lower().replace("_", " ").replace("-", "").strip())


class ArrowDetector:
    def __init__(self, weights, conf, image_size):
        self.model = YOLO(weights)
        self.classes = {
            index: label
            for index, name in self.model.names.items()
            if (label := canonical_name(name)) is not None
        }
        if not self.classes:
            raise ValueError(f"No road arrow classes in {weights}")
        self.conf = conf
        self.image_size = image_size

    def detect(self, frame):
        sample = self.model.predict(
            frame, conf=self.conf, imgsz=self.image_size, classes=list(self.classes),
            agnostic_nms=True, device="cpu", verbose=False,
        )[0]
        detections = [
            {
                "label": self.classes[int(class_id)],
                "confidence": round(score, 4),
                "box": [round(value) for value in coords],
            }
            for class_id, score, coords in zip(
                sample.boxes.cls.tolist(), sample.boxes.conf.tolist(), sample.boxes.xyxy.tolist()
            )
        ]
        return detections, sample.speed["inference"]


def annotate(frame, detections):
    height, width = frame.shape[:2]
    scale = max(0.5, width / 2300)
    thickness = max(2, round(width / 640))
    for item in detections:
        x1, y1, x2, y2 = item["box"]
        label = item["label"].replace("_", "+")
        if "raw_label" not in item:
            label = f'{label} {item["confidence"]:.2f}'
        color = (40, 217, 111)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
        (text_width, text_height), baseline = cv2.getTextSize(
            label, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness
        )
        label_x = max(0, min(x1, width - text_width - 12))
        label_y = max(text_height + 8, y1 - baseline - 3)
        cv2.rectangle(frame, (label_x, label_y - text_height - 7),
                      (label_x + text_width + 12, label_y + baseline + 4), color, -1)
        cv2.putText(frame, label, (label_x + 6, label_y),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, (14, 30, 24), thickness, cv2.LINE_AA)
    return frame


def test_image(source, output, detector, verifier):
    frame = cv2.imread(str(source))
    if frame is None:
        raise OSError(f"Cannot open image {source}")
    detections, model_ms = detector.detect(frame)
    rejected = []
    if verifier:
        detections, rejected = verify_frame(frame, detections, verifier)
    target = output / f"{source.stem}_detected.jpg"
    if not cv2.imwrite(str(target), annotate(frame, detections), [cv2.IMWRITE_JPEG_QUALITY, 94]):
        raise OSError(f"Cannot write {target}")
    return {"input": source.name, "detections": detections, "shape_rejected": rejected,
            "inference_ms": round(model_ms, 1)}


def test_video(source, output, detector, verifier):
    cap = cv2.VideoCapture(str(source))
    fps = cap.get(cv2.CAP_PROP_FPS)
    size = tuple(round(cap.get(prop)) for prop in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    if not cap.isOpened() or fps <= 0 or min(size) <= 0:
        cap.release()
        raise OSError(f"Cannot open video {source}")
    rows = []
    start = perf_counter()
    try:
        while True:
            read_ok, frame = cap.read()
            if not read_ok:
                break
            detections, model_ms = detector.detect(frame)
            rejected = []
            if verifier:
                detections, rejected = verify_frame(frame, detections, verifier, video=True)
            rows.append({"frame": len(rows), "time_s": round(len(rows) / fps, 3),
                         "detections": detections, "shape_rejected": rejected,
                         "inference_ms": round(model_ms, 1)})
    finally:
        cap.release()
    if not rows:
        raise OSError(f"No decodable frames in {source}")
    if verifier:
        verify_video_directions(rows)
    save_annotated_video(source, output / f"{source.stem}_detected.mp4", fps, size, rows)
    return {"input": source.name, "fps": fps, "size": size, "frames": len(rows),
            "frames_with_boxes": sum(bool(row["detections"]) for row in rows),
            "processing_s": round(perf_counter() - start, 2), "frames_log": rows}


def save_annotated_video(source, target, fps, size, rows):
    temporary = target.with_name(f".{target.stem}_encoding.mp4")
    cap = cv2.VideoCapture(str(source))
    writer = cv2.VideoWriter(str(temporary), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
    completed = False
    try:
        if not writer.isOpened():
            raise OSError(f"Cannot encode {target}")
        for row in rows:
            ok, frame = cap.read()
            if not ok:
                raise OSError(f"Cannot read frame {row['frame']} from {source}")
            writer.write(annotate(frame, row["detections"]))
        completed = True
    finally:
        cap.release()
        writer.release()
        if not completed:
            temporary.unlink(missing_ok=True)
    temporary.replace(target)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--weights", type=Path, default=Path("/models/ceymo-yolo11s.pt"))
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--verify-shape", action="store_true", help="Check directions and reject plain lines")
    args = parser.parse_args()
    if not 0 < args.conf <= 1 or args.imgsz < 32:
        parser.error("Set --conf in (0, 1] and --imgsz at least 32")
    sources = sorted(args.source.iterdir()) if args.source.is_dir() else [args.source]
    sources = [path for path in sources if path.is_file() and path.suffix.lower() in IMAGE_TYPES | VIDEO_TYPES]
    if not sources:
        parser.error(f"No supported inputs in {args.source}")
    if len({path.stem for path in sources}) != len(sources):
        parser.error("Input filenames must have unique stems")

    cv2.setNumThreads(1)
    torch.set_num_threads(4)
    args.output.mkdir(parents=True, exist_ok=True)
    detector = ArrowDetector(args.weights, args.conf, args.imgsz)
    verifier = ShapeVerifier() if args.verify_shape else None
    for source in sources:
        if source.suffix.lower() in IMAGE_TYPES:
            record = test_image(source, args.output, detector, verifier)
        else:
            record = test_video(source, args.output, detector, verifier)
        context = {"weights": args.weights.name, "confidence_threshold": args.conf,
                   "image_size": args.imgsz, "verify_shape": args.verify_shape, **record}
        (args.output / f"{source.stem}.json").write_text(json.dumps(context, indent=2) + "\n")
        print(source.name, record.get("frames_with_boxes", len(record.get("detections", []))), flush=True)


if __name__ == "__main__":
    main()
