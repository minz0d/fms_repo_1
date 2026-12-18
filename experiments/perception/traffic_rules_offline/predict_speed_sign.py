"""Save YOLO bounding boxes for 30 and 50 speed-limit signs."""

import argparse
from pathlib import Path

from ultralytics import YOLO
from ultralytics.utils.plotting import colors

from annotated_video import is_video, save_annotated_video
from stabilized_video import Detection, save_stabilized_video


SPEED_LABELS = {"Speed Limit 30", "Speed Limit 50"}


def speed_detections(result):
    return [
        Detection(tuple(box), result.names[int(class_id)])
        for box, class_id in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist())
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("/inputs/speed_signs"))
    parser.add_argument("--model", type=Path, default=Path("/models/speed_signs/yolov8s-best.pt"))
    parser.add_argument("--output", type=Path, default=Path("/outputs/speed_signs"))
    parser.add_argument("--imgsz", type=int, default=640, help="YOLO inference image size")
    parser.add_argument("--stabilize", action="store_true", help="Confirm labels across video frames")
    args = parser.parse_args()
    if args.imgsz <= 0:
        parser.error("--imgsz must be positive")
    video = is_video(args.source)
    if args.stabilize and not video:
        parser.error("--stabilize requires a single video file")

    model = YOLO(args.model)
    speed_classes = [index for index, name in model.names.items() if name in SPEED_LABELS]
    if len(speed_classes) != len(SPEED_LABELS):
        parser.error("the checkpoint must contain both Speed Limit 30 and Speed Limit 50")

    args.output.mkdir(parents=True, exist_ok=True)
    predictions = model.predict(
        args.source, classes=speed_classes, conf=0.25, imgsz=args.imgsz,
        device="cpu", stream=True, verbose=False,
    )
    if args.stabilize:
        styles = {
            name: (f"{name.removeprefix('Speed Limit ')} km/h", colors(index, True))
            for index, name in model.names.items() if name in SPEED_LABELS
        }
        save_stabilized_video(args.source, args.output, map(speed_detections, predictions), styles)
        return

    if video:
        frames = (
            (result.plot(), [result.names[int(class_id)] for class_id in result.boxes.cls])
            for result in predictions
        )
        save_annotated_video(args.source, args.output, frames)
        return

    for result in predictions:
        source = Path(result.path)
        destination = args.output / f"{source.stem}_detected{source.suffix.lower()}"
        result.save(filename=str(destination))

        detections = [
            f"{result.names[int(class_id)]} confidence={float(score):.4f}"
            for class_id, score in zip(result.boxes.cls, result.boxes.conf)
        ]
        print(f"{source.name}: {', '.join(detections) or 'no 30/50 sign detected'} -> {destination}")


if __name__ == "__main__":
    main()
