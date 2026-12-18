"""Detect and classify horizontal traffic lights in photos and videos."""

import argparse
from pathlib import Path

import cv2
from PIL import Image
from ultralytics import YOLO
from ultralytics.utils.plotting import Annotator

from annotated_video import is_video, save_annotated_video
from predict_traffic_light import classify_signal, load_classifier
from stabilized_video import Detection, save_stabilized_video


MIN_HORIZONTAL_ASPECT_RATIO = 1.5


def traffic_detections(result, classifier):
    frame = result.orig_img
    height, width = frame.shape[:2]

    for box, confidence in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist()):
        left, top, right, bottom = map(round, box)
        left, top = max(0, left), max(0, top)
        right, bottom = min(width, right), min(height, bottom)
        # The AI Hub classifier was trained on horizontal vehicle signals.
        if bottom <= top or right - left < MIN_HORIZONTAL_ASPECT_RATIO * (bottom - top):
            continue

        crop = Image.fromarray(cv2.cvtColor(frame[top:bottom, left:right], cv2.COLOR_BGR2RGB))
        state, score = classify_signal(classifier, crop)
        yield (left, top, right, bottom), state, score, confidence


def annotate_traffic_lights(result, classifier):
    annotator = Annotator(result.orig_img.copy())
    detections = []
    for box, state, score, confidence in traffic_detections(result, classifier):
        annotator.box_label(box, f"{state} {score:.2f}", color=(210, 85, 20))
        detections.append((state, score, confidence))

    return annotator.result(), detections


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("/inputs/traffic_lights"))
    parser.add_argument("--detector", type=Path, default=Path("/models/traffic_lights/yolo11n.pt"))
    parser.add_argument("--checkpoint", type=Path, default=Path("/models/traffic_lights/aihub188_mobilenetv2.ckpt"))
    parser.add_argument("--output", type=Path, default=Path("/outputs/traffic_lights"))
    parser.add_argument("--stabilize", action="store_true", help="Confirm labels across video frames")
    args = parser.parse_args()
    video = is_video(args.source)
    if args.stabilize and not video:
        parser.error("--stabilize requires a single video file")

    detector = YOLO(args.detector)
    traffic_light_classes = [index for index, name in detector.names.items() if name == "traffic light"]
    if not traffic_light_classes:
        parser.error("the detector must contain a traffic light class")
    classifier = load_classifier(args.checkpoint)
    args.output.mkdir(parents=True, exist_ok=True)

    predictions = detector.predict(
        args.source, classes=traffic_light_classes, conf=0.25, imgsz=960,
        device="cpu", stream=True, verbose=False,
    )
    if args.stabilize:
        detections = (
            [Detection(box, state) for box, state, _, _ in traffic_detections(result, classifier)]
            for result in predictions
        )
        save_stabilized_video(args.source, args.output, detections)
        return

    if video:
        annotations = (annotate_traffic_lights(result, classifier) for result in predictions)
        frames = ((frame, [state for state, _, _ in detections]) for frame, detections in annotations)
        save_annotated_video(args.source, args.output, frames)
        return

    for result in predictions:
        source = Path(result.path)
        destination = args.output / f"{source.stem}_detected{source.suffix.lower()}"
        annotated, detections = annotate_traffic_lights(result, classifier)
        if not cv2.imwrite(str(destination), annotated):
            raise OSError(f"Could not save result to {destination}")
        summary = " | ".join(
            f"{state} state_score={score:.4f}, box_score={confidence:.4f}"
            for state, score, confidence in detections
        ) or "no horizontal traffic light detected"
        print(f"{source.name}: {summary} -> {destination}")


if __name__ == "__main__":
    main()
