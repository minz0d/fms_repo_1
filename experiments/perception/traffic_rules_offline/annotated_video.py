"""Write a video from annotated frames and report which labels appeared."""

from collections import Counter
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
from ultralytics.data.utils import VID_FORMATS


def is_video(path):
    return path.is_file() and path.suffix.lower().lstrip(".") in VID_FORMATS


def save_annotated_video(source, output_dir, frames, *, suffix="_detected"):
    capture = cv2.VideoCapture(str(source))
    try:
        fps = capture.get(cv2.CAP_PROP_FPS)
        if not capture.isOpened() or not math.isfinite(fps) or fps <= 0:
            raise OSError(f"Could not read video frame rate: {source}")
    finally:
        capture.release()

    destination = output_dir / f"{source.stem}{suffix}.mp4"
    total_frames = 0
    detected_frames = 0
    label_frames = Counter()
    with TemporaryDirectory(dir=output_dir) as temp_dir:
        temporary_video = Path(temp_dir) / destination.name
        writer = None
        try:
            for frame, labels in frames:
                height, width = frame.shape[:2]
                if width % 2 or height % 2:
                    frame = cv2.copyMakeBorder(
                        frame, 0, height % 2, 0, width % 2, cv2.BORDER_CONSTANT,
                    )
                if writer is None:
                    height, width = frame.shape[:2]
                    writer = cv2.VideoWriter(
                        str(temporary_video), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height),
                    )
                    if not writer.isOpened():
                        raise OSError(f"Could not open video output: {destination}")
                writer.write(frame)
                total_frames += 1
                if labels:
                    detected_frames += 1
                    label_frames.update(set(labels))
        finally:
            if writer is not None:
                writer.release()

        if not total_frames:
            raise ValueError(f"No readable video frames: {source}")
        temporary_video.replace(destination)

    labels = ", ".join(f"{label}={count}" for label, count in sorted(label_frames.items()))
    print(f"{source.name}: frames={total_frames} detected_frames={detected_frames} "
          f"label_frames=[{labels}] -> {destination}")
