"""Confirm repeated detections and fill short gaps in an offline video."""

from collections import Counter
from dataclasses import dataclass

import cv2
from ultralytics.utils.plotting import Annotator

from annotated_video import save_annotated_video


MIN_OBSERVATIONS = 3
MAX_MISSING_FRAMES = 2
MIN_OVERLAP = 0.25


@dataclass(frozen=True)
class Detection:
    box: tuple[float, float, float, float]
    label: str
    interpolated: bool = False


def intersection_over_union(first, second):
    ax1, ay1, ax2, ay2 = first
    bx1, by1, bx2, by2 = second
    width = max(0, min(ax2, bx2) - max(ax1, bx1))
    height = max(0, min(ay2, by2) - max(ay1, by1))
    intersection = width * height
    if intersection == 0:
        return 0.0
    union = (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - intersection
    return intersection / union


def associate_detections(frames):
    tracks = []
    active = []
    for frame_index, detections in enumerate(frames):
        active = [track for track in active if frame_index - track[-1][0] <= MAX_MISSING_FRAMES + 1]
        candidates = []
        for track_index, track in enumerate(active):
            previous = track[-1][1]
            for detection_index, detection in enumerate(detections):
                if previous.label != detection.label:
                    continue
                overlap = intersection_over_union(previous.box, detection.box)
                if overlap >= MIN_OVERLAP:
                    candidates.append((overlap, track_index, detection_index))

        matched_tracks = set()
        matched_detections = set()
        for _, track_index, detection_index in sorted(candidates, reverse=True):
            if track_index in matched_tracks or detection_index in matched_detections:
                continue
            active[track_index].append((frame_index, detections[detection_index]))
            matched_tracks.add(track_index)
            matched_detections.add(detection_index)

        for detection_index, detection in enumerate(detections):
            if detection_index not in matched_detections:
                track = [(frame_index, detection)]
                tracks.append(track)
                active.append(track)
    return tracks


def stabilize_detections(frames):
    confirmed = [track for track in associate_detections(frames) if len(track) >= MIN_OBSERVATIONS]
    review_frames = [[] for _ in frames]
    for track in confirmed:
        for frame_index, detection in track:
            review_frames[frame_index].append(detection)

    for track in confirmed:
        for (start, before), (end, after) in zip(track, track[1:]):
            for frame_index in range(start + 1, end):
                weight = (frame_index - start) / (end - start)
                box = tuple(a + (b - a) * weight for a, b in zip(before.box, after.box))
                if any(
                    not item.interpolated and intersection_over_union(box, item.box) >= 0.5
                    for item in review_frames[frame_index]
                ):
                    continue
                review_frames[frame_index].append(Detection(box, before.label, interpolated=True))
    return review_frames


def annotated_frames(source, detections_by_frame, styles):
    video = cv2.VideoCapture(str(source))
    try:
        for detections in detections_by_frame:
            success, frame = video.read()
            if not success:
                raise OSError(f"Could not replay frame from {source}")
            annotator = Annotator(frame, line_width=2)
            for detection in detections:
                caption, color = styles.get(detection.label, (detection.label, (210, 85, 20)))
                if detection.interpolated:
                    caption += " *"
                annotator.box_label(tuple(map(round, detection.box)), caption, color=color)
            yield annotator.result(), [detection.label for detection in detections]

        if video.read()[0]:
            raise OSError(f"Detection and replay frame counts differ for {source}")
    finally:
        video.release()


def save_stabilized_video(source, output_dir, detections_by_frame, styles=None):
    raw_frames = list(detections_by_frame)
    review_frames = stabilize_detections(raw_frames)
    for label in sorted({item.label for frame in raw_frames for item in frame}):
        raw = [any(item.label == label for item in frame) for frame in raw_frames]
        review = [any(item.label == label for item in frame) for frame in review_frames]
        raw_runs = sum(current and not previous for previous, current in zip([False] + raw, raw))
        review_runs = sum(current and not previous for previous, current in zip([False] + review, review))
        print(f"{label}: raw_frames={sum(raw)} raw_runs={raw_runs} "
              f"review_frames={sum(review)} review_runs={review_runs}")

    interpolated = Counter(
        item.label for frame in review_frames for item in frame if item.interpolated
    )
    print(f"interpolated_boxes={dict(sorted(interpolated.items()))}")
    save_annotated_video(
        source, output_dir, annotated_frames(source, review_frames, styles or {}),
        suffix="_stabilized",
    )
