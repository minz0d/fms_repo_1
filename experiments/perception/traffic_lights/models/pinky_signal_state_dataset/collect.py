#!/usr/bin/env python3
"""Record seven Pinky traffic-signal conditions selected with number keys."""

import argparse
from collections import deque
from datetime import datetime, timezone
import json
import os
import re
from pathlib import Path
import sys
from threading import Thread
from time import monotonic


HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parents[1]))

from pinky_camera import LiveFrames, open_camera, stop_process


DEFAULT_FPS = 30
KEYS = {
    "1": ("pedestrian_signal", "red"),
    "2": ("pedestrian_signal", "green"),
    "3": ("vehicle_signal", "red"),
    "4": ("vehicle_signal", "yellow"),
    "5": ("vehicle_signal", "green"),
    "6": ("pedestrian_signal", "off"),
    "7": ("vehicle_signal", "off"),
}


def save_sample(root, session, jpeg, frame, label, camera_id):
    target, state = label
    stamp = datetime.now(timezone.utc)
    stem = f"{state}_{stamp:%Y%m%dT%H%M%S_%fZ}"
    session_dir = root / target / session
    image = session_dir / "images" / f"{stem}.jpg"
    record = session_dir / "metadata" / f"{stem}.json"
    image.parent.mkdir(parents=True, exist_ok=True)
    record.parent.mkdir(parents=True, exist_ok=True)
    height, width = frame.shape[:2]
    metadata = {
        "image": f"images/{image.name}",
        "capture_session": session,
        "camera": f"pinky_{camera_id}",
        "saved_at_utc": stamp.isoformat(),
        "rotation_degrees": 180,
        "resolution_px": {"width": width, "height": height},
        "target_types": [target],
        "signal_states": {target: state},
    }
    image_temp = image.with_suffix(".jpg.part")
    record_temp = record.with_suffix(".json.part")
    try:
        image_temp.write_bytes(jpeg)
        record_temp.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        image_temp.replace(image)
        record_temp.replace(record)
    except OSError:
        for path in (image_temp, record_temp, image):
            path.unlink(missing_ok=True)
        raise
    return image


def preview(frame, selected, recording, count, saved_fps, fps, status):
    import cv2

    view = cv2.copyMakeBorder(frame, 0, 98, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25))
    height = frame.shape[0]
    label = "Select 1-7" if selected is None else " ".join(KEYS[selected]).replace("_signal", "")
    hint = "REC" if recording else "PAUSED"
    lines = (
        "1 Ped red  |  2 Ped green  |  3 Car red  |  4 Car yellow  |  5 Car green",
        "6 Ped off  |  7 Car off   |   Space Start/pause   S Save one   Q Quit",
        f"{hint}   {label}   Saved: {count}   {saved_fps:.1f}/{fps} FPS",
        status,
    )
    for row, line in enumerate(lines):
        color = (85, 110, 255) if recording and row == 2 else (235, 235, 235)
        cv2.putText(view, line, (10, height + 20 + row * 22), cv2.FONT_HERSHEY_SIMPLEX,
                    0.49, color, 1, cv2.LINE_AA)
    return view


def collect(host, root, camera_id="e10b", fps=DEFAULT_FPS):
    import cv2
    import numpy as np

    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("Run this from the Ubuntu desktop terminal.")
    session = datetime.now(timezone.utc).strftime(f"{camera_id}_%Y%m%dT%H%M%S_%fZ")
    window = f"Pinky {camera_id} - Signal State Capture"
    print(f"Capture folder: {root} | Session: {session} | Target: {fps} FPS", flush=True)
    source = LiveFrames()
    counts = dict.fromkeys(KEYS, 0)
    selected = None
    recording = False
    shown_jpeg = last_saved = frame = selection_frame = None
    arrived = 0.0
    recording_generation = 0
    next_save = 0.0
    saved_times = deque(maxlen=fps + 1)
    status = "Choose the signal and its lit or off state."
    redraw = True

    def save(jpeg, image):
        nonlocal last_saved
        path = save_sample(root, session, jpeg, image, KEYS[selected], camera_id)
        counts[selected] += 1
        last_saved = jpeg
        return path

    def read_and_save(camera, frames):
        nonlocal next_save
        try:
            for jpeg in frames:
                with source.changed:
                    if source.closed:
                        return
                    generation = recording_generation
                image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    continue
                now = monotonic()
                with source.changed:
                    if source.closed:
                        return
                    if recording and generation == recording_generation and now >= next_save:
                        save(jpeg, image)
                        saved_times.append(now)
                        next_save = max(next_save + 1 / fps, now)
                    source.latest = (jpeg, image, now)
            source.fail(f"Pinky camera stream ended (SSH exit {camera.wait()}).")
        except (OSError, ValueError, cv2.error) as error:
            source.fail(str(error))

    with open_camera(host, 640, 480, fps=fps) as (camera, frames):
        reader = Thread(target=read_and_save, args=(camera, frames), daemon=True)
        reader.start()
        try:
            while True:
                with source.changed:
                    if source.error:
                        raise RuntimeError(source.error)
                    latest = source.latest
                    count = counts.get(selected, 0)
                    span = saved_times[-1] - saved_times[0] if len(saved_times) > 1 else 0.0
                    saved_fps = (len(saved_times) - 1) / span if span > 0 else 0.0
                if latest is not None and latest[0] is not shown_jpeg:
                    if shown_jpeg is None:
                        print(f"Pinky {camera_id} live camera frame received.", flush=True)
                    shown_jpeg, frame, arrived = latest
                    redraw = True
                if redraw and frame is not None:
                    cv2.imshow(window, preview(frame, selected, recording, count, saved_fps, fps, status))
                    redraw = False

                key = chr(cv2.waitKey(20) & 0xFF).lower()
                if key in ("q", "\x1b") or (
                    frame is not None and cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1
                ):
                    return
                with source.changed:
                    if key in KEYS:
                        selected = key
                        selection_frame = shown_jpeg
                        recording = False
                        recording_generation += 1
                        saved_times.clear()
                        status = "Press Space to start or S to save one frame."
                    elif key == " " and selected is not None:
                        recording = not recording
                        recording_generation += 1
                        next_save = monotonic()
                        saved_times.clear()
                        status = "Saving new frames." if recording else "Paused. Change the light now."
                    elif key == "s" and selected is not None:
                        if frame is None or monotonic() - arrived > 2 or shown_jpeg is selection_frame:
                            status = "Waiting for a fresh camera frame."
                        elif recording or shown_jpeg is last_saved:
                            status = "Automatic capture is active." if recording else "This frame is already saved."
                        else:
                            path = save(shown_jpeg, frame)
                            print(f"Saved {path}", flush=True)
                            status = "Saved one frame."
                    else:
                        continue
                redraw = True
        finally:
            source.close()
            stop_process(camera)
            reader.join(timeout=1)
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="pinky@192.168.4.1", help="SSH address of Pinky")
    parser.add_argument("--camera-id", default="e10b", help="Pinky suffix, for example e039")
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS, help="Target capture and save rate (default: 30)")
    args = parser.parse_args()
    camera_id = args.camera_id.lower().removeprefix("pinky_").removeprefix("pinky-")
    if not re.fullmatch(r"[0-9a-f]{4}", camera_id):
        parser.error("--camera-id must be a four-character Pinky suffix (e.g. e039).")
    if args.fps <= 0:
        parser.error("--fps must be positive.")
    try:
        collect(args.host, HERE / "data" / "raw", camera_id, args.fps)
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, RuntimeError) as error:
        print(f"Pinky capture: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

