#!/usr/bin/env python3
"""Collect annotated-by-session JPEG samples from the Pinky camera."""

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import sys
from threading import Thread
from time import monotonic


HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parents[1]))

from pinky_camera import LiveFrames, open_camera, stop_process


WINDOW = "Pinky e10b traffic signal dataset"
PEDESTRIAN = "pedestrian_signal"
VEHICLE = "vehicle_signal"
SCENES = {"1": (PEDESTRIAN,), "2": (VEHICLE,), "3": (PEDESTRIAN, VEHICLE), "0": ()}
SCENE_FOLDERS = {"1": PEDESTRIAN, "2": VEHICLE, "3": "both", "0": "background_only"}
EDIT_PROMPTS = {
    "d": "Distance m (both: pedestrian,vehicle; e.g. 0.6,0.8)",
    "b": "Background tag (e.g. map_crossing or white_wall)",
    "p": "Pedestrian state (e.g. walk, stop, off, unknown)",
    "v": "Vehicle state (e.g. red, yellow, green, off, unknown)",
}


def parse_distances(value, targets):
    if not targets:
        raise ValueError("Select a scene with a signal first.")
    try:
        distances = [float(part) for part in value.split(",")]
    except ValueError as exc:
        raise ValueError("Enter meters using numbers and a decimal point.") from exc
    if not all(math.isfinite(distance) and distance > 0 for distance in distances):
        raise ValueError("Each distance must be greater than zero.")
    if len(distances) == 1:
        distances *= len(targets)
    if len(distances) != len(targets):
        raise ValueError("Enter one shared distance or one per visible signal.")
    return dict(zip(targets, distances))


class Scene:
    def __init__(self):
        self.kind = None
        self.background = None
        self.distances = {}
        self.states = {}
        self.editing = None
        self.entry = ""
        self.message = "Select 1, 2, 3 or 0 to start."

    @property
    def targets(self):
        return SCENES.get(self.kind, ())

    def select(self, kind):
        if kind != self.kind:
            self.kind = kind
            self.distances.clear()
            self.states.clear()

    def handle_key(self, key):
        if self.editing is not None:
            if key in (10, 13):
                self.finish_edit()
            elif key == 27:
                self.editing = None
            elif key in (8, 127):
                self.entry = self.entry[:-1]
            elif 32 <= key <= 126 and len(self.entry) < 36:
                self.entry += chr(key)
            else:
                return False
            return True

        char = chr(key).lower()
        if char in SCENES:
            self.select(char)
            self.message = ("Set background and distance before saving." if self.targets
                            else "Set background before saving.")
        elif char in EDIT_PROMPTS:
            if (char == "d" and not self.targets
                    or char == "p" and PEDESTRIAN not in self.targets
                    or char == "v" and VEHICLE not in self.targets):
                self.message = "Choose a scene with that signal first."
            else:
                self.editing = char
                self.entry = ""
                self.message = ""
        else:
            return False
        return True

    def finish_edit(self):
        field, value = self.editing, self.entry.strip().lower()
        self.editing = None
        try:
            if field == "d":
                self.distances = parse_distances(value, self.targets)
            elif not re.fullmatch(r"[a-z0-9_-]{1,24}", value):
                raise ValueError("Use up to 24 letters, digits, underscores or hyphens.")
            elif field == "b":
                self.background = value
            else:
                self.states[{"p": PEDESTRIAN, "v": VEHICLE}[field]] = value
        except ValueError as exc:
            self.message = str(exc)
        else:
            self.message = "Settings updated."

    def validate(self, *, require_conditions):
        if self.kind is None:
            raise ValueError("Select a scene with 1, 2, 3 or 0 first.")
        if not require_conditions:
            return
        if self.background is None:
            raise ValueError("Press B and enter the background before saving.")
        if set(self.distances) != set(self.targets):
            raise ValueError("Press D and enter the measured distance before saving.")


def save_sample(raw_root, session_id, jpeg, frame, scene, *, require_conditions=True):
    scene.validate(require_conditions=require_conditions)
    session = raw_root / SCENE_FOLDERS[scene.kind] / session_id
    stamp = datetime.now(timezone.utc)
    stem = f"{stamp:%Y%m%dT%H%M%S_%fZ}"
    image = session / "images" / f"{stem}.jpg"
    record = session / "metadata" / f"{stem}.json"
    image.parent.mkdir(parents=True, exist_ok=True)
    record.parent.mkdir(parents=True, exist_ok=True)
    height, width = frame.shape[:2]
    metadata = {
        "image": f"images/{image.name}",
        "capture_session": session_id,
        "camera": "pinky_e10b",
        "saved_at_utc": stamp.isoformat(),
        "rotation_degrees": 180,
        "resolution_px": {"width": width, "height": height},
        "target_types": list(scene.targets),
        "tape_distances_m": scene.distances,
        "background": scene.background,
        "signal_states": {target: scene.states.get(target) for target in scene.targets},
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
    print(f"Saved {image}", flush=True)
    return image


def draw_preview(frame, scene, saved, recording):
    import cv2

    group_name = SCENE_FOLDERS.get(scene.kind, "--").replace("_", " ")
    scene_keys = "1 pedestrian   2 vehicle   3 both   0 no signal"
    if recording is None:
        distances = " ".join(f"{target.split('_')[0]} {value:g}m"
                             for target, value in scene.distances.items()) or "--"
        states = " ".join(f"{target.split('_')[0]}={value}"
                          for target, value in scene.states.items()) or "--"
        lines = [
            f"Scene: {group_name} | Background: {scene.background or '--'} | Saved: {saved}",
            f"Tape: {distances} | Signal state: {states}",
            scene_keys,
            "D distance   B background   P/V state (optional)   S save   Q quit",
        ]
        if scene.editing is not None:
            lines.extend((EDIT_PROMPTS[scene.editing], f"{scene.entry}_  Enter: apply  Esc: cancel"))
        else:
            lines.append(scene.message)
    else:
        status = "REC" if recording else "PAUSED"
        lines = [
            f"{status} | Scene: {group_name} | Saved in this scene: {saved}",
            scene_keys,
            "Space start / pause auto capture   Q quit",
            scene.message,
        ]
    height = 144 if recording is None else 100
    output = cv2.copyMakeBorder(frame, 0, height, 0, 0, cv2.BORDER_CONSTANT, value=(23, 23, 23))
    for index, line in enumerate(lines):
        color = (90, 100, 250) if recording and index == 0 else (238, 238, 238)
        cv2.putText(output, line, (9, frame.shape[0] + 20 + 22 * index),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.43, color, 1, cv2.LINE_AA)
    return output


def collect(host, output, scene_key, manual):
    import cv2
    import numpy as np

    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("Run this from the Ubuntu desktop terminal.")
    session_id = datetime.now(timezone.utc).strftime("e10b_%Y%m%dT%H%M%S_%fZ")
    print(f"Connecting to e10b. Capture root: {output} | Session: {session_id}", flush=True)
    scene, source = Scene(), LiveFrames()
    if scene_key is not None:
        scene.select(scene_key)
        scene.message = "Press Space to start automatic capture." if not manual else "Set the capture conditions."
    recording = False
    scene_counts = dict.fromkeys(SCENES, 0)
    shown_jpeg = last_saved = frame = None
    arrived = 0.0
    saved = 0
    dirty = True
    with open_camera(host, 640, 480, fps=30) as (camera, frames):
        reader = Thread(target=source.read_camera, args=(camera, frames), daemon=True)
        reader.start()
        try:
            while True:
                with source.changed:
                    if source.error:
                        raise RuntimeError(source.error)
                    jpeg = source.latest
                if jpeg is not None and jpeg is not shown_jpeg:
                    decoded = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if decoded is not None:
                        first_frame = shown_jpeg is None
                        shown_jpeg, frame, arrived = jpeg, decoded, monotonic()
                        if recording:
                            try:
                                save_sample(output, session_id, jpeg, frame, scene, require_conditions=False)
                                scene_counts[scene.kind] += 1
                            except (OSError, ValueError) as exc:
                                recording = False
                                scene.message = f"Paused: {exc}"
                        dirty = True
                        if first_frame:
                            print("Dataset capture window is showing live camera frames.", flush=True)
                if dirty and frame is not None:
                    count = saved if manual else scene_counts.get(scene.kind, 0)
                    state = None if manual else recording
                    cv2.imshow(WINDOW, draw_preview(frame, scene, count, state))
                    dirty = False
                key = cv2.waitKey(20) & 0xff
                if frame is not None and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    return
                if scene.editing is None:
                    if key in (ord("q"), ord("Q"), 27):
                        return
                    if not manual:
                        char = chr(key)
                        if char in SCENES and char != scene.kind:
                            recording = False
                            scene.select(char)
                            scene.message = "Press Space to start automatic capture."
                            dirty = True
                        elif char == " ":
                            if scene.kind is None:
                                scene.message = "Select 1, 2, 3 or 0 first."
                            else:
                                recording = not recording
                                scene.message = "Saving new frames." if recording else "Capture paused."
                            dirty = True
                        continue
                    if key in (ord("s"), ord("S")):
                        try:
                            if frame is None or monotonic() - arrived > 2:
                                raise ValueError("Waiting for a fresh camera frame.")
                            if shown_jpeg is last_saved:
                                raise ValueError("Wait for the next frame before saving again.")
                            image = save_sample(output, session_id, shown_jpeg, frame, scene)
                            scene.message = f"Saved {image.name}"
                            saved += 1
                            last_saved = shown_jpeg
                        except (OSError, ValueError) as exc:
                            scene.message = f"{exc}"
                        dirty = True
                        continue
                dirty = scene.handle_key(key)
        finally:
            source.close()
            stop_process(camera)
            reader.join(timeout=1)
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="pinky@192.168.4.1", help="Pinky SSH user and address")
    parser.add_argument("--out", type=Path, default=HERE / "data" / "raw", help="Capture root")
    parser.add_argument("--scene", choices=tuple(SCENE_FOLDERS.values()), help="Preselect a scene")
    parser.add_argument("--manual", action="store_true", help="Save individual frames with capture conditions")
    args = parser.parse_args()
    scene_keys = {folder: key for key, folder in SCENE_FOLDERS.items()}
    try:
        collect(args.host, args.out, scene_keys.get(args.scene), args.manual)
    except KeyboardInterrupt:
        return 0
    except (ImportError, OSError, RuntimeError) as exc:
        print(f"Pinky dataset capture: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
