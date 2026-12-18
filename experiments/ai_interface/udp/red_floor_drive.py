"""Use received sign and floor observations to calculate the Pinky speed limit."""

import argparse
import base64
import json
import math
from http.client import HTTPException
from time import monotonic, sleep, time_ns
from urllib.request import urlopen

from common.drive_results import DRIVE_STATE_PATH, MAX_RESULT_BYTES, decode_drive_state
from drive_control_demo import PINKY_SPEEDS, zone_command


DRIVE_URL = "http://127.0.0.1:8082" + DRIVE_STATE_PATH
PREVIEW_URL = "http://127.0.0.1:18082/preview/signs.json"
MAX_AGE_NS = 1_500_000_000
STABLE_SIGN_FRAMES = 3
SIGN_MISS_FRAMES = 3
CLEAR_FLOOR_FRAMES = 3
SPEED_UP_DELAY_SECONDS = 3.0
WINDOW = "Pinky red floor | Q: quit"


class RedZoneTracker:
    def __init__(self):
        self.zone = "unknown"
        self.exit_visible = False
        self.invalidate()

    def invalidate(self):
        self.candidate = None
        self.repeats = 0
        self.exit_visible = False

    def update(self, entry, exit_band):
        next_zone = self.zone
        both_clear = entry == exit_band == "clear"
        if self.zone == "red":
            if exit_band == "red":
                if entry == "clear":
                    self.exit_visible = True
                elif entry == "red":
                    self.exit_visible = False
            if self.exit_visible and both_clear:
                next_zone = "outside"
        elif exit_band == "red":
            next_zone = "red"
        elif entry == "red":
            next_zone = "approach"
        elif self.zone == "unknown" and both_clear:
            next_zone = "outside"

        if next_zone == self.zone:
            self.candidate = None
            self.repeats = 0
        else:
            self.repeats = self.repeats + 1 if next_zone == self.candidate else 1
            self.candidate = next_zone
            if self.repeats >= (3 if next_zone == "outside" else 2):
                self.zone = next_zone
                self.invalidate()
        return self.zone


class RedFloorController:
    def __init__(self):
        self.floor = RedZoneTracker()
        self.invalidate()
        self.active_limit = 50

    def invalidate(self):
        self.floor.invalidate()
        self.active_limit = 30
        self.missed_frames = 0
        self.clear_floor_frames = 0
        self.speed_up_deadline = None
        self.pending_limit = None
        self.fast_sign_frames = 0

    def update(self, reading, requested_speed):
        floor = reading["floor"]
        if floor["entry"] == floor["exit"] == "clear":
            self.clear_floor_frames = min(self.clear_floor_frames + 1, CLEAR_FLOOR_FRAMES)
        else:
            self.clear_floor_frames = 0
        detected = reading["limit_kmh"]
        applied_sign = None
        if detected == 30:
            self.pending_limit = 30
            self.missed_frames = 0
        elif self.pending_limit == 30 or (self.pending_limit == 50 and detected is None):
            self.missed_frames = min(self.missed_frames + 1, SIGN_MISS_FRAMES)
        else:
            self.missed_frames = 0

        sign_gone = self.missed_frames >= SIGN_MISS_FRAMES
        if self.pending_limit == 50 and sign_gone and self.clear_floor_frames >= CLEAR_FLOOR_FRAMES:
            now = monotonic()
            if self.speed_up_deadline is None:
                self.speed_up_deadline = now + SPEED_UP_DELAY_SECONDS
            if now >= self.speed_up_deadline:
                applied_sign = 50
        else:
            self.speed_up_deadline = None
            if self.pending_limit == 30 and sign_gone:
                applied_sign = 30
        if applied_sign is not None:
            self.active_limit = applied_sign
            self.pending_limit = None
            self.missed_frames = 0
            self.speed_up_deadline = None

        # A newly visible 50 can also mark the disappearance of a previous 30.
        self.fast_sign_frames = min(self.fast_sign_frames + 1, STABLE_SIGN_FRAMES) if detected == 50 else 0
        if self.fast_sign_frames == STABLE_SIGN_FRAMES:
            self.pending_limit = 50
            self.missed_frames = 0

        previous_zone = self.floor.zone
        zone = self.floor.update(floor["entry"], floor["exit"])
        transition = None
        if previous_zone in ("unknown", "outside") and zone in ("approach", "red"):
            transition = "enter"
        elif previous_zone == "red" and zone == "outside":
            transition = "exit"

        if floor["entry"] == floor["exit"] and floor["entry"] in ("red", "clear"):
            expected_floor = "red" if self.active_limit == 30 else "clear"
            floor_check = "match" if floor["entry"] == expected_floor else "mismatch"
        else:
            floor_check = "inconclusive"
        return {
            "floor": floor,
            "floor_check": floor_check,
            "pending_limit_kmh": self.pending_limit,
            "transition": transition,
            "applied_sign_kmh": applied_sign,
            **zone_command(zone, requested_speed, 0.0, detected, applied_limit=self.active_limit),
        }


def read_drive_state(url):
    with urlopen(url, timeout=0.6) as response:
        frame_id = response.headers.get("X-Frame-Id", "")
        body = response.read(MAX_RESULT_BYTES + 1)
    frame = bytes.fromhex(frame_id)
    if len(frame) != 16 or frame.hex() != frame_id or len(body) > MAX_RESULT_BYTES:
        raise ValueError("Invalid received drive frame.")
    return frame_id, int.from_bytes(frame[8:], "big"), decode_drive_state(body)


def draw_preview(url, frame_id, command, entry_row, exit_row):
    import cv2
    import numpy as np
    from common.protocol import MAX_IMAGE_BYTES
    from Vision.traffic.floor import band_boxes

    with urlopen(url, timeout=0.35) as response:
        preview = json.loads(response.read(2 * MAX_IMAGE_BYTES + 1))
    if preview["frame_id"] != frame_id:
        return
    jpeg = base64.b64decode(preview["jpeg"], validate=True)
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        return
    for label, box in zip(("entry", "exit"), band_boxes(*image.shape[:2], entry_row, exit_row)):
        left, top, right, bottom = box
        state = command["floor"][label]
        color = (0, 0, 255) if state == "red" else (0, 210, 230)
        cv2.rectangle(image, (left, top), (right, bottom), color, 2)
        cv2.putText(image, f"{label.title()} {state}",
                    (left, top - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color, 1, cv2.LINE_AA)
    status = (
        f"{command['zone']} | sign {command['detected_limit_kmh']} | pending {command['pending_limit_kmh']} | "
        f"limit {command['applied_limit_kmh']} | {command['twist']['linear_x_mps']:.2f} m/s"
    )
    cv2.rectangle(image, (0, 0), (image.shape[1], 32), (25, 25, 25), -1)
    cv2.putText(image, status, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                (255, 255, 255), 1, cv2.LINE_AA)
    cv2.imshow(WINDOW, image)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=DRIVE_URL, help="Control PC's drive-state endpoint.")
    parser.add_argument("--preview-url", default=PREVIEW_URL, help="Paired AI preview for the optional window.")
    parser.add_argument("--entry-row", type=float, default=0.65, help="Overlay position, matching the AI floor setting.")
    parser.add_argument("--exit-row", type=float, default=0.90, help="Overlay position, matching the AI floor setting.")
    parser.add_argument("--speed", type=float, default=PINKY_SPEEDS[50], help="Requested speed in m/s.")
    parser.add_argument("--show", action="store_true", help="Show the floor bands and limits.")
    args = parser.parse_args()
    if not (0.50 <= args.entry_row <= args.exit_row - 0.09 and args.exit_row <= 0.96):
        parser.error("Choose separate lower-image bands: 0.50 <= entry < exit <= 0.96.")
    if not math.isfinite(args.speed) or args.speed < 0:
        parser.error("Use a finite, nonnegative forward speed.")

    if args.show:
        import cv2
        cv2.setNumThreads(1)

    controller = RedFloorController()
    previous_stamp = 0
    last_fresh = None
    stale = False
    try:
        while True:
            try:
                frame_id, captured_at, reading = read_drive_state(args.url)
                if -MAX_AGE_NS <= time_ns() - captured_at <= MAX_AGE_NS and captured_at > previous_stamp:
                    command = controller.update(reading, args.speed)
                    previous_stamp = captured_at
                    last_fresh = monotonic()
                    stale = False
                    print(json.dumps({"frame_id": frame_id, **command}), flush=True)
                    if args.show:
                        draw_preview(args.preview_url, frame_id, command, args.entry_row, args.exit_row)
            except (OSError, HTTPException, ValueError, KeyError, TypeError):
                pass
            if not stale and (last_fresh is None or monotonic() - last_fresh > MAX_AGE_NS / 1e9):
                if last_fresh is not None:
                    controller.invalidate()
                previous_stamp = 0
                print(json.dumps(zone_command(
                    controller.floor.zone, 0.0, 0.0, None, state="vision_stale",
                    applied_limit=controller.active_limit,
                )), flush=True)
                stale = True
            if args.show and (cv2.waitKey(1) & 0xFF) in (ord("q"), ord("Q"), 27):
                break
            sleep(0.12)
    finally:
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
