"""Show the OpenCV floor mask beside the existing Pinky camera preview."""

import argparse
import base64
import json
from http.client import HTTPException
from pathlib import Path
from time import monotonic, time_ns
from urllib.request import urlopen

import cv2
import numpy as np

from common.protocol import MAX_IMAGE_BYTES
from proximity_floor_drive import ProximityFloorController
from red_floor_drive import MAX_AGE_NS, PREVIEW_URL
from Vision.traffic.floor import ENTRY_ROW, EXIT_ROW, inspect_floor


WINDOW = "Pinky e039 - OpenCV Floor Mask"
FLOOR_COLORS = {"clear": (100, 225, 100), "uncertain": (0, 195, 255), "red": (70, 70, 255)}
SIGN_COLORS = {30: (80, 68, 255), 50: (68, 243, 0)}
TELEOP_STATUS_MAX_AGE_NS = 2_000_000_000


def label(image, caption, x, y, color=(245, 245, 245)):
    (width, height), baseline = cv2.getTextSize(caption, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
    x = max(4, min(x, image.shape[1] - width - 5))
    y = max(height + 4, y)
    cv2.rectangle(image, (x - 4, y - height - 4), (x + width + 4, y + baseline), (25, 25, 25), -1)
    cv2.putText(image, caption, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)


def render(image, signs, states, entry_row, exit_row):
    bands, mask = inspect_floor(image, entry_row, exit_row)
    left, top, right, _ = bands[0].box
    bottom = bands[1].box[3]

    camera = image.copy()
    road = camera[top:bottom, left:right]
    road[mask != 0] = cv2.addWeighted(road, 0.48, np.full_like(road, (0, 0, 255)), 0.52, 0)[mask != 0]
    binary = np.zeros_like(image)
    binary[top:bottom, left:right] = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    cv2.rectangle(binary, (left, top), (right - 1, bottom - 1), (120, 120, 120), 1)

    for sign in signs:
        left, top, right, bottom = sign["box"]
        limit = sign["limit_kmh"]
        color = SIGN_COLORS[limit]
        cv2.rectangle(camera, (left, top), (right, bottom), color, 2)
        label(camera, f"{limit} | {sign['confidence']:.2f}", left, top - 5, color)

    for name, band in zip(("entry", "exit"), bands):
        left, top, right, bottom = band.box
        state = states[name] if states is not None else band.state
        color = FLOOR_COLORS[state]
        caption = f"{name.title()}  {state}  {band.red_fraction:.0%}"
        for panel in (camera, binary):
            cv2.rectangle(panel, (left, top), (right - 1, bottom - 1), color, 2)
            label(panel, caption, left, top - 6, color)

    label(camera, "Camera + red-floor overlay", 10, 24)
    label(binary, "OpenCV red mask | white = red floor", 10, 24)
    return cv2.hconcat([camera, binary])


def read_teleop_status(path):
    try:
        with path.open("rb") as stream:
            stream.seek(0, 2)
            end = stream.tell()
            stream.seek(max(0, end - 8192))
            lines = stream.read().splitlines()
        if time_ns() - path.stat().st_mtime_ns > TELEOP_STATUS_MAX_AGE_NS:
            return None
        for line in reversed(lines):
            if not line.startswith(b"{"):
                continue
            reading = json.loads(line)
            if reading["state"] == "vision_stale":
                return reading
            frame_time = int(reading["frame_id"][16:], 16)
            if abs(time_ns() - frame_time) <= MAX_AGE_NS:
                return reading
            return None
    except (OSError, ValueError, KeyError, TypeError):
        return None
    return None


def draw_teleop_status(view, status):
    x = view.shape[1] // 2 + 10
    color = FLOOR_COLORS["uncertain"]
    if status is None:
        headline = "TELEOP WAITING"
    elif status["state"] == "vision_stale":
        headline = "STOP | VIDEO LOST"
    else:
        limit = status["applied_limit_kmh"]
        headline = f"LIMIT {limit}"
        color = SIGN_COLORS[limit]
        detected = status["detected_limit_kmh"] or "-"
        pending = status["pending_limit_kmh"] or "-"
        label(view, f"Detected {detected}   Pending {pending}   Zone {status['zone']}", x, 108)
        label(view, f"Floor check: {status.get('floor_check', '-')}", x, 160)
        label(view, f"Cap {status['cap_mps']:.2f} m/s   Command {status['sent_mps']:.2f} m/s", x, 134)
    cv2.rectangle(view, (x - 4, 42), (view.shape[1] - 12, 89), (25, 25, 25), -1)
    cv2.putText(view, headline, (x, 78), cv2.FONT_HERSHEY_SIMPLEX, 1.08, color, 2, cv2.LINE_AA)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=PREVIEW_URL)
    parser.add_argument("--entry-row", type=float, default=ENTRY_ROW)
    parser.add_argument("--exit-row", type=float, default=EXIT_ROW)
    parser.add_argument("--teleop-log", type=Path, help="Show the applied limit from the live teleop log.")
    parser.add_argument("--after-loss-px", type=int, metavar="HEIGHT",
                        help="Simulate a forward drive and slow after a near 30 sign disappears.")
    args = parser.parse_args()
    if args.after_loss_px is not None and args.after_loss_px <= 0:
        parser.error("Select a positive sign height")
    model = ProximityFloorController(args.after_loss_px, after_loss=True) if args.after_loss_px else None
    if model and args.teleop_log:
        parser.error("Select either a simulation or live teleop status")
    if not (0.50 <= args.entry_row <= args.exit_row - 0.09 and args.exit_row <= 0.96):
        parser.error("Choose separate lower-image bands: 0.50 <= entry < exit <= 0.96.")

    cv2.setNumThreads(1)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 1152, 432)
    waiting = np.zeros((480, 1280, 3), np.uint8)
    label(waiting, "Waiting for live camera frames...", 16, 30)
    cv2.imshow(WINDOW, waiting)
    displayed = waiting
    last_frame = None
    last_update = None
    view = None
    try:
        while cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) >= 1:
            try:
                with urlopen(args.url, timeout=0.35) as response:
                    preview = json.loads(response.read(2 * MAX_IMAGE_BYTES + 1))
                frame = preview["frame_id"]
                age = time_ns() - int(frame[16:], 16)
                fresh = -MAX_AGE_NS <= age <= MAX_AGE_NS
                if frame != last_frame and (fresh or view is None):
                    jpeg = base64.b64decode(preview["jpeg"], validate=True)
                    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                    if image is not None and min(image.shape[:2]) >= 50:
                        # A cached frame may predate the current floor settings.
                        states = json.loads(preview["result_json"])["floor"] if fresh else None
                        view = render(image, preview["speed_signs"], states, args.entry_row, args.exit_row)
                        if model and fresh:
                            # The preview and compact result belong to the same acknowledged frame.
                            reading = json.loads(preview["result_json"])
                            sign = max(preview["speed_signs"], key=lambda item: item["confidence"], default=None)
                            h = sign["box"][3] - sign["box"][1] if sign else None
                            reading["sign_height_px"] = h
                            if last_frame is not None and (last_update is None or monotonic() - last_update > 1.0):
                                model.invalidate()
                            command = model.update(reading, 0.08)
                            x = image.shape[1] + 10
                            label(view, f"SIM LIMIT {command['applied_limit_kmh']} | motors off", x, 65)
                            size = f"{h}px ({100*h/image.shape[0]:.0f}%)" if h is not None else "--"
                            label(view, f"Sign height {size} | near >= {args.after_loss_px}px", x, 100)
                            label(view, f"30 armed: {model.waiting_for_loss} | missed: {model.misses}/3", x, 135)
                        last_frame = frame
                        if fresh:
                            displayed = view
                            if last_update is None:
                                print(f"Displaying live frame {frame} with floor states {states}", flush=True)
                            last_update = monotonic()
                        else:
                            last_update = monotonic() - MAX_AGE_NS / 1e9
            except (OSError, HTTPException, ValueError, KeyError, TypeError):
                pass
            if last_update is not None and monotonic() - last_update > MAX_AGE_NS / 1e9:
                snapshot = view.copy()
                label(snapshot, "Last received frame | waiting for live video", 10, snapshot.shape[0] - 10,
                      FLOOR_COLORS["uncertain"])
                displayed = snapshot
                print(f"Displaying last received frame {last_frame}; waiting for live video", flush=True)
                last_update = None
            if args.teleop_log is None:
                cv2.imshow(WINDOW, displayed)
            else:
                status_view = displayed.copy()
                draw_teleop_status(status_view, read_teleop_status(args.teleop_log))
                cv2.imshow(WINDOW, status_view)
            if cv2.waitKey(100) & 0xFF in (ord("q"), ord("Q"), 27):
                break
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
