"""Monitor sign box height or simulate the proximity-based speed limit without motors."""

import argparse
import json
from http.client import HTTPException
from time import monotonic, sleep, time_ns
from urllib.request import urlopen

from common.drive_results import MAX_RESULT_BYTES, SIGN_HEIGHT_HEADER, decode_drive_state
from drive_control_demo import PINKY_SPEEDS, zone_command
from red_floor_drive import DRIVE_URL, MAX_AGE_NS, SPEED_UP_DELAY_SECONDS, STABLE_SIGN_FRAMES


def read_proximity_state(url):
    with urlopen(url, timeout=0.6) as response:
        frame_id = response.headers.get("X-Frame-Id", "")
        header = response.headers.get(SIGN_HEIGHT_HEADER)
        body = response.read(MAX_RESULT_BYTES + 1)
    frame = bytes.fromhex(frame_id)
    if len(frame) != 16 or frame.hex() != frame_id or len(body) > MAX_RESULT_BYTES:
        raise ValueError("Invalid drive frame")
    if header is None:
        raise ValueError("Missing sign-height header. Restart the updated AI interface and receiver.")
    reading = decode_drive_state(body)
    height = None if header == "none" else int(header)
    if (height is not None) != reading["detected"] or (height is not None and not 0 < height <= 65535):
        raise ValueError("Invalid sign height for this frame")
    reading["sign_height_px"] = height
    return frame_id, int.from_bytes(frame[8:], "big"), reading


class ProximityFloorController:
    def __init__(self, near_height_px, *, after_loss=False):
        if near_height_px <= 0:
            raise ValueError("Choose a positive calibrated sign height")
        self.after_loss = after_loss
        self.near_height_px = near_height_px
        self.invalidate()
        self.active_limit = 50

    def invalidate(self):
        self.active_limit = 30
        self.zone = "unknown"
        self.near_frames = 0
        self.waiting_for_loss = False
        self.misses = 0
        self.fast_frames = 0
        self.exit_authorized = False
        self.clear_since = None

    def update(self, reading, requested_speed):
        floor = reading["floor"]["exit"]
        sign = reading["limit_kmh"]
        height = reading["sign_height_px"]
        near_30 = (floor == "clear" and requested_speed > 0 and sign == 30
                   and height is not None and height >= self.near_height_px)
        self.near_frames = self.near_frames + 1 if near_30 else 0
        slow_for_sign = self.near_frames >= STABLE_SIGN_FRAMES
        if self.after_loss:
            if floor != "clear" or requested_speed <= 0:
                self.waiting_for_loss = False
            elif slow_for_sign:
                self.waiting_for_loss = True
            self.misses = self.misses + 1 if self.waiting_for_loss and sign != 30 else 0
            slow_for_sign = self.misses >= STABLE_SIGN_FRAMES
            if slow_for_sign:
                self.waiting_for_loss = False
        previous_limit = self.active_limit
        transition = None
        if floor == "red":
            if self.zone != "red":
                transition = "enter"
                self.exit_authorized = False
            self.zone = "red"
            self.active_limit = 30
            self.clear_since = None
            self.fast_frames = self.fast_frames + 1 if sign == 50 else 0
            if self.fast_frames >= STABLE_SIGN_FRAMES:
                self.exit_authorized = True
        else:
            self.fast_frames = 0
            if floor == "clear":
                if slow_for_sign:
                    self.active_limit = 30
                    self.exit_authorized = False
                if self.zone == "red":
                    # Keep the same zone during a brief hole in the red mask.
                    now = monotonic()
                    if self.clear_since is None:
                        self.clear_since = now
                    if now - self.clear_since >= SPEED_UP_DELAY_SECONDS:
                        transition = "exit"
                        self.zone = "outside"
                        if self.exit_authorized:
                            self.active_limit = 50
                        self.exit_authorized = False
                        self.clear_since = None
                else:
                    self.zone = "outside"
            else:
                self.clear_since = None

        pending = 50 if self.exit_authorized else None
        if pending is None and floor == "clear" and (sign == 30 or self.waiting_for_loss) and self.active_limit != 30:
            pending = 30
        return {
            **zone_command(self.zone, requested_speed, 0.0, sign, applied_limit=self.active_limit),
            "floor": reading["floor"], "floor_check": floor, "transition": transition,
            "pending_limit_kmh": pending, "sign_height_px": height,
            "applied_sign_kmh": self.active_limit if previous_limit != self.active_limit else None,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default=DRIVE_URL)
    parser.add_argument("--near-height-px", type=int,
                        help="Measured 30-sign box height. Omit to display calibration readings only.")
    args = parser.parse_args()
    if args.near_height_px is not None and args.near_height_px <= 0:
        parser.error("--near-height-px must be positive")
    controller = ProximityFloorController(args.near_height_px) if args.near_height_px else None
    previous = 0
    last_fresh = None
    last_message = None
    try:
        while True:
            try:
                _, stamp, reading = read_proximity_state(args.url)
                if abs(time_ns() - stamp) > MAX_AGE_NS:
                    raise ValueError("Stale camera frame")
                if last_fresh is not None and monotonic() - last_fresh > 1.0 and controller:
                    controller.invalidate()
                if stamp > previous:
                    previous = stamp
                    last_fresh = monotonic()
                    last_message = None
                    # The monitor simulates a forward request. It never publishes a Twist.
                    output = controller.update(reading, PINKY_SPEEDS[50]) if controller else reading
                    print(json.dumps(output), flush=True)
            except (ValueError, OSError, HTTPException) as error:
                if str(error) != last_message:
                    print(str(error), flush=True)
                    last_message = str(error)
            sleep(0.12)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
