"""Calculate a speed-limited Twist from the drive receiver's JSON lines."""

import argparse
import json
import math
import sys
from time import time_ns

from common.drive_results import decode_result, decode_speed_sign_result


ZONE_LIMITS = {"unknown": 30, "approach": 30, "red": 30, "outside": 50}
PINKY_SPEEDS = {30: 0.03, 50: 0.08}
VISION_TIMEOUT_NS = 1_000_000_000


def calculate_command(vision, *, zone, requested_speed, requested_turn, now_ns=None):
    """Limit a route controller's or teleop's requested velocity."""
    if now_ns is None:
        now_ns = time_ns()
    signs = vision["results"].get("speed_signs")
    frame_age = now_ns - vision["sent_at_ns"]
    if frame_age > VISION_TIMEOUT_NS:
        state = "vision_stale"
    elif signs is None:
        state = "speed_signs_unavailable"
    else:
        state = "ready"

    return {
        "robot_id": vision["robot_id"],
        "frame_id": vision["frame_id"],
        **zone_command(
            zone, requested_speed, requested_turn,
            signs[0]["limit_kmh"] if signs and state == "ready" else None,
            state=state,
        ),
    }


def zone_command(
    zone, requested_speed, requested_turn, detected_limit, *, state="ready", applied_limit=None,
):
    limit = ZONE_LIMITS[zone] if applied_limit is None else applied_limit
    cap = PINKY_SPEEDS[limit]
    return {
        "state": state,
        "zone": zone,
        "detected_limit_kmh": detected_limit,
        "applied_limit_kmh": limit,
        "twist": {
            "linear_x_mps": (
                max(-cap, min(cap, requested_speed)) if state == "ready" else 0.0
            ),
            "angular_z_rad_s": requested_turn if state == "ready" else 0.0,
        },
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--zone", choices=ZONE_LIMITS, default="unknown",
        help="Test the zone reported by the red-floor detector.",
    )
    parser.add_argument("--speed", type=float, default=0.0, help="Requested m/s.")
    parser.add_argument("--turn", type=float, default=0.0, help="Requested rad/s.")
    parser.add_argument("--speed-signs-only", action="store_true", help="Read the compact live sign stream.")
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in (args.speed, args.turn)):
        parser.error("Speed and turn must be finite.")

    for line in sys.stdin.buffer:
        if not line.lstrip().startswith(b"{"):
            continue
        try:
            if args.speed_signs_only:
                sign = decode_speed_sign_result(line.strip())
                command = zone_command(args.zone, args.speed, args.turn, sign["limit_kmh"])
            else:
                vision = decode_result(line.strip())
                command = calculate_command(
                    vision, zone=args.zone, requested_speed=args.speed,
                    requested_turn=args.turn,
                )
        except (ValueError, KeyError, TypeError) as error:
            print(f"Invalid Vision result: {error}", file=sys.stderr, flush=True)
            continue
        print(json.dumps(command), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
