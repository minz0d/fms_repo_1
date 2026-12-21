"""Send one JPEG to the demonstration and verify its UDP test reply."""

import argparse
import json
from pathlib import Path
import socket
import sys
from time import sleep
from uuid import uuid4

from common.protocol import ALL_VISIONS, MAX_IMAGE_BYTES, SERVICES, digest, image_type, split_image


MAX_ATTEMPTS = 3
PACKETS_PER_BURST = 4
BURST_PAUSE_SECONDS = 0.002


def send_chunks(sock, frame_id, vision_id, image, robot_id=None):
    for count, packet in enumerate(split_image(frame_id.bytes, vision_id, image, robot_id), 1):
        sock.send(packet)
        if count % PACKETS_PER_BURST == 0:
            sleep(BURST_PAUSE_SECONDS)


def transmit_image(sock, vision_id, image):
    for attempt in range(1, MAX_ATTEMPTS + 1):
        frame_id = uuid4()
        send_chunks(sock, frame_id, vision_id, image)

        result = json.loads(sock.recv(65535))
        incomplete = {"frame_id": frame_id.hex, "ok": False, "error": "incomplete_image"}
        if attempt == MAX_ATTEMPTS or result != incomplete:
            return frame_id, result

        # The receiver caches the failed frame ID, so give this attempt a new ID.
        print(f"UDP image incomplete ({frame_id.hex}); retrying ({attempt + 1}/{MAX_ATTEMPTS})",
              file=sys.stderr, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    route = parser.add_mutually_exclusive_group(required=True)
    route.add_argument("--vision-id", type=int, help="1, 2, or 3")
    route.add_argument("--all", action="store_true", help="Send the image to all three Vision services")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5002)
    args = parser.parse_args()
    if args.vision_id is not None and (args.vision_id not in SERVICES):
        parser.error("Choose a positive Vision ID or use --all")
    if not 1 <= args.port <= 65535:
        parser.error("Port must be 1–65535")
    vision_id = ALL_VISIONS if args.all else args.vision_id
    try:
        with args.image.open("rb") as file:
            image = file.read(MAX_IMAGE_BYTES + 1)
        if image_type(image) != "image/jpeg":
            raise ValueError("The integrated stack accepts JPEG images")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(8)
            sock.connect((args.host, args.port))
            frame_id, result = transmit_image(sock, vision_id, image)
    except (OSError, ValueError) as error:
        parser.exit(1, f"UDP test failed: {error}\n")

    print(json.dumps(result, ensure_ascii=False, indent=2))
    checksum = digest(image)

    observations = result.get("results", {}) if args.all else {str(vision_id): result}
    expected_ids = SERVICES if args.all else [vision_id]
    for index in expected_ids:
        observation = observations.get(str(index), {})
        expected = {"ok": True, "frame_id": frame_id.hex, "vision_id": index,
                    "service": SERVICES[index], "bytes_received": len(image),
                    "sha256": checksum, "mock": False}
        if any(observation.get(key) != value for key, value in expected.items()):
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
