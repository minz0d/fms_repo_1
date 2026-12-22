"""One private tmpfs directory per run. No command transport or queued images."""
import json
import os
import struct
from pathlib import Path

FRAME = struct.Struct("!QQ")
ROOT = Path(os.environ.get("G3_LAMP_DIR", "/run/g3_lamp"))
MOVEMENTS = {"x_n_e": "TL-N", "x_n_w": "TL-N", "x_w_e": "TL-W", "x_e_w": "TL-E"}
MAX_AGE = 0.40
MAX_AGE_NS = round(MAX_AGE * 1e9)
# Only a complete run of fresh green observations can authorize crossing.
VOTES = {"GREEN": 3}


def put(name, payload):
    path = ROOT / name
    tmp = ROOT / (name + ".part")
    tmp.write_bytes(payload)
    tmp.chmod(0o644)  # parent is private (0700), container may run as root
    os.replace(tmp, path)


def send(name, data):
    put(name, json.dumps(data, allow_nan=False).encode())


def read(name):
    try:
        data = json.loads((ROOT / name).read_bytes())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def offer(frame, stamp_ns):
    # The raw JPEG precedes zebra masking and any debug overlay.
    if (ROOT / "request").is_file():
        try:
            put("latest", FRAME.pack(stamp_ns, frame.capture_ns) + bytes(frame.jpeg))
        except (OSError, struct.error):
            # A missing frame cannot extend a green vote.
            pass
