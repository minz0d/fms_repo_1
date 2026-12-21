"""Test format for sending one image in small UDP datagrams."""

from dataclasses import dataclass
from hashlib import sha256
import re
import struct


SERVICES = {1: "driving-perception", 2: "traffic-rules", 3: "direction-recognition"}
ALL_VISIONS = 0
PREVIEW_ONLY = 254
MAX_IMAGE_BYTES = 2 * 1024 * 1024
MAX_DATAGRAM_BYTES = 1200
HEADER = struct.Struct("!4s16sBHHI")
CHUNK_BYTES = MAX_DATAGRAM_BYTES - HEADER.size
MAGIC = b"AMO1"
LIVE_MAGIC = b"AMO2"
LIVE_HEADER = struct.Struct("!4s16sBHHI32s")

# Optional timing messages use their own magic values.
CLOCK_PROBE_MAGIC = b"ATP1"
CLOCK_REPLY_MAGIC = b"ATP2"
FRAME_TIMING_MAGIC = b"ATP3"
CLOCK_PROBE = struct.Struct("!4sQ")
CLOCK_REPLY = struct.Struct("!4sQQQ")
FRAME_TIMING = struct.Struct("!4s16sQ")
TIMING_ENABLE = b"ATP0"


@dataclass(frozen=True)
class Chunk:
    frame_id: bytes
    vision_id: int
    index: int
    count: int
    total_bytes: int
    payload: bytes
    robot_id: str | None = None

    @property
    def sequence(self):
        return int.from_bytes(self.frame_id[8:], "big")


def image_type(image):
    if image.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if image.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    raise ValueError("expected a JPEG or PNG image")


def digest(image):
    return sha256(image).hexdigest()


def validate_robot_id(robot_id):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", robot_id):
        raise ValueError("robot ID must contain 1–32 letters, digits, hyphens or underscores")
    return robot_id


def ros_camera_topic(robot_id):
    validate_robot_id(robot_id)
    if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", robot_id):
        raise ValueError("ROS camera robot ID must start with a letter or underscore and contain only letters, digits, and underscores")
    return f"/amo/{robot_id}/camera/compressed"


def chunk_count(length, capacity=CHUNK_BYTES):
    return (length + capacity - 1) // capacity


def split_image(frame_id, vision_id, image, robot_id=None):
    if not 0 < len(image) <= MAX_IMAGE_BYTES:
        raise ValueError("image must be at most 2 MiB")
    if robot_id is None:
        layout, magic, extra = HEADER, MAGIC, ()
    else:
        layout, magic, extra = LIVE_HEADER, LIVE_MAGIC, (validate_robot_id(robot_id).encode("ascii"),)
    capacity = MAX_DATAGRAM_BYTES - layout.size
    count = chunk_count(len(image), capacity)
    for index in range(count):
        start = index * capacity
        header = layout.pack(magic, frame_id, vision_id, index, count, len(image), *extra)
        yield header + image[start:start + capacity]


def parse_datagram(data):
    if data.startswith(LIVE_MAGIC):
        layout = LIVE_HEADER
    elif data.startswith(MAGIC):
        layout = HEADER
    else:
        raise ValueError("invalid datagram magic")
    if not layout.size < len(data) <= MAX_DATAGRAM_BYTES:
        raise ValueError("invalid datagram length")
    _, frame_id, vision_id, index, count, total, *extra = layout.unpack_from(data)
    if not 0 < total <= MAX_IMAGE_BYTES:
        raise ValueError("invalid datagram header")
    capacity = MAX_DATAGRAM_BYTES - layout.size
    if count != chunk_count(total, capacity) or index >= count:
        raise ValueError("invalid chunk numbering")
    payload = data[layout.size:]
    if len(payload) != min(capacity, total - index * capacity):
        raise ValueError("invalid chunk length")
    robot_id = validate_robot_id(extra[0].rstrip(b"\0").decode("ascii")) if extra else None
    return Chunk(frame_id, vision_id, index, count, total, payload, robot_id)
