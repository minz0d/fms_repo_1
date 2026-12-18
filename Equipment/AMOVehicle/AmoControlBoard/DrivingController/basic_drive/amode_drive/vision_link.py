"""Link to the vision team's AI Interface PC (no ROS here).

Out: camera JPEGs as AMO2 datagrams (experiments/ai_interface/udp), so one
camera program on the Pinky feeds both the driving laptop and the AI PC.
In: the `amo.vision-results.v1` JSON the AI PC posts to /vision/results;
traffic lights become signal head states and speed signs a speed cap.
"""

from __future__ import annotations

import json
import os
import re
import struct
from dataclasses import dataclass

AMO2 = struct.Struct(
    '!4s16sBHHI32s'
)  # magic, frame id, vision, index, count, size, robot
DATAGRAM = 1200  # Header included.
ALL_VISIONS = 0
SCHEMA = 'amo.vision-results.v1'
RESULT_PATH = '/vision/results'
MAX_BODY = 72 * 1024
SIGN_SPEEDS = {30: 0.06, 50: 0.10}  # km/h on the sign -> m/s (map speed zones)
STATES = {'red': 'RED', 'yellow': 'YELLOW', 'green': 'GREEN'}


def robot_name(text: str) -> str:
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,32}', text):
        raise ValueError('robot id: 1-32 letters, digits, - or _')
    return text


def amo2_datagrams(
    jpeg: bytes, robot: str, capture_ns: int, salt: bytes | None = None
) -> list[bytes]:
    """One frame for every vision service. The frame id ends with capture_ns,
    which the AI PC uses as the frame order and reports as captured_at_ns."""
    if not 0 < len(jpeg) <= 2 * 1024 * 1024 or capture_ns <= 0:
        raise ValueError('frame cannot be sent')
    frame_id = (salt or os.urandom(8))[:8] + capture_ns.to_bytes(8, 'big')
    name = robot_name(robot).encode('ascii')
    room = DATAGRAM - AMO2.size
    count = (len(jpeg) + room - 1) // room
    return [
        AMO2.pack(b'AMO2', frame_id, ALL_VISIONS, i, count, len(jpeg), name)
        + jpeg[i * room : (i + 1) * room]
        for i in range(count)
    ]


def read_result(body: bytes) -> dict:
    """The posted result; ValueError if it is not one."""
    if not 0 < len(body) <= MAX_BODY:
        raise ValueError('bad body length')
    doc = json.loads(body)
    if not isinstance(doc, dict) or doc.get('schema') != SCHEMA:
        raise ValueError('not an amo.vision-results.v1 document')
    if not isinstance(doc.get('results'), dict) or not isinstance(
        doc.get('robot_id'), str
    ):
        raise ValueError('results or robot_id missing')
    return doc


def _area(item: dict) -> float:
    box = item.get('box')
    if isinstance(box, dict):
        box = [box.get(k, 0) for k in ('x1', 'y1', 'x2', 'y2')]
    try:
        x1, y1, x2, y2 = (float(v) for v in box)
    except (TypeError, ValueError):
        return 0.0
    return max(x2 - x1, 0.0) * max(y2 - y1, 0.0)


def nearest_light(results: dict) -> str | None:
    """State of the largest (nearest) vehicle signal with a known lamp."""
    lights = [
        x for x in results.get('traffic_lights') or ()
        if isinstance(x, dict) and x.get('type', 'vehicle_signal') == 'vehicle_signal'
        and str(x.get('state', '')).lower() in STATES
    ]  # fmt: skip
    if not lights:
        return None
    return STATES[str(max(lights, key=_area)['state']).lower()]


def nearest_sign(results: dict) -> int | None:
    """km/h of the largest known speed sign."""
    signs = [
        x for x in results.get('speed_signs') or ()
        if isinstance(x, dict) and x.get('limit_kmh') in SIGN_SPEEDS
    ]  # fmt: skip
    return max(signs, key=_area)['limit_kmh'] if signs else None


@dataclass(slots=True)
class SignalFilter:
    """Detector flicker must not start the car: red and yellow count at once,
    green only after `confirm` results in a row. Nothing is reported once no
    light has been seen for `hold_s`; the brain then treats it as unknown."""

    confirm: int = 2
    hold_s: float = 1.0
    state: str | None = None
    since: float = -1e9
    _candidate: str | None = None
    _count: int = 0

    def update(self, seen: str | None, now: float) -> None:
        if seen is None:
            self._candidate, self._count = None, 0
            return
        self._count = self._count + 1 if seen == self._candidate else 1
        self._candidate = seen
        if seen != 'GREEN' or self._count >= self.confirm or self.state == 'GREEN':
            self.state, self.since = seen, now

    def current(self, now: float) -> str | None:
        return self.state if now - self.since <= self.hold_s else None
