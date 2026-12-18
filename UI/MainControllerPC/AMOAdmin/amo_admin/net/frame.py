"""Frames of the Main Control TCP contract (interfaces/tcp/README.md).

4-byte big-endian length, then UTF-8 JSON. Request `{method, path, headers,
body}`, response `{status, headers, body}`; bodies are Base64 JSON.
"""

from __future__ import annotations

import binascii
import json
from base64 import b64decode, b64encode
from typing import Any

MAX_FRAME_BYTES = 1024 * 1024
PREFIX_BYTES = 4


class FrameError(ValueError):
    """The bytes are not a valid response frame."""


def encode_request(
    method: str, path: str, token: str = '', body: dict[str, Any] | None = None
) -> bytes:
    if any(c.isspace() for c in token):
        raise ValueError('invalid token')
    headers = {'Accept': ['application/json']}
    if token:
        headers['Authorization'] = [f'Bearer {token}']
    data = b''
    if body is not None:
        headers['Content-Type'] = ['application/json']
        data = json.dumps(body, allow_nan=False).encode()
    message = {
        'method': method,
        'path': path,
        'headers': headers,
        'body': b64encode(data).decode(),
    }
    payload = json.dumps(message, separators=(',', ':')).encode()
    if len(payload) > MAX_FRAME_BYTES:
        raise ValueError('request too large')
    return len(payload).to_bytes(PREFIX_BYTES, 'big') + payload


def frame_size(prefix: bytes) -> int:
    """Payload size from the 4-byte prefix; FrameError if out of bounds."""
    size = int.from_bytes(prefix[:PREFIX_BYTES], 'big')
    if not 0 < size <= MAX_FRAME_BYTES:
        raise FrameError('bad frame size')
    return size


def decode_response(frame: bytes) -> tuple[int, Any]:
    """(HTTP status, JSON body or None) of one complete response frame."""
    if len(frame) < PREFIX_BYTES or len(frame) != PREFIX_BYTES + frame_size(frame):
        raise FrameError('incomplete frame')
    try:
        envelope = json.loads(frame[PREFIX_BYTES:].decode())
        status, raw = envelope['status'], envelope['body']
        data = b64decode(raw, validate=True)
        body = json.loads(data) if data else None
    except (ValueError, KeyError, TypeError, binascii.Error) as error:
        raise FrameError('bad envelope') from error
    if type(status) is not int or not 100 <= status <= 599:
        raise FrameError('bad status')
    return status, body
