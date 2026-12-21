"""TCP frames: a 4-byte big-endian length, then that many bytes of UTF-8 JSON.

The contract is in interfaces/tcp/README.md. It is the frame the earlier PyQt
FMS used (amo_fms/control_tcp.py at f73221a), so the same client code works.
One request per connection: read one frame, answer one frame, close.
"""

from __future__ import annotations

import asyncio
import binascii
import json
from base64 import b64decode, b64encode
from dataclasses import dataclass, field

MAX_FRAME_BYTES = 1024 * 1024
PREFIX_BYTES = 4
METHODS = frozenset({'GET', 'POST', 'PUT', 'DELETE'})


class FrameError(Exception):
    """A frame that cannot be answered normally; `status` is sent back."""

    def __init__(self, status: int, code: str) -> None:
        super().__init__(code)
        self.status = status
        self.code = code


@dataclass(frozen=True, slots=True)
class TcpRequest:
    method: str
    path: str  # Without the query string.
    query: str = ''
    headers: dict[str, list[str]] = field(default_factory=dict)
    body: bytes = b''

    def header(self, name: str) -> str:
        """First value of a header, matched without case; '' if absent."""
        for key, values in self.headers.items():
            if key.lower() == name.lower() and values:
                return values[0]
        return ''


async def read_frame(reader: asyncio.StreamReader) -> bytes:
    """Read one frame. Raises FrameError for a bad size, IncompleteReadError on EOF.

    The declared size is checked before the body is read, so an oversized frame
    never fills memory.
    """
    prefix = await reader.readexactly(PREFIX_BYTES)
    size = int.from_bytes(prefix, 'big')
    if size == 0:
        raise FrameError(400, 'EMPTY_FRAME')
    if size > MAX_FRAME_BYTES:
        raise FrameError(413, 'FRAME_TOO_LARGE')
    return await reader.readexactly(size)


def encode_frame(message: dict) -> bytes:
    payload = json.dumps(message, separators=(',', ':'), allow_nan=False).encode()
    if len(payload) > MAX_FRAME_BYTES:
        raise FrameError(500, 'RESPONSE_TOO_LARGE')
    return len(payload).to_bytes(PREFIX_BYTES, 'big') + payload


def parse_request(payload: bytes) -> TcpRequest:
    """Check the request envelope `{method, path, headers, body}`."""
    try:
        envelope = json.loads(payload.decode('utf-8'))
    except (UnicodeDecodeError, ValueError, RecursionError) as error:
        raise FrameError(400, 'INVALID_JSON') from error
    if not isinstance(envelope, dict):
        raise FrameError(400, 'INVALID_ENVELOPE')
    method, target = envelope.get('method'), envelope.get('path')
    if method not in METHODS or not isinstance(target, str):
        raise FrameError(400, 'INVALID_ENVELOPE')
    if not target.startswith('/') or any(c.isspace() for c in target):
        raise FrameError(400, 'INVALID_PATH')
    path, _, query = target.partition('?')
    return TcpRequest(
        method=method,
        path=path,
        query=query,
        headers=_headers(envelope.get('headers', {})),
        body=_body(envelope.get('body', '')),
    )


def response_frame(status: int, body: bytes, content_type: str) -> bytes:
    return encode_frame(
        {
            'status': status,
            'headers': {'Content-Type': [content_type]},
            'body': b64encode(body).decode(),
        }
    )


def error_frame(status: int, code: str) -> bytes:
    body = json.dumps({'detail': code}).encode()
    return response_frame(status, body, 'application/json')


def _headers(raw: object) -> dict[str, list[str]]:
    """Header values are lists of strings; a single string is also accepted."""
    if not isinstance(raw, dict):
        raise FrameError(400, 'INVALID_HEADERS')
    headers: dict[str, list[str]] = {}
    for key, value in raw.items():
        values = [value] if isinstance(value, str) else value
        if not isinstance(values, list) or not all(isinstance(v, str) for v in values):
            raise FrameError(400, 'INVALID_HEADERS')
        if not all(_header_text(v) for v in [key, *values]):
            raise FrameError(400, 'INVALID_HEADERS')
        headers[key] = values
    return headers


def _header_text(value: str) -> bool:
    """HTTP headers are Latin-1 without line breaks (ASGI needs bytes)."""
    try:
        value.encode('latin-1')
    except UnicodeEncodeError:
        return False
    return not any(c in value for c in '\r\n\0')


def _body(raw: object) -> bytes:
    if not isinstance(raw, str):
        raise FrameError(400, 'INVALID_BODY')
    try:
        return b64decode(raw, validate=True)
    except (binascii.Error, ValueError) as error:
        raise FrameError(400, 'INVALID_BODY') from error
