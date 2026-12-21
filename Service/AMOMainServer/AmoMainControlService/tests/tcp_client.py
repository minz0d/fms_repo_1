"""A test client for the FMS TCP port (interfaces/tcp)."""

import asyncio
import json
from base64 import b64decode, b64encode


def legacy_request(method, path, token='', body=None) -> bytes:
    """The frame the earlier PyQt FMS sends (amo_fms/control_tcp.py, f73221a)."""
    headers = {'Accept': ['application/json']}
    if token:
        headers['Authorization'] = [f'Bearer {token}']
    if body is not None:
        headers['Content-Type'] = ['application/json']
    message = {
        'method': method,
        'path': path,
        'headers': headers,
        'body': b64encode(json.dumps(body).encode()).decode() if body else '',
    }
    payload = json.dumps(message, separators=(',', ':')).encode()
    return len(payload).to_bytes(4, 'big') + payload


def frame(payload: bytes) -> bytes:
    return len(payload).to_bytes(4, 'big') + payload


async def exchange(port: int, chunks: list[bytes], pause: float = 0.0):
    """Send the chunks, then read the whole answer; (status, body) or None."""
    reader, writer = await asyncio.open_connection('127.0.0.1', port)
    for chunk in chunks:
        writer.write(chunk)
        await writer.drain()
        await asyncio.sleep(pause)
    data = await reader.read()  # Until the server closes.
    writer.close()
    if not data:
        return None
    size = int.from_bytes(data[:4], 'big')
    assert len(data) == 4 + size  # Exactly one frame comes back.
    envelope = json.loads(data[4:])
    assert envelope['headers']['Content-Type']
    body = b64decode(envelope['body'])
    return envelope['status'], json.loads(body) if body else None
