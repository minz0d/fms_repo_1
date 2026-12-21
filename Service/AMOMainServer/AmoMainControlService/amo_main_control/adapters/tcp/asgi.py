"""Call an ASGI app (FastAPI) in-process with one framed request."""

from __future__ import annotations

import asyncio

from amo_main_control.adapters.tcp.frame import TcpRequest


async def call_app(app, request: TcpRequest, client, server) -> tuple[int, bytes, str]:
    """Return (status, body, content type) of the app's answer."""
    headers = [
        (key.lower().encode('latin-1'), value.encode('latin-1'))
        for key, values in request.headers.items()
        if key.lower() not in ('content-length', 'host')
        for value in values
    ]
    headers += [
        (b'host', b'main-control'),
        (b'content-length', str(len(request.body)).encode()),
    ]
    scope = {
        'type': 'http',
        'asgi': {'version': '3.0'},
        'http_version': '1.1',
        'method': request.method,
        'scheme': 'http',
        'path': request.path,
        'raw_path': request.path.encode(),
        'query_string': request.query.encode(),
        'root_path': '',
        'headers': headers,
        'client': tuple(client[:2]) if client else None,
        'server': server,
    }
    sent = False
    done = asyncio.Event()
    status, content_type, chunks = 500, 'application/json', []

    async def receive() -> dict:
        nonlocal sent
        if not sent:
            sent = True
            return {'type': 'http.request', 'body': request.body, 'more_body': False}
        await done.wait()
        return {'type': 'http.disconnect'}

    async def send(message: dict) -> None:
        nonlocal status, content_type
        if message['type'] == 'http.response.start':
            status = message['status']
            for key, value in message.get('headers', []):
                if key.lower() == b'content-type':
                    content_type = value.decode('latin-1')
        elif message['type'] == 'http.response.body':
            chunks.append(message.get('body', b''))
            if not message.get('more_body', False):
                done.set()

    await app(scope, receive, send)
    done.set()
    return status, b''.join(chunks), content_type
