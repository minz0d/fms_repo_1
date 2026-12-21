"""A Main Control stand-in that speaks the TCP frame, for the client tests."""

import json
import socketserver
import threading
from base64 import b64decode, b64encode

from amo_admin.net.frame import PREFIX_BYTES


class FakeServer:
    """`routes[(method, path)] = (status, body)`; requests are recorded."""

    def __init__(self) -> None:
        self.routes: dict[tuple[str, str], tuple[int, object]] = {}
        self.requests: list[dict] = []
        outer = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self) -> None:
                size = int.from_bytes(self._read(PREFIX_BYTES), 'big')
                request = json.loads(self._read(size))
                raw = b64decode(request['body'])
                request['json'] = json.loads(raw) if raw else None
                outer.requests.append(request)
                key = (request['method'], request['path'])
                status, body = outer.routes.get(key, (404, {'detail': 'NOT_FOUND'}))
                data = b'' if body is None else json.dumps(body).encode()
                payload = json.dumps({
                    'status': status,
                    'headers': {'Content-Type': ['application/json']},
                    'body': b64encode(data).decode(),
                }).encode()  # fmt: skip
                self.request.sendall(len(payload).to_bytes(4, 'big') + payload)

            def _read(self, size: int) -> bytes:
                data = b''
                while len(data) < size:
                    data += self.request.recv(size - len(data))
                return data

        self.server = socketserver.ThreadingTCPServer(('127.0.0.1', 0), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def stop(self) -> None:
        self.server.shutdown()
        self.server.server_close()

    def token_of(self, index: int = -1) -> str:
        headers = self.requests[index]['headers']
        return headers.get('Authorization', [''])[0]
