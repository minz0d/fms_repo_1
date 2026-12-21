"""One request per connection to Main Control, run off the Qt main thread.

`exchange()` is plain blocking socket code (testable without Qt). `Courier` runs
it on the global QThreadPool and reports back through a queued signal, so the
window never freezes on a slow or missing server.
"""

from __future__ import annotations

import itertools
import socket
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from PyQt6.QtCore import QObject, QThreadPool, pyqtSignal

from amo_admin.net.frame import (
    MAX_FRAME_BYTES,
    PREFIX_BYTES,
    FrameError,
    decode_response,
    encode_request,
    frame_size,
)

TIMEOUT_S = 10.0  # Same limit as the server.
NO_ANSWER = 0  # Status when the server could not be reached or answered badly.


@dataclass(frozen=True, slots=True)
class Server:
    host: str = '127.0.0.1'
    port: int = 18087


def exchange(
    server: Server,
    method: str,
    path: str,
    token: str = '',
    body: dict[str, Any] | None = None,
    timeout_s: float = TIMEOUT_S,
) -> tuple[int, Any]:
    """Send one request; (status, JSON body). Raises OSError or FrameError."""
    frame = encode_request(method, path, token, body)
    with socket.create_connection((server.host, server.port), timeout_s) as sock:
        sock.settimeout(timeout_s)
        sock.sendall(frame)
        prefix = _read(sock, PREFIX_BYTES)
        payload = _read(sock, frame_size(prefix))
    return decode_response(prefix + payload)


def _read(sock: socket.socket, size: int) -> bytes:
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(min(size - len(data), 65536))
        if not chunk:
            raise FrameError('connection closed early')
        data.extend(chunk)
        if len(data) > PREFIX_BYTES + MAX_FRAME_BYTES:
            raise FrameError('too much data')
    return bytes(data)


class Courier(QObject):
    """Runs `exchange()` in the thread pool and calls back on the GUI thread.

    One long-lived QObject carries every answer back (queued signal), so no
    per-request Qt object can be deleted while a worker still uses it. The
    callback gets (status, body); status is NO_ANSWER (0) when the server is
    down, too slow or did not answer with a frame.
    """

    _done = pyqtSignal(int, int, object)  # job, status, body

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._jobs = itertools.count(1)
        self._callbacks: dict[int, Callable[[int, Any], None]] = {}
        self._done.connect(self._deliver)

    def send(self, server: Server, method: str, path: str, token: str,
             body: dict[str, Any] | None,
             on_done: Callable[[int, Any], None]) -> int:  # fmt: skip
        job = next(self._jobs)
        self._callbacks[job] = on_done
        args = (server, method, path, token, body)
        QThreadPool.globalInstance().start(lambda: self._run(job, args))
        return job

    def forget(self, job: int) -> None:
        """Drop the callback of a request whose answer no longer matters."""
        self._callbacks.pop(job, None)

    def _run(self, job: int, args: tuple) -> None:  # Worker thread.
        try:
            status, body = exchange(*args)
        except (OSError, FrameError, ValueError):
            status, body = NO_ANSWER, None
        try:
            self._done.emit(job, status, body)
        except RuntimeError:
            pass  # The app is closing and the courier is gone.

    def _deliver(self, job: int, status: int, body: Any) -> None:
        callback = self._callbacks.pop(job, None)
        if callback is not None:
            callback(status, body)
