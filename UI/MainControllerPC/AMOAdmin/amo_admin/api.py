"""The FMS session: sign-in, a snapshot every second, operator commands.

Every request runs in the thread pool (net/client.py); results come back as Qt
signals on the GUI thread. The token lives only in memory and is dropped on
sign-out or when the server answers 401 (expired, revoked, account suspended).
"""

from __future__ import annotations

from typing import Any

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from amo_admin import model
from amo_admin.net.client import NO_ANSWER, Courier, Server

POLL_MS = 1000

# Operator commands: action -> (method, path template, body)
COMMANDS: dict[str, tuple[str, str]] = {
    'stop': ('POST', '/api/vehicles/{id}/stop'),
    'resume': ('POST', '/api/vehicles/{id}/resume'),
    'restart-approval': ('POST', '/api/vehicles/{id}/restart-approval'),
    'recall': ('POST', '/api/vehicles/{id}/recall'),
    'dispatch-enabled': ('PUT', '/api/vehicles/{id}/dispatch-enabled'),
}


class FmsApi(QObject):
    signed_in = pyqtSignal(dict)  # account {id, name, role}
    sign_in_failed = pyqtSignal(str)  # detail code or NO_ANSWER
    signed_out = pyqtSignal(str)  # why: LOGOUT, EXPIRED
    snapshot = pyqtSignal(object)  # model.Snapshot
    link = pyqtSignal(bool)  # False while the server does not answer
    # action, vehicle id, HTTP status (0: no answer), detail code or ''
    command_done = pyqtSignal(str, int, int, str)

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.server = Server()
        self.token = ''
        self.account: dict[str, Any] = {}
        self._courier = Courier(self)
        self._polling: int | None = None  # Job id of the poll in flight.
        self._timer = QTimer(self)
        self._timer.setInterval(POLL_MS)
        self._timer.timeout.connect(self.refresh)

    # Sign-in and session
    def sign_in(self, server: Server, email: str, password: str) -> None:
        self.server = server
        body = {'email': email, 'password': password}
        self._send('POST', '/api/auth/login', body, self._on_login, token='')

    def _on_login(self, status: int, body: Any) -> None:
        if status != 200 or not isinstance(body, dict) or 'token' not in body:
            self.sign_in_failed.emit(_detail(status, body))
            return
        self.token = body['token']
        self.account = body.get('account') or {}
        self.signed_in.emit(self.account)
        self._timer.start()
        self.refresh()

    def sign_out(self) -> None:
        if self.token:
            self._send('POST', '/api/auth/logout', None, lambda *_: None)
        self._end('LOGOUT')

    def _end(self, why: str) -> None:
        self._timer.stop()
        if self._polling is not None:
            self._courier.forget(self._polling)
        self.token, self.account, self._polling = '', {}, None
        self.signed_out.emit(why)

    # Snapshot polling
    def refresh(self) -> None:
        if not self.token or self._polling is not None:
            return  # One poll at a time; a slow server is not flooded.
        self._polling = self._send('GET', '/api/operations', None, self._on_snapshot)

    def _on_snapshot(self, status: int, body: Any) -> None:
        self._polling = None
        if status == 401:
            self._end('EXPIRED')
            return
        self.link.emit(status == 200)
        if status == 200:
            try:
                self.snapshot.emit(model.parse(body))
            except ValueError:
                self.link.emit(False)

    # Operator commands
    def command(self, action: str, vehicle_id: int, **body: Any) -> None:
        method, path = COMMANDS[action]
        self._send(
            method,
            path.format(id=int(vehicle_id)),
            body or None,
            lambda s, b: self._on_command(action, vehicle_id, s, b),
        )

    def _on_command(self, action: str, vehicle_id: int, status: int, body) -> None:
        if status == 401:
            self._end('EXPIRED')
            return
        detail = '' if 200 <= status < 300 else _detail(status, body)
        self.command_done.emit(action, vehicle_id, status, detail)
        self.refresh()  # Show the effect without waiting for the next tick.

    def _send(self, method, path, body, on_done, token=None) -> int:
        token = self.token if token is None else token
        return self._courier.send(self.server, method, path, token, body, on_done)


def _detail(status: int, body: Any) -> str:
    if status == NO_ANSWER:
        return 'NO_ANSWER'
    if isinstance(body, dict) and isinstance(body.get('detail'), str):
        return body['detail']
    return f'HTTP_{status}'
