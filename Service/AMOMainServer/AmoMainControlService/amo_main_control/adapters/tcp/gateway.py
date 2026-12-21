"""asyncio TCP server that hands each framed request to the FastAPI app.

The routes live once, in the FastAPI app; this server only frames them. Each
port has its own list of allowed routes, so a path the FMS does not need is
404 here even if the app has it. Nothing is read before the length prefix is
checked, and a client that stalls is cut off after `timeout_s`.
"""

from __future__ import annotations

import asyncio
import logging
import re
from collections.abc import Iterable
from dataclasses import dataclass

from amo_main_control.adapters.tcp.asgi import call_app
from amo_main_control.adapters.tcp.frame import (
    FrameError,
    error_frame,
    parse_request,
    read_frame,
    response_frame,
)

_log = logging.getLogger(__name__)

# The PyQt FMS (and later the Admin) on port 18087.
FMS_ROUTES = (
    ('POST', r'/api/auth/login'),
    ('POST', r'/api/auth/logout'),
    ('GET', r'/api/operations'),
    ('POST', r'/api/vehicles/\d{1,18}/(stop|resume|restart-approval|recall)'),
    ('PUT', r'/api/vehicles/\d{1,18}/dispatch-enabled'),
    ('POST', r'/api/rides'),
    ('POST', r'/api/rides/\d{1,18}/(cancellations|passenger-checks)'),
)


@dataclass(frozen=True, slots=True)
class Route:
    method: str
    pattern: re.Pattern[str]


def routes(table: Iterable[tuple[str, str]]) -> tuple[Route, ...]:
    return tuple(Route(m, re.compile(p)) for m, p in table)


class TcpGateway:
    def __init__(
        self,
        app,
        allowed: tuple[Route, ...],
        host: str,
        port: int,
        timeout_s: float = 10.0,
    ) -> None:
        self.app = app
        self.allowed = allowed
        self.host = host
        self.port = port
        self.timeout_s = timeout_s
        self._server: asyncio.Server | None = None

    async def start(self) -> None:
        self._server = await asyncio.start_server(self._serve, self.host, self.port)
        sockets = self._server.sockets or []
        if sockets and self.port == 0:  # Tests ask for a free port.
            self.port = sockets[0].getsockname()[1]
        _log.info('TCP gateway listening on %s:%s', self.host, self.port)

    async def close(self) -> None:
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
            self._server = None

    async def _serve(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        try:
            async with asyncio.timeout(self.timeout_s):
                answer = await self._answer(reader, writer.get_extra_info('peername'))
                if answer:
                    writer.write(answer)
                    await writer.drain()
        except (TimeoutError, ConnectionError, asyncio.IncompleteReadError):
            pass  # The client went away or stalled; nothing more to say.
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except ConnectionError:
                pass

    async def _answer(self, reader: asyncio.StreamReader, peer) -> bytes:
        try:
            request = parse_request(await read_frame(reader))
        except FrameError as error:
            return error_frame(error.status, error.code)
        if not self._allowed(request.method, request.path):
            return error_frame(404, 'NOT_FOUND')
        try:
            status, body, content_type = await call_app(
                self.app, request, peer, (self.host, self.port)
            )
            return response_frame(status, body, content_type)
        except FrameError as error:
            return error_frame(error.status, error.code)
        except Exception:
            _log.exception('TCP request %s %s failed', request.method, request.path)
            return error_frame(500, 'INTERNAL_ERROR')

    def _allowed(self, method: str, path: str) -> bool:
        return any(
            r.method == method and r.pattern.fullmatch(path) for r in self.allowed
        )
