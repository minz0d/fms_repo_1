"""FastAPI app factory.

The same app serves HTTP (port 18088) and, framed, TCP (port 18087); each port
lets through only its own routes (adapters/tcp/gateway.py). Route handlers are
plain `def` functions; FastAPI runs them in a worker thread.
"""

from __future__ import annotations

from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse

from amo_main_control.adapters.db.accounts import AccountsUnavailable
from amo_main_control.adapters.http.staff_routes import StaffApi, staff_router
from amo_main_control.application.auth import AuthError
from amo_main_control.application.operator_service import OperatorRefused
from amo_main_control.application.ports import SnapshotUnavailable
from amo_main_control.application.ride_service import NotFound, RideError

_ERRORS: tuple[tuple[type[Exception], int, str | None], ...] = (
    (AuthError, 401, 'UNAUTHORIZED'),
    (AccountsUnavailable, 503, 'DATABASE_UNAVAILABLE'),
    (SnapshotUnavailable, 503, 'DATABASE_UNAVAILABLE'),
    (NotFound, 404, 'NOT_FOUND'),
    (OperatorRefused, 409, None),  # The refusal code itself.
    (RideError, 400, None),
)


def create_app(staff: StaffApi | None = None) -> FastAPI:
    """Without `staff` only the health check is served."""
    app = FastAPI(title='AMoDE Main Control', version='0.1.0')

    @app.get('/api/health')
    def health() -> dict[str, str]:
        return {'status': 'UP'}

    if staff is not None:
        app.include_router(staff_router(staff))
    for kind, status, code in _ERRORS:
        app.add_exception_handler(kind, _handler(status, code))
    return app


def _handler(status: int, code: str | None):
    async def handle(request: Request, error: Exception) -> JSONResponse:
        detail = code or getattr(error, 'code', 'ERROR')
        return JSONResponse({'detail': detail}, status_code=status)

    return handle
