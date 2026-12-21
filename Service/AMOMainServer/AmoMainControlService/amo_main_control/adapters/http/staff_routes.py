"""Routes for staff (the PyQt FMS): sign-in, snapshot and operator commands.

Ride routes let staff enter a ride and confirm boarding or alighting by hand
while the customer app (IF-01) and the vision check (SR-009) are not connected.
The ride belongs to the staff account that entered it.

Every route but login needs `Authorization: Bearer <token>` from login.
Commands answer 202: the vehicle has been sent the command, which is not the
same as the vehicle having done it. The snapshot shows what it did.
"""

# No `from __future__ import annotations`: FastAPI must resolve the local
# `Staff` alias inside staff_router() when the routes are defined.

from dataclasses import dataclass
from typing import Annotated, Any

from fastapi import APIRouter, Depends, Header, HTTPException
from pydantic import BaseModel, Field

from amo_main_control.application.auth import AuthService, Principal
from amo_main_control.application.operator_service import OperatorService
from amo_main_control.application.perception_service import PerceptionService
from amo_main_control.application.ports import OperationsReader
from amo_main_control.application.ride_service import RideService
from amo_main_control.domain.enums import CheckKind


@dataclass(frozen=True, slots=True)
class StaffApi:
    auth: AuthService
    operations: OperationsReader | None = None  # None: no snapshot source yet.
    operator: OperatorService | None = None  # None: no vehicle link yet.
    rides: RideService | None = None
    perception: PerceptionService | None = None


class LoginBody(BaseModel):
    email: str = Field(min_length=3, max_length=254)
    password: str = Field(min_length=1, max_length=200)


class DispatchBody(BaseModel):
    enabled: bool


class RideBody(BaseModel):
    pickup: str = Field(min_length=1, max_length=32)
    destination: str = Field(min_length=1, max_length=32)
    idempotencyKey: str = Field(min_length=1, max_length=64)


class CheckBody(BaseModel):
    checkKind: CheckKind


def staff_router(staff: StaffApi) -> APIRouter:
    router = APIRouter(prefix='/api')

    def principal(authorization: Annotated[str, Header()] = '') -> Principal:
        return staff.auth.verify(authorization)

    Staff = Annotated[Principal, Depends(principal)]

    def operator() -> OperatorService:
        if staff.operator is None:
            raise HTTPException(503, 'VEHICLE_LINK_NOT_READY')
        return staff.operator

    @router.post('/auth/login')
    def login(body: LoginBody) -> dict[str, Any]:
        signed = staff.auth.login(body.email, body.password)
        return {
            'token': signed.token,
            'expiresAt': signed.expires_at.isoformat().replace('+00:00', 'Z'),
            'account': {
                'id': signed.account.id,
                'name': signed.account.name,
                'role': signed.account.role,
            },
        }

    @router.post('/auth/logout', status_code=204)
    def logout(who: Staff) -> None:
        staff.auth.logout(who)

    @router.get('/operations')
    def operations(who: Staff) -> dict[str, Any]:
        if staff.operations is None:
            raise HTTPException(503, 'OPERATIONS_NOT_CONFIGURED')
        return staff.operations()

    @router.post('/vehicles/{vehicle_id}/stop', status_code=202)
    def stop(vehicle_id: int, who: Staff) -> dict[str, int]:
        return {'commandId': operator().stop(vehicle_id, who.account_id)}

    @router.post('/vehicles/{vehicle_id}/resume', status_code=202)
    def resume(vehicle_id: int, who: Staff) -> dict[str, int]:
        return {'commandId': operator().resume(vehicle_id, who.account_id)}

    @router.post('/vehicles/{vehicle_id}/restart-approval', status_code=202)
    def approve(vehicle_id: int, who: Staff) -> dict[str, bool]:
        operator().approve_restart(vehicle_id, who.account_id)
        return {'approved': True}

    @router.post('/vehicles/{vehicle_id}/recall', status_code=202)
    def recall(vehicle_id: int, who: Staff) -> dict[str, bool]:
        operator().recall(vehicle_id, who.account_id)
        return {'recalled': True}

    @router.put('/vehicles/{vehicle_id}/dispatch-enabled')
    def set_dispatch(
        vehicle_id: int, body: DispatchBody, who: Staff
    ) -> dict[str, bool]:
        operator().set_dispatch(vehicle_id, body.enabled, who.account_id)
        return {'dispatchEnabled': body.enabled}

    def rides() -> tuple[RideService, PerceptionService]:
        if staff.rides is None or staff.perception is None:
            raise HTTPException(503, 'VEHICLE_LINK_NOT_READY')
        return staff.rides, staff.perception

    @router.post('/rides', status_code=201)
    def request_ride(body: RideBody, who: Staff) -> dict[str, Any]:
        service, _ = rides()
        request = service.request_ride(
            who.account_id, body.idempotencyKey, body.pickup, body.destination
        )
        return {'requestId': request.id, 'requestStatus': str(request.status)}

    @router.post('/rides/{request_id}/cancellations', status_code=202)
    def cancel_ride(request_id: int, who: Staff) -> dict[str, str]:
        service, _ = rides()
        request = service.cancel(request_id, who.account_id)
        return {'requestStatus': str(request.status)}

    @router.post('/rides/{request_id}/passenger-checks', status_code=202)
    def passenger_check(request_id: int, body: CheckBody, who: Staff) -> dict:
        _, perception = rides()
        perception.confirm_by_operator(request_id, body.checkKind, who.account_id)
        return {'checkKind': str(body.checkKind), 'result': 'CONFIRMED'}

    return router
