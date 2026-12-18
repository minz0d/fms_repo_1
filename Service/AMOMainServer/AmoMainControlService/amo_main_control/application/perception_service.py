"""IF-09 passenger checks: boarding starts the ride, alighting ends it.

The vision side (or the "출발" button fallback) has already matched the person
to the caller; this service checks the ride and vehicle are in the right state.
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.ride_service import RideError
from amo_main_control.domain import request_state
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    DispatchStatus,
    EndReason,
    RequestStatus,
    VehicleState,
)


class CheckRejected(RideError):
    code = 'CHECK_REJECTED'  # 409


_EXPECTED = {
    CheckKind.BOARDING: (RequestStatus.ASSIGNED, VehicleState.WAIT_BOARDING),
    CheckKind.ALIGHTING: (RequestStatus.IN_PROGRESS, VehicleState.STOPPED_WAIT),
}


class PerceptionService:
    def __init__(self, ctx: FmsContext, dispatch: DispatchService) -> None:
        self.ctx = ctx
        self.dispatch = dispatch

    def on_passenger_check(
        self,
        request_id: int,
        vehicle_id: int,
        kind: CheckKind,
        result: CheckResult,
        result_key: str,
    ) -> None:
        """result_key: the sender's id for this judgement (IF-09 `resultKey`).

        Every judgement is kept (a MISMATCH and a later CONFIRMED are two
        records); the same result_key again changes nothing.
        """
        ctx = self.ctx
        key = f'check-{request_id}-{result_key}'
        with ctx.store.transaction() as store:
            if ('MAIN_CONTROL', key) in store.event_keys:
                return
            request = store.requests.get(request_id)
            dispatch = store.open_dispatch_of_request(request_id)
            if request is None or dispatch is None or dispatch.vehicle_id != vehicle_id:
                raise CheckRejected('not the current dispatch of this ride')
            vehicle = store.vehicles[vehicle_id]
            if (request.status, vehicle.state) != _EXPECTED[kind]:
                raise CheckRejected(f'{kind} while {request.status}/{vehicle.state}')
            ctx.event(
                f'PASSENGER_{kind}',
                key,
                vehicle_id=vehicle_id,
                request_id=request_id,
                dispatch_id=dispatch.id,
                details={'result': str(result)},
            )
            if result is not CheckResult.CONFIRMED:
                return
            if kind is CheckKind.BOARDING:
                request.status = request_state.advance(
                    request.status, RequestStatus.IN_PROGRESS
                )
            else:
                request.status = request_state.advance(
                    request.status, RequestStatus.COMPLETED
                )
                dispatch.status = DispatchStatus.COMPLETED
                dispatch.ended_at = ctx.now()
                dispatch.end_reason = EndReason.TRIP_COMPLETED
            # Departs only if the vehicle may move; otherwise on RESUMED or
            # restart approval (motion.resume).
            motion.resume(ctx, vehicle)
        ctx.flush()

    def confirm_by_operator(
        self, request_id: int, kind: CheckKind, account_id: int
    ) -> None:
        """The "출발" fallback: staff confirm boarding or alighting by hand.

        Used while the vision check (SR-009) is not connected. Same rules as a
        vision result; the key names the account, so it is kept apart.
        """
        with self.ctx.store.transaction() as store:
            dispatch = store.open_dispatch_of_request(request_id)
            if dispatch is None:
                raise CheckRejected(f'request {request_id} has no vehicle')
            vehicle_id = dispatch.vehicle_id
        self.on_passenger_check(
            request_id,
            vehicle_id,
            kind,
            CheckResult.CONFIRMED,
            f'operator-{account_id}-{kind}',
        )
