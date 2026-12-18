"""Ride requests from the app: accept (idempotent) and cancel before boarding.

Prepayment is not part of this stage: an accepted request counts as paid.
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.records import RideRequest
from amo_main_control.domain import request_state
from amo_main_control.domain.enums import (
    DispatchStatus,
    EndReason,
    RequestStatus,
)


class RideError(Exception):
    """Base for errors the HTTP layer maps to a status code."""

    code = 'RIDE_ERROR'


class InvalidRide(RideError):
    code = 'INVALID_RIDE'  # 400


class IdempotencyConflict(RideError):
    code = 'IDEMPOTENCY_CONFLICT'  # 409


class NotFound(RideError):
    code = 'NOT_FOUND'  # 404


class AlreadyBoarded(RideError):
    code = 'BOARDED'  # 409


class RideService:
    def __init__(self, ctx: FmsContext, dispatch: DispatchService) -> None:
        self.ctx = ctx
        self.dispatch = dispatch

    def request_ride(
        self, user_id: int, idempotency_key: str, pickup: str, destination: str
    ) -> RideRequest:
        if not idempotency_key or not pickup or not destination:
            raise InvalidRide('idempotencyKey, pickup and destination are required')
        if pickup == destination:
            raise InvalidRide('pickup and destination must differ')
        stands = self.ctx.routes.places_of('stand')
        if pickup in stands or destination in stands:
            raise InvalidRide('a waiting stand is not a ride stop')
        if self.ctx.routes.between(pickup, destination) is None:
            raise InvalidRide(f'no route from {pickup} to {destination}')
        with self.ctx.store.transaction() as store:
            for existing in store.requests.values():
                if (existing.user_id, existing.idempotency_key) != (
                    user_id,
                    idempotency_key,
                ):
                    continue
                if (existing.pickup, existing.destination) != (pickup, destination):
                    raise IdempotencyConflict('same key, different request')
                return existing
            request = RideRequest(
                id=store.next_id(),
                user_id=user_id,
                idempotency_key=idempotency_key,
                pickup=pickup,
                destination=destination,
                received_at=self.ctx.now(),
            )
            store.requests[request.id] = request
            self.ctx.event(
                'REQUEST_RECEIVED', f'request-{request.id}', request_id=request.id
            )
        self.dispatch.try_dispatch()
        return request

    def cancel(self, request_id: int, user_id: int) -> RideRequest:
        ctx = self.ctx
        with ctx.store.transaction() as store:
            request = store.requests.get(request_id)
            if request is None or request.user_id != user_id:
                raise NotFound(f'request {request_id}')
            if request.status is RequestStatus.CANCELLED:
                return request
            if request.status not in request_state.CANCELLABLE:
                raise AlreadyBoarded(f'request {request_id} is {request.status}')
            request.status = request_state.advance(
                request.status, RequestStatus.CANCELLED
            )
            dispatch = store.open_dispatch_of_request(request_id)
            if dispatch is not None:
                dispatch.status = DispatchStatus.CANCELLED
                dispatch.ended_at = ctx.now()
                dispatch.end_reason = EndReason.USER_CANCELLED
                vehicle = store.vehicles[dispatch.vehicle_id]
                # The vehicle may not have started the pickup drive yet (still
                # IDLE here), so override it explicitly instead of from state.
                if motion.has_open_drive(ctx, vehicle, dispatch.id):
                    motion.send_home(ctx, vehicle)
                else:
                    motion.resume(ctx, vehicle)
            ctx.event(
                'REQUEST_CANCELLED', f'cancel-{request_id}', request_id=request_id
            )
        ctx.flush()
        self.dispatch.try_dispatch()  # The freed vehicle may serve someone else.
        return request
