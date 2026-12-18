"""Dispatch: give waiting ride requests a vehicle, and take it back when it fails.

Runs on events, not on a timer: a new request, a vehicle becoming IDLE or
TO_DEPOT, a released dispatch, a restored link or approved restart
(FMS 동작 명세, 배차 규칙 5). The vehicle is sent through `motion.resume()`.
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.records import (
    Command,
    Dispatch,
    RideRequest,
    Vehicle,
)
from amo_main_control.domain import dispatch_policy as policy
from amo_main_control.domain import request_state
from amo_main_control.domain.enums import (
    CommandType,
    DispatchStatus,
    EndReason,
    RequestStatus,
    VehicleState,
)

WAITING = (RequestStatus.RECEIVED, RequestStatus.WAITING_DISPATCH)
# Lookahead: states in which the time left on the current ride can be told.
_JOB_STATES = frozenset(
    {
        VehicleState.TO_PICKUP,
        VehicleState.WAIT_BOARDING,
        VehicleState.TO_DEST,
        VehicleState.STOPPED_WAIT,
    }
)


class DispatchService:
    def __init__(self, ctx: FmsContext) -> None:
        self.ctx = ctx

    def try_dispatch(self) -> list[int]:
        """Assign as many waiting requests as possible; return new dispatch ids."""
        ctx = self.ctx
        assigned: list[int] = []
        reserved: set[int] = set()  # Busy vehicles an earlier request waits for.
        with ctx.store.transaction() as store:
            waiting = [r for r in store.requests.values() if r.status in WAITING]
            queue = [policy.QueuedRequest(r.id, r.received_at) for r in waiting]
            for request_id in policy.service_order(queue):
                dispatch = self._assign(store.requests[request_id], reserved)
                if dispatch is not None:
                    assigned.append(dispatch.id)
        ctx.flush()
        return assigned

    def release(self, dispatch: Dispatch, cause: str) -> bool:
        """Give a ride back to the queue if nobody has boarded yet.

        Call inside a transaction. With a passenger on board the dispatch
        stays: the vehicle continues after the operator's approval. A vehicle
        that may still be heading to the released pickup is sent home, now or
        as soon as it may move (`needs_home`).
        """
        ctx, store = self.ctx, self.ctx.store
        request = store.requests[dispatch.request_id]
        if dispatch.status is not DispatchStatus.ASSIGNED:
            return False
        if request.status is not RequestStatus.ASSIGNED:
            return False
        vehicle = store.vehicles[dispatch.vehicle_id]
        heading_there = motion.has_open_drive(ctx, vehicle, dispatch.id)
        dispatch.status, dispatch.ended_at = DispatchStatus.CANCELLED, ctx.now()
        dispatch.end_reason = EndReason.REASSIGNED
        request.status = request_state.advance(
            request.status, RequestStatus.WAITING_DISPATCH
        )
        ctx.event(
            'DISPATCH_ENDED',
            f'release-{dispatch.id}',
            vehicle_id=vehicle.id,
            request_id=request.id,
            dispatch_id=dispatch.id,
            details={'end_reason': EndReason.REASSIGNED, 'cause': cause},
        )
        if heading_there:
            motion.send_home(ctx, vehicle)
        else:
            motion.resume(ctx, vehicle)
        return True

    def drive_failed(self, command: Command, cause: str) -> None:
        """The vehicle will not do this command (refused, failed, unsent, lost).

        The vehicle is held for the operator (NEEDS_OPERATOR): no new drive and
        no dispatch until approved; approval resends the current drive. A ride
        nobody has boarded goes back to the queue. Older, superseded drives
        are ignored, and so is a refused APPLY_ROUTE: the vehicle keeps driving
        its MOVE_TO on the route it has.
        """
        ctx = self.ctx
        if command.type is CommandType.APPLY_ROUTE:
            return
        with ctx.store.transaction() as store:
            vehicle = store.vehicles.get(command.vehicle_id)
            if vehicle is None:
                return
            if command.type is CommandType.MOVE_TO:
                latest = motion.latest_drive(ctx, vehicle)
                if latest is None or latest.id != command.id:
                    return
            vehicle.awaiting_restart = True
            ctx.event(
                'NEEDS_OPERATOR',
                f'operator-{command.id}-{cause}',
                vehicle_id=vehicle.id,
                command_id=command.id,
                dispatch_id=command.dispatch_id or None,
                details={'cause': cause, 'command': command.type, **command.params},
            )
            dispatch = store.dispatches.get(command.dispatch_id)
            if command.type is CommandType.MOVE_TO and dispatch is not None:
                self.release(dispatch, cause)
        ctx.flush()
        self.try_dispatch()

    def _job_left(self, vehicle: Vehicle) -> tuple[float, str] | None:
        """(seconds until the vehicle's current ride ends, where it ends), if it
        is on a ride whose remaining time can be told and is within the lookahead."""
        ctx, store = self.ctx, self.ctx.store
        dispatch = store.open_dispatch_of_vehicle(vehicle.id)
        if dispatch is None or vehicle.state not in _JOB_STATES:
            return None
        request = store.requests[dispatch.request_id]
        routes, dwell = ctx.routes, ctx.settings.dwell_s
        trip = routes.between(request.pickup, request.destination)
        if vehicle.state is VehicleState.TO_PICKUP:
            leg = routes.from_pose(vehicle.x_m, vehicle.y_m, request.pickup)
            parts = [leg, dwell, trip, dwell]
        elif vehicle.state is VehicleState.WAIT_BOARDING:
            parts = [dwell, trip, dwell]
        elif vehicle.state is VehicleState.TO_DEST:
            leg = routes.from_pose(vehicle.x_m, vehicle.y_m, request.destination)
            parts = [leg, dwell]
        else:  # STOPPED_WAIT: the passenger is getting off.
            parts = [dwell]
        if any(p is None for p in parts):
            return None
        left = float(sum(parts))  # type: ignore[arg-type]
        if left > ctx.settings.lookahead_s:
            return None
        return left, request.destination

    def _candidate(self, vehicle: Vehicle, pickup: str) -> policy.Candidate:
        ctx, store = self.ctx, self.ctx.store
        busy = store.open_dispatch_of_vehicle(vehicle.id) is not None
        eta = ctx.routes.from_pose(vehicle.x_m, vehicle.y_m, pickup)
        busy_for = None
        if busy:
            job = self._job_left(vehicle)
            if job is not None:
                left, ends_at = job
                after = ctx.routes.between(ends_at, pickup)
                busy_for = left if after is not None else None
                eta = left + after if after is not None else None
        # Inside the depot yard a vehicle can only go on to its bay: leaving
        # needs the turn at the aisle end (KC-154). It is not sent elsewhere.
        in_yard = (
            vehicle.state is VehicleState.TO_DEPOT
            and ctx.routes.lane_at(vehicle.x_m, vehicle.y_m, vehicle.yaw_rad)
            in ctx.routes.yard_lanes()
        )
        return policy.Candidate(
            vehicle_id=vehicle.id,
            state=VehicleState.PARKING if in_yard else vehicle.state,
            dispatch_enabled=vehicle.dispatch_enabled,
            connected=vehicle.connected,
            paused=vehicle.awaiting_restart or vehicle.stopped,
            has_open_dispatch=busy,
            battery_percent=vehicle.battery.percent,
            pickup_eta_s=eta,
            busy_for_s=busy_for,
        )

    def _assign(self, request: RideRequest, reserved: set[int]) -> Dispatch | None:
        ctx, store = self.ctx, self.ctx.store
        routes = ctx.routes
        trip_s = routes.between(request.pickup, request.destination) or 0.0
        return_s = routes.between(request.destination, ctx.settings.depot_place_key)
        candidates = [
            self._candidate(v, request.pickup)
            for v in store.vehicles.values()
            if v.id not in reserved
        ]
        decision = policy.pick(
            candidates,
            trip_s,
            return_s or 0.0,
            ctx.settings.energy,
            ctx.settings.reserve_margin_s,
        )
        details = {'rejected': {str(k): v for k, v in decision.rejected.items()}}
        if decision.vehicle_id is None:
            if request.status is RequestStatus.RECEIVED:
                request.status = RequestStatus.WAITING_DISPATCH
            request.wait_reason = decision.wait_reason
            if decision.reserved_vehicle_id is not None:
                reserved.add(decision.reserved_vehicle_id)
                ctx.event(
                    'DISPATCH_RESERVED',
                    f'reserve-{request.id}-{decision.reserved_vehicle_id}',
                    vehicle_id=decision.reserved_vehicle_id,
                    request_id=request.id,
                    details={**details, 'pickup_eta_s': decision.pickup_eta_s},
                )
            return None
        vehicle = store.vehicles[decision.vehicle_id]
        dispatch = Dispatch(
            id=store.next_id(),
            request_id=request.id,
            vehicle_id=vehicle.id,
            assigned_at=ctx.now(),
            pickup_eta_s=decision.pickup_eta_s,
        )
        store.dispatches[dispatch.id] = dispatch
        request.status = request_state.advance(request.status, RequestStatus.ASSIGNED)
        request.wait_reason = None
        details['pickup_eta_s'] = decision.pickup_eta_s
        ctx.event(
            'DISPATCH_ASSIGNED',
            f'dispatch-{dispatch.id}',
            vehicle_id=vehicle.id,
            request_id=request.id,
            dispatch_id=dispatch.id,
            details=details,
        )
        motion.resume(ctx, vehicle)
        return dispatch
