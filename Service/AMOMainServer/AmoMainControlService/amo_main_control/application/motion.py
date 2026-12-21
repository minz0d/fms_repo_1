"""The one place that sends a vehicle somewhere (MOVE_TO), with its route.

Services never send MOVE_TO directly. They change the ride or dispatch, then
call `resume()`, which works out where the vehicle should go from the records
and sends it only if the vehicle may move:
- connected (reports arriving),
- no restart approval pending (after a reconnect or an emergency stop),
- not stopped (operator STOP, obstacle, emergency stop).
A vehicle that may not move keeps its target; `resume()` runs again when it
may (RESUMED, restart approval, link restored).
"""

from __future__ import annotations

from dataclasses import dataclass

from amo_main_control.application.context import FmsContext
from amo_main_control.application.records import Command, Vehicle
from amo_main_control.application.routing import plan_for
from amo_main_control.domain import vehicle_state
from amo_main_control.domain.enums import (
    CommandStatus,
    CommandType,
    RequestStatus,
    TargetKind,
)
from amo_main_control.domain.enums import VehicleState as S

_TO_PICKUP_FROM = frozenset({S.IDLE, S.TO_DEPOT, S.TO_PICKUP})
# CHARGING / IDLE: rebooted with the passenger on board, then approved
# (proposed transitions 27, 28 in domain/vehicle_state.py).
_TO_DEST_FROM = frozenset({S.WAIT_BOARDING, S.TO_DEST, S.CHARGING, S.IDLE})
# Where a vehicle can still serve an unboarded ride.
CAN_SERVE_PICKUP = _TO_PICKUP_FROM | {S.WAIT_BOARDING}
_HOME_FROM = frozenset({S.TO_PICKUP, S.WAIT_BOARDING, S.TO_DEST, S.STOPPED_WAIT})
_OPEN = frozenset({CommandStatus.ISSUED, CommandStatus.ACCEPTED})


@dataclass(frozen=True, slots=True)
class Target:
    dispatch_id: int
    kind: TargetKind
    place_key: str


def is_ready(vehicle: Vehicle) -> bool:
    return vehicle.connected and not vehicle.awaiting_restart and not vehicle.stopped


def target_of(ctx: FmsContext, vehicle: Vehicle) -> Target | None:
    """Where the vehicle should be heading now, from the records."""
    store = ctx.store
    dispatch = store.open_dispatch_of_vehicle(vehicle.id)
    if dispatch is not None:
        request = store.requests[dispatch.request_id]
        if (
            request.status is RequestStatus.ASSIGNED
            and vehicle.state in _TO_PICKUP_FROM
        ):
            return Target(dispatch.id, TargetKind.PICKUP, request.pickup)
        if (
            request.status is RequestStatus.IN_PROGRESS
            and vehicle.state in _TO_DEST_FROM
        ):
            return Target(dispatch.id, TargetKind.DEST, request.destination)
        return None
    if vehicle.state in _HOME_FROM or vehicle.state is S.TO_DEPOT:
        return Target(0, TargetKind.DEPOT, ctx.home_for(vehicle))
    return None


def latest_drive(ctx: FmsContext, vehicle: Vehicle) -> Command | None:
    """The newest MOVE_TO sent to this vehicle in its current epoch."""
    drives = [
        c
        for c in ctx.store.commands.values()
        if c.vehicle_id == vehicle.id
        and c.epoch == vehicle.epoch
        and c.type is CommandType.MOVE_TO
    ]
    return max(drives, key=lambda c: c.id, default=None)


def _already_sent(ctx: FmsContext, vehicle: Vehicle, target: Target) -> bool:
    drive = latest_drive(ctx, vehicle)
    return (
        drive is not None
        and drive.status in _OPEN
        and drive.dispatch_id == target.dispatch_id
        and drive.params.get('target_kind') == target.kind
    )


def has_open_drive(ctx: FmsContext, vehicle: Vehicle, dispatch_id: int) -> bool:
    """True if the vehicle may still be executing a MOVE_TO for this dispatch."""
    drive = latest_drive(ctx, vehicle)
    return (
        drive is not None and drive.status in _OPEN and drive.dispatch_id == dispatch_id
    )


def send_home(ctx: FmsContext, vehicle: Vehicle) -> bool:
    """MOVE_TO home (the depot or a stand), e.g. after a cancelled pickup.

    Commands reach the vehicle in order on one reliable topic, so a MOVE_TO
    PICKUP it has not started yet is followed by this one. If the vehicle may
    not move now, `needs_home` makes the next `resume()` send it.
    """
    if not is_ready(vehicle):
        vehicle.needs_home = True
        return False
    vehicle.needs_home = False
    depot = ctx.home_for(vehicle)
    ctx.issue(
        vehicle,
        0,
        CommandType.MOVE_TO,
        route=plan_for(ctx, vehicle, depot),
        target_kind=TargetKind.DEPOT,
        target_place_key=depot,
    )
    return True


def resume(ctx: FmsContext, vehicle: Vehicle) -> bool:
    """Send MOVE_TO toward the current target if allowed (inside a transaction)."""
    if not is_ready(vehicle):
        return False
    has_dispatch = ctx.store.open_dispatch_of_vehicle(vehicle.id) is not None
    if vehicle.needs_home and not has_dispatch:
        if vehicle_state.find(vehicle.state, S.TO_DEPOT) is None:
            # No drive and no way home from here in the spec (e.g. IDLE away from
            # home after a restart): wait here for the next ride. Sending it home
            # made its STATE_CHANGED report invalid and, 5 s later, a
            # STATE_MISMATCH that held it at the next pickup (track 2026-12-17).
            vehicle.needs_home = False
            return False
        return send_home(ctx, vehicle)  # FMS state may be stale; go home anyway.
    vehicle.needs_home = False
    target = target_of(ctx, vehicle)
    if target is None or _already_sent(ctx, vehicle, target):
        return False
    ctx.issue(
        vehicle,
        target.dispatch_id,
        CommandType.MOVE_TO,
        route=plan_for(ctx, vehicle, target.place_key),
        target_kind=target.kind,
        target_place_key=target.place_key,
    )
    return True
