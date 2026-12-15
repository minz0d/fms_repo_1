"""Route planning for the fleet: plan with the MOVE_TO, re-plan when blocked.

`plan_for()` gives `motion` the route to send with a MOVE_TO: the shortest way
on the lane graph that avoids lanes other vehicles stand on, or the plain
shortest way when avoiding them leaves no route. `RouteService.check()` runs
on each status report and each tick: when a lane ahead on a vehicle's route
is now occupied by another vehicle, a new route is planned from where it is
and sent as APPLY_ROUTE with the next revision number. The vehicle keeps its
MOVE_TO; only the way there changes (IF-04 route_revision_id / revision_no).
"""

from __future__ import annotations

import json
import logging
from datetime import datetime

from amo_main_control.application import motion
from amo_main_control.application.context import OPEN_COMMAND, FmsContext
from amo_main_control.application.ports import RoutePlan
from amo_main_control.application.records import Command, Vehicle
from amo_main_control.domain import routing as rules
from amo_main_control.domain.enums import (
    CommandStatus,
    CommandType,
    StopReason,
    VehicleState,
)

# An APPLY_ROUTE the vehicle is on, or about to take (not refused or superseded).
_ON_ROUTE = (*OPEN_COMMAND, CommandStatus.COMPLETED)

_log = logging.getLogger(__name__)


STANDING_MPS = 0.02  # Slower than this a vehicle blocks its lane; faster is traffic.
_DRIVING = frozenset(
    {VehicleState.TO_PICKUP, VehicleState.TO_DEST, VehicleState.TO_DEPOT}
)


def blocks(vehicle: Vehicle) -> bool:
    """A vehicle that will stand where it is for a while.

    Not one that is moving (traffic clears by itself), and not one on a drive
    that waits at a red light or for a junction or merge (it goes in seconds):
    a detour around those is longer than the wait. A vehicle boarding or
    alighting at a kerb, idle, or stopped by its guard or the operator blocks.
    """
    if abs(vehicle.speed_mps) >= STANDING_MPS:
        return False
    if vehicle.state not in _DRIVING:
        return True
    return vehicle.stopped and vehicle.stop_reason is not StopReason.INTERSECTION_WAIT


def lanes_of_vehicles(ctx: FmsContext, standing: bool = True) -> dict[int, str | None]:
    """The lane each connected vehicle stands on, from its last status pose.

    With `standing`, only vehicles that block (see `blocks`).
    """
    return {
        v.id: ctx.routes.lane_at(v.x_m, v.y_m, v.yaw_rad)
        for v in ctx.store.vehicles.values()
        if v.connected and (not standing or blocks(v))
    }


def occupied_for(ctx: FmsContext, vehicle: Vehicle) -> frozenset[str]:
    return rules.occupied_by_others(lanes_of_vehicles(ctx), vehicle.id)


def plan_for(ctx: FmsContext, vehicle: Vehicle, place_key: str) -> RoutePlan | None:
    """The route to send with a MOVE_TO, or None when the estimator has none.

    Avoids lanes other vehicles occupy; falls back to the plain shortest route
    (the vehicle still gets there, and `RouteService` re-plans on the way).
    """
    closed = occupied_for(ctx, vehicle)
    plan = None
    if closed:
        plan = ctx.routes.plan(
            vehicle.x_m, vehicle.y_m, vehicle.yaw_rad, place_key, closed
        )
    detour = plan is not None
    if plan is None:
        plan = ctx.routes.plan(vehicle.x_m, vehicle.y_m, vehicle.yaw_rad, place_key)
    if plan is None:
        return None
    ctx.event(
        'ROUTE_PLANNED',
        f'route-{vehicle.id}-{ctx.now().timestamp():.3f}',
        vehicle_id=vehicle.id,
        details={
            'target': place_key,
            'lanes': list(plan.lanes),
            'closed': sorted(closed),
            'avoids_others': detour,
            'eta_s': round(plan.seconds, 1),
        },
    )
    _log.info(
        'Route for %s to %s: %s%s',
        vehicle.vehicle_no,
        place_key,
        ' '.join(plan.lanes),
        f' (avoiding {sorted(closed)})' if detour else '',
    )
    return plan


def route_lanes(command: Command) -> tuple[str, ...]:
    lanes = command.params.get('route_lanes', '')
    return tuple(lanes.split()) if lanes else ()


def route_stops(command: Command) -> tuple[tuple[str, float], ...]:
    raw = command.params.get('route')
    if not raw:
        return ()
    return tuple((str(lane), float(s)) for lane, s in json.loads(raw))


class RouteService:
    def __init__(self, ctx: FmsContext) -> None:
        self.ctx = ctx
        self._checked: dict[int, datetime] = {}

    def current_route(self, vehicle: Vehicle, drive: Command) -> Command | None:
        """The command whose route the vehicle is on: the newest APPLY_ROUTE it
        took for this drive, else the drive itself (None if it carries no route)."""
        applied = [
            c
            for c in self.ctx.store.commands.values()
            if c.vehicle_id == vehicle.id
            and c.type is CommandType.APPLY_ROUTE
            and c.status in _ON_ROUTE
            and c.params.get('route_revision_id') == str(drive.id)
        ]
        if applied:
            return max(applied, key=lambda c: c.id)
        return drive if route_lanes(drive) else None

    def check(self, vehicle: Vehicle) -> Command | None:
        """Re-plan the vehicle's route if a lane ahead is now occupied.

        Call inside a transaction; returns the APPLY_ROUTE issued, if any.
        """
        ctx = self.ctx
        if not motion.is_ready(vehicle):
            return None
        drive = motion.latest_drive(ctx, vehicle)
        if drive is None or drive.status not in OPEN_COMMAND:
            return None
        current = self.current_route(vehicle, drive)
        if current is None:
            return None
        now = ctx.now()
        last = self._checked.get(vehicle.id)
        if (
            last is not None
            and (now - last).total_seconds() < ctx.settings.reroute_every_s
        ):
            return None
        here = ctx.routes.lane_at(vehicle.x_m, vehicle.y_m, vehicle.yaw_rad)
        occupied = occupied_for(ctx, vehicle)
        blocked = rules.blocked_lane(route_lanes(current), here, occupied)
        if blocked is None:
            return None
        self._checked[vehicle.id] = now
        target = drive.params.get('target_place_key', '')
        plan = ctx.routes.plan(
            vehicle.x_m, vehicle.y_m, vehicle.yaw_rad, target, occupied
        )
        if plan is None or plan.lanes == route_lanes(current):
            return None  # No way around: the vehicle's own guard handles the gap.
        revision_no = int(current.params.get('revision_no', '1')) + 1
        command = ctx.issue(
            vehicle,
            drive.dispatch_id,
            CommandType.APPLY_ROUTE,
            route=plan,
            route_revision_id=drive.id,
            revision_no=revision_no,
            target_place_key=target,
        )
        ctx.event(
            'ROUTE_CHANGED',
            f'reroute-{command.id}',
            vehicle_id=vehicle.id,
            dispatch_id=drive.dispatch_id or None,
            command_id=command.id,
            details={
                'blocked': blocked,
                'from': list(route_lanes(current)),
                'to': list(plan.lanes),
                'revision_no': revision_no,
            },
        )
        _log.info(
            'Vehicle %s re-routed around %s (revision %d)',
            vehicle.vehicle_no,
            blocked,
            revision_no,
        )
        return command

    def check_all(self) -> list[int]:
        """Route check for every vehicle (from the tick); returns command ids."""
        issued: list[int] = []
        with self.ctx.store.transaction() as store:
            for vehicle in list(store.vehicles.values()):
                command = self.check(vehicle)
                if command is not None:
                    issued.append(command.id)
        self.ctx.flush()
        return issued
