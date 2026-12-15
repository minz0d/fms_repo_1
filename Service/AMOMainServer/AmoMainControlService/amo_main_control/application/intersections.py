"""Hold vehicles at junction and merge entries while another vehicle is in the zone.

Runs on every status report and tick (like routing). The zones come from the
map through the route estimator (`conflict_zones()`); an estimator without a
map has none, and nothing is held. Holding is a STOP command with reason
INTERSECTION_WAIT, releasing a RESUME; the vehicle reports STOPPED / RESUMED
as for an operator stop, so `Vehicle.stopped` and the screen stay truthful.
An operator's own `resume` also releases a held vehicle; the service then
treats it as released. The service never undoes an operator: it sends RESUME
only while its own STOP is the vehicle's latest stop or resume command, and
never to a vehicle waiting for restart approval.

With `FmsSettings.junction_rule` 'reservation' the order comes from
`domain/reservations.py` instead: the vehicles approaching a zone on their
routes are put in order, one that has no room to leave the zone is not let in,
and a passenger ride goes first. Commands, events and safety are the same.
"""

from __future__ import annotations

import logging

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.records import Vehicle
from amo_main_control.application.routing import RouteService, blocks, route_lanes
from amo_main_control.domain import intersections as rules
from amo_main_control.domain import reservations as booking
from amo_main_control.domain.enums import CommandType, StopReason, VehicleState

# Vehicles on a drive: only these are about to enter a zone.
_DRIVING = frozenset(
    {VehicleState.TO_PICKUP, VehicleState.TO_DEST, VehicleState.TO_DEPOT}
)
_HOLD = str(StopReason.INTERSECTION_WAIT)
_PRIORITY = {
    VehicleState.TO_DEST: booking.PASSENGER,
    VehicleState.TO_PICKUP: booking.PICKUP,
    VehicleState.TO_DEPOT: booking.EMPTY,
}
SLOW_MPS = 0.05  # A slower vehicle's time to the line is told at this speed.

_log = logging.getLogger(__name__)


class IntersectionService:
    def __init__(self, ctx: FmsContext, routing: RouteService | None = None) -> None:
        self.ctx = ctx
        self.routing = routing or RouteService(ctx)
        self.zones = tuple(ctx.routes.conflict_zones())
        self.reserving = ctx.settings.junction_rule == 'reservation'
        state = booking.Reservation if self.reserving else rules.ZoneState
        self.states = {z.key: state() for z in self.zones}
        self.holding: set[int] = set()  # Vehicles we sent STOP and not yet RESUME.
        self.t0 = ctx.now()

    def _positions(self) -> dict[int, rules.Position | None]:
        return {
            v.id: self.ctx.routes.locate(v.x_m, v.y_m, v.yaw_rad)
            for v in self.ctx.store.vehicles.values()
            if v.connected and v.epoch
        }

    def _vehicle(self, vehicle_id: int) -> Vehicle:
        return self.ctx.store.vehicles[vehicle_id]

    def _ours(self, vehicle: Vehicle) -> bool:
        """True if our hold is the vehicle's latest stop/resume in this epoch."""
        latest = max(
            (
                c
                for c in self.ctx.store.commands.values()
                if c.vehicle_id == vehicle.id
                and c.epoch == vehicle.epoch
                and c.type in (CommandType.STOP, CommandType.RESUME)
            ),
            key=lambda c: c.id,
            default=None,
        )
        return (
            latest is not None
            and latest.type is CommandType.STOP
            and latest.params.get('reason_code') == _HOLD
        )

    def _route_ahead(self, vehicle: Vehicle, lane: str) -> tuple[str, ...] | None:
        """The lanes of the vehicle's route after `lane`; None without a route."""
        drive = motion.latest_drive(self.ctx, vehicle)
        current = self.routing.current_route(vehicle, drive) if drive else None
        lanes = route_lanes(current) if current else ()
        if lane not in lanes:
            return None
        return lanes[lanes.index(lane) + 1 :]

    def _exit_clear(self, zone, vehicle: Vehicle, ahead: tuple[str, ...]) -> bool:
        """No standing vehicle within `exit_room_m` past the zone on this route."""
        room, routes = self.ctx.settings.exit_room_m, self.ctx.routes
        limits = dict(zone.partial)
        stretch: list[tuple[str, float, float]] = []  # (lane, from, to) to be free.
        left = room
        for lane in ahead:
            if lane in zone.lanes and lane not in limits:
                continue
            start = limits.get(lane, 0.0)
            length = routes.lane_length(lane)
            if length is None:
                return True  # No lane data: cannot tell, do not hold for it.
            end = min(length, start + left)
            stretch.append((lane, start, end))
            left -= end - start
            if left <= 1e-6:
                break
        for other in self.ctx.store.vehicles.values():
            if other.id == vehicle.id or not other.connected or not blocks(other):
                continue
            at = routes.locate(other.x_m, other.y_m, other.yaw_rad)
            if at is None:
                continue
            for lane, start, end in stretch:
                if at[0] == lane and start - 1e-6 <= at[1] <= end + 0.10:
                    return False  # Its tail still fills the stretch.
        return True

    def _approaches(self, zone, positions, driving) -> dict[int, booking.Approach]:
        found: dict[int, booking.Approach] = {}
        for vid in driving:
            pos = positions.get(vid)
            if pos is None or pos[0] not in zone.entries:
                continue
            vehicle = self._vehicle(vid)
            lane, s, length = pos
            ahead = self._route_ahead(vehicle, lane)
            if ahead is not None and not (ahead and ahead[0] in zone.lanes):
                continue  # Its route stops on this lane or turns away.
            to_line = max(length - s - rules.HOLD_BEFORE_END_M, 0.0)
            ours = vid in self.holding
            found[vid] = booking.Approach(
                eta_s=to_line / max(abs(vehicle.speed_mps), SLOW_MPS),
                priority=_PRIORITY.get(vehicle.state, booking.EMPTY),
                able=not vehicle.awaiting_restart and (not vehicle.stopped or ours),
                exit_clear=ahead is None or self._exit_clear(zone, vehicle, ahead),
            )
        return found

    def check(self) -> list[int]:
        """Call inside a transaction; returns the ids of commands issued."""
        if not self.zones:
            return []
        ctx = self.ctx
        positions = self._positions()
        driving = {v.id for v in ctx.store.vehicles.values() if v.state in _DRIVING}
        now_s = (ctx.now() - self.t0).total_seconds()
        issued: list[int] = []
        for zone in self.zones:
            state = self.states[zone.key]
            if self.reserving:
                approaches = self._approaches(zone, positions, driving)
                actions = booking.step(zone, state, positions, now_s, approaches)
            else:
                actions = rules.step(zone, state, positions, now_s, driving)
            for vid in actions.hold:
                vehicle = self._vehicle(vid)
                if vehicle.stopped or vehicle.awaiting_restart or vid in self.holding:
                    continue  # Already standing (operator, obstacle): nothing to send.
                command = ctx.issue(vehicle, 0, CommandType.STOP, reason_code=_HOLD)
                self.holding.add(vid)
                issued.append(command.id)
                ctx.event(
                    'INTERSECTION_HOLD',
                    f'hold-{command.id}',
                    vehicle_id=vid,
                    command_id=command.id,
                    details={
                        'zone': zone.key,
                        'holder': state.holder,
                        **(
                            {'why': state.why.get(vid), 'order': list(state.order)}
                            if self.reserving
                            else {}
                        ),
                    },
                )
                _log.info('%s waits at %s', vehicle.vehicle_no, zone.key)
            for vid in actions.release:
                vehicle = self._vehicle(vid)
                if vid not in self.holding:
                    continue  # Stopped by someone else, or released already.
                self.holding.discard(vid)
                if vehicle.awaiting_restart or not self._ours(vehicle):
                    continue  # The operator stopped it since, or it restarted.
                command = ctx.issue(vehicle, 0, CommandType.RESUME)
                issued.append(command.id)
                ctx.event(
                    'INTERSECTION_GRANT',
                    f'grant-{command.id}',
                    vehicle_id=vid,
                    command_id=command.id,
                    details={'zone': zone.key},
                )
                _log.info('%s may enter %s', vehicle.vehicle_no, zone.key)
        return issued

    def check_all(self) -> list[int]:
        with self.ctx.store.transaction():
            issued = self.check()
        self.ctx.flush()
        return issued
