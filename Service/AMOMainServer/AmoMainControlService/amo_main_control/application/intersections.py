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
"""

from __future__ import annotations

import logging

from amo_main_control.application.context import FmsContext
from amo_main_control.application.records import Vehicle
from amo_main_control.domain import intersections as rules
from amo_main_control.domain.enums import CommandType, StopReason, VehicleState

# Vehicles on a drive: only these are about to enter a zone.
_DRIVING = frozenset(
    {VehicleState.TO_PICKUP, VehicleState.TO_DEST, VehicleState.TO_DEPOT}
)
_HOLD = str(StopReason.INTERSECTION_WAIT)

_log = logging.getLogger(__name__)


class IntersectionService:
    def __init__(self, ctx: FmsContext) -> None:
        self.ctx = ctx
        self.zones = tuple(ctx.routes.conflict_zones())
        self.states = {z.key: rules.ZoneState() for z in self.zones}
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
                    details={'zone': zone.key, 'holder': state.holder},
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
