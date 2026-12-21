"""Notice a vehicle that should be driving but does not move.

A vehicle on a drive, not stopped by anyone Main Control knows of (operator,
its own reported stop, a junction hold), that stays in one place for
`FmsSettings.stuck_after_s` is flagged: event VEHICLE_STUCK and
`Vehicle.stuck_since`, which the FMS screen shows under "needs attention".
Typical causes are outside Main Control's view: the vehicle's obstacle guard
facing another vehicle, or a position estimate that is off, so that it stands
somewhere else than it reports. Main Control only tells the operator; it does
not move or stop the vehicle. The flag clears when the vehicle moves on or the
drive ends (event VEHICLE_UNSTUCK).
"""

from __future__ import annotations

import math
from datetime import datetime

from amo_main_control.application import motion
from amo_main_control.application.context import OPEN_COMMAND, FmsContext
from amo_main_control.application.records import Vehicle
from amo_main_control.domain.enums import VehicleState

MOVED_M = 0.03  # Less than this from where it stood: it has not moved.
_DRIVING = frozenset(
    {VehicleState.TO_PICKUP, VehicleState.TO_DEST, VehicleState.TO_DEPOT}
)


class StuckWatch:
    def __init__(self, ctx: FmsContext) -> None:
        self.ctx = ctx
        self._stood: dict[int, tuple[float, float, datetime]] = {}  # Where, since.

    def _should_move(self, vehicle: Vehicle) -> bool:
        if not vehicle.connected or vehicle.state not in _DRIVING:
            return False
        if vehicle.stopped or vehicle.awaiting_restart:
            return False  # Someone stopped it, and the screen says so already.
        drive = motion.latest_drive(self.ctx, vehicle)
        return drive is not None and drive.status in OPEN_COMMAND

    def _nearest(self, vehicle: Vehicle) -> tuple[str, float] | None:
        others = [
            (math.dist((v.x_m, v.y_m), (vehicle.x_m, vehicle.y_m)), v.vehicle_no)
            for v in self.ctx.store.vehicles.values()
            if v.id != vehicle.id and v.connected
        ]
        if not others:
            return None
        gap, number = min(others)
        return number, gap

    def _clear(self, vehicle: Vehicle, why: str) -> None:
        if vehicle.stuck_since is None:
            return
        since, vehicle.stuck_since = vehicle.stuck_since, None
        self.ctx.event(
            'VEHICLE_UNSTUCK',
            f'unstuck-{vehicle.id}-{since.isoformat()}',
            vehicle_id=vehicle.id,
            details={'why': why, 'stood_s': (self.ctx.now() - since).total_seconds()},
        )

    def check(self, vehicle: Vehicle) -> bool:
        """Call inside a transaction; True if the vehicle is flagged now."""
        now = self.ctx.now()
        if not self._should_move(vehicle):
            self._stood.pop(vehicle.id, None)
            self._clear(vehicle, 'NOT_DRIVING')
            return False
        stood = self._stood.get(vehicle.id)
        here = (vehicle.x_m, vehicle.y_m)
        if stood is None or math.dist(stood[:2], here) > MOVED_M:
            self._stood[vehicle.id] = (*here, now)
            self._clear(vehicle, 'MOVED')
            return False
        since = stood[2]
        waited = (now - since).total_seconds()
        if waited < self.ctx.settings.stuck_after_s or vehicle.stuck_since is not None:
            return vehicle.stuck_since is not None
        vehicle.stuck_since = since
        near = self._nearest(vehicle)
        self.ctx.event(
            'VEHICLE_STUCK',
            f'stuck-{vehicle.id}-{since.isoformat()}',
            vehicle_id=vehicle.id,
            details={
                'stood_s': waited,
                'lane': self.ctx.routes.lane_at(*here, vehicle.yaw_rad),
                'near': near[0] if near else None,
                'near_m': round(near[1], 2) if near else None,
            },
        )
        return True

    def check_all(self) -> list[int]:
        """Every vehicle (from the tick); returns the ids flagged as stuck."""
        with self.ctx.store.transaction() as store:
            return [v.id for v in list(store.vehicles.values()) if self.check(v)]
