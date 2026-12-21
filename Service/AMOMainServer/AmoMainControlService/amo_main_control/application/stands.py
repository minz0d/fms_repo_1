"""Where a vehicle goes when it has no ride: a waiting stand, or the depot.

With `FmsSettings.use_stands` an idle vehicle is sent to the free stand that
gives the ride stops the best coverage (`domain/stands.py`) instead of the
depot. Nothing new on the wire or in the state table: the drive is still a
MOVE_TO with target kind DEPOT, so the vehicle goes TO_DEPOT (and can be
reassigned on the way), reports CHARGING on arrival and IDLE once charged.

A stand is taken by the vehicle whose latest drive goes there, and by any
other vehicle standing on it. The depot is used when stands are off, the map
has none, none is free, or the battery is too low to wait away from the bays.
Not covered: a vehicle that idles at a stand until its battery runs low is
not called in (IDLE to TO_DEPOT is not in the state table).
"""

from __future__ import annotations

import math

from amo_main_control.application import motion
from amo_main_control.application.context import OPEN_COMMAND, FmsContext
from amo_main_control.application.records import Vehicle
from amo_main_control.domain import stands as rules
from amo_main_control.domain.enums import CommandStatus, TargetKind

STAND_KIND, STOP_KIND = 'stand', 'stop'
ON_STAND_M = 0.15  # A vehicle this close to a stand's point is standing on it.
STANDING_MPS = 0.02
_HOLDS = (*OPEN_COMMAND, CommandStatus.COMPLETED)


class StandService:
    def __init__(self, ctx: FmsContext) -> None:
        self.ctx = ctx
        self.stands = tuple(ctx.routes.places_of(STAND_KIND))
        self.stops = tuple(ctx.routes.places_of(STOP_KIND))
        self._eta: dict[tuple[str, str], float | None] = {}

    def _cover(self, place: str, stop: str) -> float | None:
        """Seconds from a parked place to a ride stop (the map does not change)."""
        key = (place, stop)
        if key not in self._eta:
            self._eta[key] = self.ctx.routes.between(place, stop)
        return self._eta[key]

    def _heading_to(self, vehicle: Vehicle) -> str | None:
        """The home place of the vehicle's latest drive, if that is its job now."""
        if self.ctx.store.open_dispatch_of_vehicle(vehicle.id) is not None:
            return None
        drive = motion.latest_drive(self.ctx, vehicle)
        if drive is None or drive.status not in _HOLDS:
            return None
        if drive.params.get('target_kind') != TargetKind.DEPOT:
            return None
        return drive.params.get('target_place_key')

    def _on_stand(self, vehicle: Vehicle) -> str | None:
        for stand in self.stands:
            point = self.ctx.routes.point_of(stand)
            if point is not None and (
                math.dist(point, (vehicle.x_m, vehicle.y_m)) <= ON_STAND_M
            ):
                return stand
        return None

    def taken(self, by_other_than: Vehicle) -> dict[int, str]:
        """vehicle id -> the home place it holds, for every other vehicle."""
        held: dict[int, str] = {}
        for other in self.ctx.store.vehicles.values():
            if other.id == by_other_than.id or not other.connected:
                continue
            place = self._heading_to(other)
            if place is None and abs(other.speed_mps) < STANDING_MPS:
                place = self._on_stand(other)
            if place is not None:
                held[other.id] = place
        return held

    def home_for(self, vehicle: Vehicle) -> str:
        """The place key to send this vehicle to when it has no ride."""
        settings = self.ctx.settings
        depot = settings.depot_place_key
        if not settings.use_stands or not self.stands:
            return depot
        percent = vehicle.battery.percent
        if percent is None or percent < settings.stand_min_percent:
            return depot
        held = self.taken(vehicle)
        taken = set(held.values())
        mine = self._heading_to(vehicle)
        if mine in self.stands and mine not in taken:
            return mine  # Keep the stand it is already driving to.
        free = [s for s in self.stands if s not in taken]
        eta = {
            (place, stop): self._cover(place, stop)
            for place in {*taken, *free}
            for stop in self.stops
        }
        drive = {
            s: self.ctx.routes.from_pose(vehicle.x_m, vehicle.y_m, s) for s in free
        }
        return rules.choose(free, taken, self.stops, eta, drive) or depot
