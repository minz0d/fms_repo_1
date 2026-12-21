"""Straight-line route estimates between named places, for unit tests.

The simulation uses lane-graph estimates on the shared map (trips.LaneRoutes),
so the FMS and the vehicle see the same path.
"""

from __future__ import annotations

import math
from collections.abc import Mapping

from amo_main_control.application.ports import RoutePlan


class StraightLineRoutes:
    def __init__(self, places: Mapping[str, tuple[float, float]], speed_mps: float):
        if speed_mps <= 0:
            raise ValueError('speed_mps must be positive')
        self.places = dict(places)
        self.speed = speed_mps

    def from_pose(self, x_m: float, y_m: float, place_key: str) -> float | None:
        target = self.places.get(place_key)
        if target is None:
            return None
        return math.dist((x_m, y_m), target) / self.speed

    def between(self, from_key: str, to_key: str) -> float | None:
        start = self.places.get(from_key)
        if start is None:
            return None
        return self.from_pose(start[0], start[1], to_key)

    def plan(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float | None,
        place_key: str,
        closed: frozenset[str] = frozenset(),
    ) -> RoutePlan | None:
        return None  # No lane graph: the vehicle plans its own way.

    def lane_at(self, x_m: float, y_m: float, yaw_rad: float | None) -> str | None:
        return None

    def locate(
        self, x_m: float, y_m: float, yaw_rad: float | None
    ) -> tuple[str, float, float] | None:
        return None

    def conflict_zones(self) -> tuple:
        return ()

    def yard_lanes(self) -> frozenset[str]:
        return frozenset()

    def places_of(self, kind: str) -> tuple[str, ...]:
        return ()  # No map: no kinds, so no waiting stands.

    def point_of(self, place_key: str) -> tuple[float, float] | None:
        return self.places.get(place_key)

    def lane_length(self, lane_id: str) -> float | None:
        return None
