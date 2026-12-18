"""Ports: what the application needs from the outside world."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol

from amo_main_control.application.messages import VehicleCommand


class SnapshotUnavailable(Exception):
    """The operations snapshot cannot be read now (e.g. database down)."""


class OperationsReader(Protocol):
    """The snapshot the PyQt FMS draws; raises SnapshotUnavailable."""

    def __call__(self) -> dict[str, Any]: ...


class VehicleCommandPort(Protocol):
    """IF-04. Implemented by RosVehicleLink (later) and MockVehicleLink."""

    def send(self, command: VehicleCommand) -> None: ...


@dataclass(frozen=True, slots=True)
class RoutePlan:
    """A planned drive: its lanes in order, the stops that pin it down, its time."""

    lanes: tuple[str, ...]
    stops: tuple[tuple[str, float], ...]  # (lane id, distance), ending at the goal.
    seconds: float


class RouteEstimator(Protocol):
    """Routes on the lane graph. Estimates are seconds; None if there is no route.

    `plan` and `lane_at` are what route delivery and occupancy-aware routing
    need; an estimator without a lane graph returns None from both, and Main
    Control then sends targets only, as before.
    """

    def from_pose(self, x_m: float, y_m: float, place_key: str) -> float | None: ...

    def between(self, from_key: str, to_key: str) -> float | None: ...

    def plan(
        self,
        x_m: float,
        y_m: float,
        yaw_rad: float | None,
        place_key: str,
        closed: frozenset[str] = frozenset(),
    ) -> RoutePlan | None: ...

    def lane_at(self, x_m: float, y_m: float, yaw_rad: float | None) -> str | None: ...

    def locate(
        self, x_m: float, y_m: float, yaw_rad: float | None
    ) -> tuple[str, float, float] | None:
        """(lane id, distance along it, lane length) a vehicle stands on, or None."""
        ...

    def conflict_zones(self) -> tuple: ...  # amode_map.graph.ConflictZone, or ()

    def yard_lanes(self) -> frozenset[str]: ...  # The depot yard's lanes, or none.

    def places_of(self, kind: str) -> tuple[str, ...]:
        """Place keys of one map kind ('stop', 'stand'), or () without a map."""
        ...

    def point_of(self, place_key: str) -> tuple[float, float] | None: ...

    def lane_length(self, lane_id: str) -> float | None: ...  # Metres, or None.
