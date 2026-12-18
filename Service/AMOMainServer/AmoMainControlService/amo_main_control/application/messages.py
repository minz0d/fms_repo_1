"""IF-04 / IF-05 messages as plain dataclasses (Interface Specification v2).

The ROS adapter converts these to and from amo_msgs; the mock vehicle uses them
directly. Field names follow the .msg definitions.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime

from amo_main_control.domain.enums import (
    CommandResult,
    CommandType,
    StopReason,
    VehicleEventType,
    VehicleState,
)


@dataclass(frozen=True, slots=True)
class VehicleCommand:
    """IF-04 Main Control -> vehicle."""

    command_id: int
    vehicle_id: int
    dispatch_id: int
    epoch: str
    type: CommandType
    target_kind: str = ''
    target_place_key: str = ''
    wait_mode: str = ''
    reason_code: str = ''
    valid_until: datetime | None = None
    # MOVE_TO, APPLY_ROUTE: the route Main Control planned, as the (lane id,
    # distance) stops that pin it down (amode_map.route.waypoints), ending at
    # the target. Empty: the vehicle plans its own way.
    route: tuple[tuple[str, float], ...] = ()
    route_revision_id: int = 0  # The MOVE_TO the route belongs to.
    revision_no: int = 0  # 1 with the MOVE_TO, +1 per APPLY_ROUTE.


@dataclass(frozen=True, slots=True)
class CommandResultReport:
    """IF-05 vehicle -> Main Control: accepted / rejected / completed / failed."""

    command_id: int
    vehicle_id: int
    epoch: str
    seq: int
    result: CommandResult
    reason_code: str = ''


@dataclass(frozen=True, slots=True)
class VehicleEventReport:
    """IF-05 vehicle -> Main Control: something actually happened."""

    event_key: str
    vehicle_id: int
    dispatch_id: int
    command_id: int
    epoch: str
    seq: int
    type: VehicleEventType
    state_from: VehicleState | None = None
    state_to: VehicleState | None = None
    place_key: str = ''
    stop_reason: StopReason = StopReason.NONE


@dataclass(frozen=True, slots=True)
class VehicleStatusReport:
    """IF-05 periodic status. Updates pose and battery, never the state."""

    vehicle_id: int
    epoch: str
    seq: int
    state: VehicleState
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float
    battery_v: float
    stop_reason: StopReason = StopReason.NONE
    extra: dict[str, float] = field(default_factory=dict)
