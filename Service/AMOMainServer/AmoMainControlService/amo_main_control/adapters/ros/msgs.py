"""Plain stand-ins for the amo_msgs types, with the same field names.

The link and the fake Pinky only read and set attributes, so they run on these
in tests and on the generated amo_msgs classes with rclpy. Keep the fields in
step with interfaces/amo_msgs/msg/*.msg and srv/Register.srv.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(slots=True)
class Time:
    """builtin_interfaces/Time."""

    sec: int = 0
    nanosec: int = 0


@dataclass(slots=True)
class VehicleCommand:
    command_id: int = 0
    vehicle_id: int = 0
    dispatch_id: int = 0
    epoch: str = ''
    type: str = ''
    target_kind: str = ''
    target_place_key: str = ''
    wait_mode: str = ''
    route_revision_id: int = 0
    revision_no: int = 0
    route_lanes: list[str] = field(default_factory=list)
    route_s: list[float] = field(default_factory=list)
    intersection_key: str = ''
    drive_profile: str = ''
    reason_code: str = ''
    valid_until: Time = field(default_factory=Time)


@dataclass(slots=True)
class CommandResult:
    command_id: int = 0
    vehicle_id: int = 0
    epoch: str = ''
    seq: int = 0
    result: str = ''
    applied_revision_no: int = -1
    reason_code: str = ''
    stamp: Time = field(default_factory=Time)


@dataclass(slots=True)
class VehicleEvent:
    event_key: str = ''
    vehicle_id: int = 0
    dispatch_id: int = 0
    command_id: int = 0
    epoch: str = ''
    seq: int = 0
    type: str = ''
    state_from: str = ''
    state_to: str = ''
    revision_no: int = 0
    place_key: str = ''
    intersection_key: str = ''
    stop_reason: str = ''
    occurred_at: Time = field(default_factory=Time)


@dataclass(slots=True)
class VehicleStatus:
    vehicle_id: int = 0
    dispatch_id: int = 0
    epoch: str = ''
    seq: int = 0
    state: str = ''
    stop_reason: str = ''
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    speed_mps: float = 0.0
    battery_pct: float = 0.0
    observed_at: Time = field(default_factory=Time)


@dataclass(slots=True)
class RegisterRequest:
    vehicle_no: str = ''
    state: str = ''


@dataclass(slots=True)
class RegisterResponse:
    accepted: bool = False
    vehicle_id: int = 0
    epoch: str = ''
    reason: str = ''


@dataclass(frozen=True, slots=True)
class Types:
    """The message classes one bus uses (stand-ins or generated amo_msgs)."""

    command: type = VehicleCommand
    result: type = CommandResult
    event: type = VehicleEvent
    status: type = VehicleStatus
    register_request: type = RegisterRequest
    register_response: type = RegisterResponse
    time: type = Time
    register_srv: object = None  # amo_msgs.srv.Register with rclpy


STAND_INS = Types()


def amo_msgs_types() -> Types:
    """The generated classes; needs the built amo_msgs package on the path."""
    from amo_msgs.msg import (
        CommandResult as Result,
    )
    from amo_msgs.msg import VehicleCommand as Command
    from amo_msgs.msg import VehicleEvent as Event
    from amo_msgs.msg import VehicleStatus as Status
    from amo_msgs.srv import Register
    from builtin_interfaces.msg import Time as RosTime

    return Types(
        command=Command,
        result=Result,
        event=Event,
        status=Status,
        register_request=Register.Request,
        register_response=Register.Response,
        time=RosTime,
        register_srv=Register,
    )
