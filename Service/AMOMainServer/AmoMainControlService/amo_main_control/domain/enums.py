"""Wire and storage values.

Values come from Data Structure v2 ("상태값") and the Interface Specification v2
appendix. Do not add values here without changing those documents first.
"""

from __future__ import annotations

from enum import StrEnum


class ServiceType(StrEnum):
    ONE_WAY = 'ONE_WAY'
    RENT = 'RENT'
    CARGO = 'CARGO'


class VehicleState(StrEnum):
    CHARGING = 'CHARGING'
    IDLE = 'IDLE'
    TO_PICKUP = 'TO_PICKUP'
    WAIT_BOARDING = 'WAIT_BOARDING'
    TO_DEST = 'TO_DEST'
    STOPPED_WAIT = 'STOPPED_WAIT'
    TO_DEPOT = 'TO_DEPOT'
    OFF_DUTY = 'OFF_DUTY'
    RETURN_WAIT = 'RETURN_WAIT'
    PARKING = 'PARKING'
    PARK_WAIT = 'PARK_WAIT'
    TO_CARGO_DEPOT = 'TO_CARGO_DEPOT'
    COUPLE_WAIT = 'COUPLE_WAIT'
    DECOUPLE_WAIT = 'DECOUPLE_WAIT'


class StopReason(StrEnum):
    NONE = 'NONE'
    OBSTACLE = 'OBSTACLE'
    COMM_LOSS = 'COMM_LOSS'
    OPERATOR = 'OPERATOR'
    INTERSECTION_WAIT = 'INTERSECTION_WAIT'
    ROUTE_BLOCKED = 'ROUTE_BLOCKED'


class RequestStatus(StrEnum):
    RECEIVED = 'RECEIVED'
    ON_HOLD = 'ON_HOLD'
    WAITING_DISPATCH = 'WAITING_DISPATCH'
    ASSIGNED = 'ASSIGNED'
    IN_PROGRESS = 'IN_PROGRESS'
    COMPLETED = 'COMPLETED'
    CANCELLED = 'CANCELLED'


class WaitReason(StrEnum):
    NO_AVAILABLE_VEHICLE = 'NO_AVAILABLE_VEHICLE'
    BATTERY_LIMIT = 'BATTERY_LIMIT'
    PREPAY_FAILED = 'PREPAY_FAILED'


class DispatchStatus(StrEnum):
    ASSIGNED = 'ASSIGNED'
    COMPLETED = 'COMPLETED'
    CANCELLED = 'CANCELLED'


class EndReason(StrEnum):
    TRIP_COMPLETED = 'TRIP_COMPLETED'
    USER_CANCELLED = 'USER_CANCELLED'
    NO_SHOW = 'NO_SHOW'
    OPERATOR_RECALL = 'OPERATOR_RECALL'
    REASSIGNED = 'REASSIGNED'
    SYSTEM = 'SYSTEM'


class TripStatus(StrEnum):
    ASSIGNED = 'ASSIGNED'
    ON_TRIP = 'ON_TRIP'
    COMPLETED = 'COMPLETED'
    CANCELLED = 'CANCELLED'


class CommandType(StrEnum):
    MOVE_TO = 'MOVE_TO'
    ENTER_WAIT = 'ENTER_WAIT'
    PARK = 'PARK'
    STOP = 'STOP'
    RESUME = 'RESUME'
    APPLY_ROUTE = 'APPLY_ROUTE'
    INTERSECTION_GRANT = 'INTERSECTION_GRANT'
    SET_DRIVE_PROFILE = 'SET_DRIVE_PROFILE'
    END_OPERATION = 'END_OPERATION'


class TargetKind(StrEnum):
    """MOVE_TO target kinds (stored in vehicle_commands.params)."""

    PICKUP = 'PICKUP'
    DEST = 'DEST'
    CARGO_DEPOT = 'CARGO_DEPOT'
    DEPOT = 'DEPOT'


class CommandStatus(StrEnum):
    ISSUED = 'ISSUED'
    ACCEPTED = 'ACCEPTED'
    REJECTED = 'REJECTED'
    COMPLETED = 'COMPLETED'
    FAILED = 'FAILED'
    EXPIRED = 'EXPIRED'


class CommandResult(StrEnum):
    """Values a vehicle sends in CommandResult (IF-05)."""

    ACCEPTED = 'ACCEPTED'
    REJECTED = 'REJECTED'
    COMPLETED = 'COMPLETED'
    FAILED = 'FAILED'


class VehicleEventType(StrEnum):
    """VehicleEvent.type values a vehicle sends (IF-05)."""

    STATE_CHANGED = 'STATE_CHANGED'
    DEPARTED = 'DEPARTED'
    ARRIVED = 'ARRIVED'
    STOPPED = 'STOPPED'
    RESUMED = 'RESUMED'
    ROUTE_APPLIED = 'ROUTE_APPLIED'
    EMERGENCY_STOP = 'EMERGENCY_STOP'
    ROUTE_BLOCKED = 'ROUTE_BLOCKED'
    STOP_LINE_ARRIVED = 'STOP_LINE_ARRIVED'
    INTERSECTION_EXITED = 'INTERSECTION_EXITED'
    PARKED = 'PARKED'
    CARGO_LOADED = 'CARGO_LOADED'
    CART_COUPLED = 'CART_COUPLED'
    DRIVE_PROFILE_SET = 'DRIVE_PROFILE_SET'
    CARGO_DELIVERED = 'CARGO_DELIVERED'
    CART_DECOUPLED = 'CART_DECOUPLED'
    OPERATION_ENDED = 'OPERATION_ENDED'


class ResultCode(StrEnum):
    """operation_events.result_code for a checked report (FMS 동작 명세)."""

    APPLIED = 'APPLIED'
    DUPLICATE = 'DUPLICATE'
    UNKNOWN_VEHICLE = 'UNKNOWN_VEHICLE'
    STALE_EPOCH = 'STALE_EPOCH'
    OUT_OF_ORDER = 'OUT_OF_ORDER'
    OTHER_DISPATCH = 'OTHER_DISPATCH'
    UNKNOWN_COMMAND = 'UNKNOWN_COMMAND'
    INVALID_TRANSITION = 'INVALID_TRANSITION'


class CheckKind(StrEnum):
    BOARDING = 'BOARDING'
    ALIGHTING = 'ALIGHTING'


class CheckResult(StrEnum):
    CONFIRMED = 'CONFIRMED'
    MISMATCH = 'MISMATCH'
    UNKNOWN = 'UNKNOWN'
