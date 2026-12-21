"""Convert between the application's IF-04/05 dataclasses and amo_msgs objects.

Only attributes are read and set, so the same code serves the generated amo_msgs
classes and the stand-ins in msgs.py. A report with a value outside the wire
enums (Interface Specification v2, appendix) raises WireError and is dropped by
the link with a log line: guessing a state would be worse than losing one report.
"""

from __future__ import annotations

import math
from datetime import UTC, datetime

from amo_main_control.adapters.ros.msgs import Types
from amo_main_control.application.messages import (
    CommandResultReport,
    VehicleCommand,
    VehicleEventReport,
    VehicleStatusReport,
)
from amo_main_control.domain.battery import BatteryConfig, voltage_of
from amo_main_control.domain.enums import (
    CommandResult,
    StopReason,
    VehicleEventType,
    VehicleState,
)

_BATTERY_CURVE = BatteryConfig().curve


class WireError(ValueError):
    """A message field holds a value the interface does not allow."""


def to_time(types: Types, moment: datetime | None):
    stamp = types.time()
    if moment is not None:
        ns = round(moment.timestamp() * 1e9)
        stamp.sec, stamp.nanosec = divmod(ns, 1_000_000_000)
    return stamp


def from_time(stamp) -> datetime | None:
    if stamp is None or (stamp.sec == 0 and stamp.nanosec == 0):
        return None
    return datetime.fromtimestamp(stamp.sec + stamp.nanosec / 1e9, UTC)


def _enum(kind, value: str, field: str, empty=None):
    if not value:
        if empty is not None:
            return empty
        raise WireError(f'{field} is empty')
    try:
        return kind(value)
    except ValueError:
        raise WireError(f'{field}={value!r}') from None


# IF-04 out ---------------------------------------------------------------


def command_msg(types: Types, command: VehicleCommand):
    msg = types.command()
    msg.command_id = command.command_id
    msg.vehicle_id = command.vehicle_id
    msg.dispatch_id = command.dispatch_id
    msg.epoch = command.epoch
    msg.type = str(command.type)
    msg.target_kind = command.target_kind
    msg.target_place_key = command.target_place_key
    msg.wait_mode = command.wait_mode
    msg.reason_code = command.reason_code
    msg.valid_until = to_time(types, command.valid_until)
    msg.route_revision_id = command.route_revision_id
    msg.revision_no = command.revision_no
    msg.route_lanes = [lane for lane, _ in command.route]
    msg.route_s = [float(s) for _, s in command.route]
    return msg


# IF-05 in ----------------------------------------------------------------


def result_report(msg) -> CommandResultReport:
    return CommandResultReport(
        command_id=int(msg.command_id),
        vehicle_id=int(msg.vehicle_id),
        epoch=msg.epoch,
        seq=int(msg.seq),
        result=_enum(CommandResult, msg.result, 'result'),
        reason_code=msg.reason_code,
    )


def event_report(msg) -> VehicleEventReport:
    kind = _enum(VehicleEventType, msg.type, 'type')
    state_from = _enum(VehicleState, msg.state_from, 'state_from', empty=False)
    state_to = _enum(VehicleState, msg.state_to, 'state_to', empty=False)
    if kind is VehicleEventType.STATE_CHANGED and state_to is False:
        raise WireError('STATE_CHANGED without state_to')
    return VehicleEventReport(
        event_key=msg.event_key,
        vehicle_id=int(msg.vehicle_id),
        dispatch_id=int(msg.dispatch_id),
        command_id=int(msg.command_id),
        epoch=msg.epoch,
        seq=int(msg.seq),
        type=kind,
        state_from=state_from or None,
        state_to=state_to or None,
        place_key=msg.place_key,
        stop_reason=_enum(StopReason, msg.stop_reason, 'stop_reason', StopReason.NONE),
    )


def status_report(msg) -> VehicleStatusReport:
    """The status carries a percent; the FMS keeps volts (Pinky's own scale).

    NaN means the vehicle has no reading yet: 0 V, which the battery filter
    skips, so the level stays UNKNOWN and the vehicle is not dispatched.
    """
    pct = float(msg.battery_pct)
    return VehicleStatusReport(
        vehicle_id=int(msg.vehicle_id),
        epoch=msg.epoch,
        seq=int(msg.seq),
        state=_enum(VehicleState, msg.state, 'state'),
        x_m=float(msg.x_m),
        y_m=float(msg.y_m),
        yaw_rad=float(msg.yaw_rad),
        speed_mps=float(msg.speed_mps),
        battery_v=voltage_of(pct, _BATTERY_CURVE) if math.isfinite(pct) else 0.0,
        stop_reason=_enum(StopReason, msg.stop_reason, 'stop_reason', StopReason.NONE),
    )


def register_state(value: str) -> VehicleState | None:
    """Register.state: empty means 'keep what the FMS has'."""
    return _enum(VehicleState, value, 'state', empty=False) or None
