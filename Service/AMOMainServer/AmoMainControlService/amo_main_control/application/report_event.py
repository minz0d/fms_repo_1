"""The event that records a vehicle report, applied or refused."""

from __future__ import annotations

from datetime import datetime

from amo_main_control.application.messages import (
    CommandResultReport,
    VehicleEventReport,
)
from amo_main_control.application.records import Event
from amo_main_control.domain.enums import ResultCode, StopReason, VehicleEventType


def report_event(
    report: VehicleEventReport | CommandResultReport,
    key: str,
    kind: str,
    code: ResultCode,
    consumed: bool,
    now: datetime,
) -> Event:
    """`consumed`: the report passed the link checks, so its seq is used up."""
    dispatch_id = getattr(report, 'dispatch_id', 0) or None
    event = Event(
        producer='VEHICLE',
        event_key=key,
        type=kind,
        received_at=now,
        vehicle_id=report.vehicle_id,
        command_id=report.command_id or None,
        dispatch_id=dispatch_id,
        result_code=code,
    )
    if consumed:
        event.state_scope = 'EVENT'
        if isinstance(report, CommandResultReport):
            event.state_scope = 'RESULT'
        event.epoch, event.seq = report.epoch, report.seq
    if isinstance(report, VehicleEventReport):
        event.state_from, event.state_to = report.state_from, report.state_to
        if report.place_key:
            event.details['place'] = report.place_key
        if report.stop_reason is not StopReason.NONE:
            event.details['stop_reason'] = str(report.stop_reason)
    if isinstance(report, CommandResultReport):
        event.details['result'] = str(report.result)
    if code is not ResultCode.APPLIED:
        event.details['reported'] = {
            'vehicleId': report.vehicle_id,
            'dispatchId': dispatch_id,
            'commandId': report.command_id or None,
        }
    elif kind == VehicleEventType.STATE_CHANGED:
        event.state_scope = 'VEHICLE'
    return event
