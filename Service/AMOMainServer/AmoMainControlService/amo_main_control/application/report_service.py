"""IF-05 reports: check, record, then react.

Principle 1: a command result only changes the command record; the vehicle
state changes only on an applied STATE_CHANGED event. Any reported stop keeps
the vehicle still until RESUMED; an emergency stop also needs an operator's
restart approval (Cruise lesson in 관제 기술조사).
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.intersections import IntersectionService
from amo_main_control.application.messages import (
    CommandResultReport,
    VehicleEventReport,
    VehicleStatusReport,
)
from amo_main_control.application.records import Vehicle
from amo_main_control.application.report_event import report_event
from amo_main_control.application.routing import RouteService
from amo_main_control.application.state_watch import watch_mismatch
from amo_main_control.domain import report_check as rc
from amo_main_control.domain.dispatch_policy import DISPATCHABLE_STATES
from amo_main_control.domain.enums import (
    CommandResult,
    CommandStatus,
    CommandType,
    ResultCode,
    StopReason,
    VehicleEventType,
    VehicleState,
)

_LINK_FAILURES = {  # The report's seq is not consumed.
    ResultCode.DUPLICATE,
    ResultCode.UNKNOWN_VEHICLE,
    ResultCode.STALE_EPOCH,
    ResultCode.OUT_OF_ORDER,
}
_WAIT_AFTER_ARRIVAL = {
    VehicleState.TO_PICKUP: VehicleState.WAIT_BOARDING,
    VehicleState.TO_DEST: VehicleState.STOPPED_WAIT,
}


class VehicleReportService:
    def __init__(
        self,
        ctx: FmsContext,
        dispatch: DispatchService,
        routing: RouteService | None = None,
        intersections: IntersectionService | None = None,
    ) -> None:
        self.routing = routing
        self.intersections = intersections
        self.ctx = ctx
        self.dispatch = dispatch

    def _view(self, vehicle: Vehicle | None) -> rc.VehicleView | None:
        if vehicle is None or not vehicle.epoch:
            return None
        store = self.ctx.store
        dispatch = store.open_dispatch_of_vehicle(vehicle.id)
        return rc.VehicleView(
            epoch=vehicle.epoch,
            last_seq=dict(vehicle.last_seq),
            state=vehicle.state,
            open_dispatch_id=dispatch.id if dispatch else 0,
            command_dispatch={
                c.id: c.dispatch_id
                for c in store.commands.values()
                if c.vehicle_id == vehicle.id and c.epoch == vehicle.epoch
            },
            open_command_ids=store.open_command_ids(vehicle.id, vehicle.epoch),
        )

    def _consume(self, vehicle: Vehicle | None, stream, seq: int, code) -> bool:
        """Note a report that passed the link checks; True if the link came back."""
        if vehicle is None or code in _LINK_FAILURES:
            return False
        vehicle.last_seq[stream] = seq
        vehicle.last_report_at = self.ctx.now()
        restored, vehicle.connected = not vehicle.connected, True
        if restored:
            self.ctx.event(
                'CONNECTED',
                f'restored-{vehicle.id}-{vehicle.epoch}-{stream}-{seq}',
                vehicle_id=vehicle.id,
                details={'restored': True},
            )
            motion.resume(self.ctx, vehicle)
        return restored

    def _record(self, report, key: str, kind: str, code: ResultCode) -> None:
        self.ctx.store.add_event(
            report_event(
                report, key, kind, code, code not in _LINK_FAILURES, self.ctx.now()
            )
        )

    def on_command_result(self, report: CommandResultReport) -> ResultCode:
        failed = None
        with self.ctx.store.transaction() as store:
            vehicle = store.vehicles.get(report.vehicle_id)
            domain = rc.Report(
                'VEHICLE', '', report.vehicle_id, report.epoch, report.seq,
                rc.Stream.RESULT,
            )  # fmt: skip
            code = rc.check_link(domain, self._view(vehicle)) or ResultCode.APPLIED
            command = store.commands.get(report.command_id)
            if code is ResultCode.APPLIED and (
                command is None or command.vehicle_id != report.vehicle_id
            ):
                code = ResultCode.UNKNOWN_COMMAND
            restored = self._consume(vehicle, rc.Stream.RESULT, report.seq, code)
            key = f'result-{report.epoch}-{report.seq}'
            self._record(report, key, 'COMMAND_RESULT', code)
            if code is ResultCode.APPLIED and command is not None:
                command.status = CommandStatus(report.result)  # Same names.
                if report.result is not CommandResult.ACCEPTED:
                    command.settled_at = self.ctx.now()
                    command.outcome = report.reason_code
                if report.result in (CommandResult.REJECTED, CommandResult.FAILED):
                    failed = command
        self.ctx.flush()
        if failed is not None:
            self.dispatch.drive_failed(failed, f'COMMAND_{report.result}')
        elif restored:
            self.dispatch.try_dispatch()
        return code

    def on_event(self, report: VehicleEventReport) -> ResultCode:
        ctx = self.ctx
        with ctx.store.transaction() as store:
            vehicle = store.vehicles.get(report.vehicle_id)
            # Keys are unique per epoch: a rebooted vehicle may reuse them.
            key = f'{report.epoch}/{report.event_key}'
            domain = rc.Report(
                producer='VEHICLE',
                event_key=key,
                vehicle_id=report.vehicle_id,
                epoch=report.epoch,
                seq=report.seq,
                dispatch_id=report.dispatch_id,
                command_id=report.command_id,
                event_type=report.type,
                state_from=report.state_from,
                state_to=report.state_to,
            )
            code = rc.check_report(domain, self._view(vehicle), store.event_keys)
            if code is ResultCode.DUPLICATE:
                return code
            redispatch = self._consume(vehicle, rc.Stream.EVENT, report.seq, code)
            self._record(report, key, report.type, code)
            if code is ResultCode.APPLIED and vehicle is not None:
                redispatch |= self._apply(vehicle, report)
        ctx.flush()
        if redispatch:
            self.dispatch.try_dispatch()
        return code

    def _apply(self, vehicle: Vehicle, report: VehicleEventReport) -> bool:
        """React to an applied event; return True if dispatch should run again."""
        kind = report.type
        if kind is VehicleEventType.STATE_CHANGED and report.state_to is not None:
            vehicle.state, vehicle.state_mismatch_since = report.state_to, None
            # IDLE, or TO_DEPOT (#13 reassign while returning), can take a ride.
            return vehicle.state in DISPATCHABLE_STATES
        if kind is VehicleEventType.ARRIVED and vehicle.state in _WAIT_AFTER_ARRIVAL:
            wait = _WAIT_AFTER_ARRIVAL[vehicle.state]
            self.ctx.issue(
                vehicle, report.dispatch_id, CommandType.ENTER_WAIT, wait_mode=wait
            )
        elif kind in (VehicleEventType.STOPPED, VehicleEventType.EMERGENCY_STOP):
            vehicle.stopped, vehicle.stop_reason = True, report.stop_reason
            if kind is VehicleEventType.EMERGENCY_STOP:
                vehicle.awaiting_restart = True
        elif kind is VehicleEventType.RESUMED:
            vehicle.stopped, vehicle.stop_reason = False, StopReason.NONE
            motion.resume(self.ctx, vehicle)
            return True
        return False

    def on_status(self, report: VehicleStatusReport) -> ResultCode:
        ctx = self.ctx
        with ctx.store.transaction() as store:
            vehicle = store.vehicles.get(report.vehicle_id)
            domain = rc.Report(
                'VEHICLE', '', report.vehicle_id, report.epoch, report.seq,
                rc.Stream.STATUS,
            )  # fmt: skip
            code = rc.check_status(domain, self._view(vehicle))
            if code is not ResultCode.APPLIED or vehicle is None:
                return code  # Periodic samples are not kept as events.
            restored = self._consume(vehicle, rc.Stream.STATUS, report.seq, code)
            vehicle.x_m, vehicle.y_m = report.x_m, report.y_m
            vehicle.yaw_rad, vehicle.speed_mps = report.yaw_rad, report.speed_mps
            level = vehicle.battery.level
            vehicle.battery.update(report.battery_v)
            # A settled battery level can make a vehicle eligible (or not):
            # without this a ride waiting since the vehicle connected would
            # wait for the next request.
            settled = vehicle.battery.level is not level
            watch_mismatch(ctx, vehicle, report.state)
            if self.routing is not None:
                # This vehicle may stand on another's route now, or the other
                # way round: check them all (cheap, and throttled per vehicle).
                for other in store.vehicles.values():
                    self.routing.check(other)
            if self.intersections is not None:
                self.intersections.check()
        ctx.flush()
        if restored or settled:
            self.dispatch.try_dispatch()
        return code
