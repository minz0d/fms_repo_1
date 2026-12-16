"""Mock vehicles: answer IF-04 commands with IF-05 reports, without motion.

Commands are queued by `send()` and answered by `pump()`, so a test decides
when the vehicle reacts. `arrive()` finishes the current drive. Every report
carries the vehicle's epoch and a growing seq, like the real vehicle must.
"""

from __future__ import annotations

import itertools
from collections import deque

from amo_main_control.adapters.mock.car import MockCar
from amo_main_control.application.link_service import VehicleLinkService
from amo_main_control.application.messages import (
    CommandResultReport,
    VehicleCommand,
    VehicleEventReport,
    VehicleStatusReport,
)
from amo_main_control.application.report_service import VehicleReportService
from amo_main_control.domain.enums import (
    CommandResult,
    CommandType,
    StopReason,
    TargetKind,
    VehicleEventType,
    VehicleState,
)

_DRIVE_STATE = {
    TargetKind.PICKUP: VehicleState.TO_PICKUP,
    TargetKind.DEST: VehicleState.TO_DEST,
    TargetKind.DEPOT: VehicleState.TO_DEPOT,
    TargetKind.CARGO_DEPOT: VehicleState.TO_CARGO_DEPOT,
}


class MockVehicleLink:
    def __init__(self, places: dict[str, tuple[float, float]]) -> None:
        self.places = places
        self.reports: VehicleReportService | None = None
        self.links: VehicleLinkService | None = None
        self.cars: dict[int, MockCar] = {}
        self.inbox: deque[VehicleCommand] = deque()
        self.sent: list[VehicleCommand] = []
        self.fail_sends = False  # Simulate a transport failure in send().
        self._keys = itertools.count(1)

    def attach(self, reports: VehicleReportService, links: VehicleLinkService) -> None:
        self.reports, self.links = reports, links

    def connect(
        self, vehicle_no: str, at_place: str, state: VehicleState | None = None
    ) -> MockCar:
        """Register (or re-register) a car; `state` defaults to its own state."""
        assert self.links is not None, 'attach() first'
        old = next((c for c in self.cars.values() if c.vehicle_no == vehicle_no), None)
        state = state or (old.state if old else VehicleState.CHARGING)
        vehicle_id, epoch = self.links.register(vehicle_no, state)
        x, y = self.places[at_place]
        car = MockCar(vehicle_id, vehicle_no, epoch, x, y, state=state)
        self.cars[vehicle_id] = car
        return car

    # VehicleCommandPort
    def send(self, command: VehicleCommand) -> None:
        if self.fail_sends:
            raise ConnectionError('mock link down')
        self.sent.append(command)
        self.inbox.append(command)

    def pump(self) -> int:
        """Answer queued commands; return how many were handled."""
        handled = 0
        while self.inbox:
            command = self.inbox.popleft()
            car = self.cars.get(command.vehicle_id)
            if car is None or command.epoch != car.epoch:
                continue  # Old epoch: never run a command from before a reconnect.
            self._handle(car, command)
            handled += 1
        return handled

    def _handle(self, car: MockCar, command: VehicleCommand) -> None:
        if command.type in car.refuse:
            self._result(car, command, CommandResult.REJECTED)
            return
        self._result(car, command, CommandResult.ACCEPTED)
        if command.type is CommandType.MOVE_TO:
            self._change_state(
                car, command, _DRIVE_STATE[TargetKind(command.target_kind)]
            )
            car.drive, car.route = command, command.route
            self._event(car, command, VehicleEventType.DEPARTED)
        elif command.type is CommandType.APPLY_ROUTE:
            drive = car.drive
            if drive is None or command.route_revision_id != drive.command_id:
                self._result(car, command, CommandResult.REJECTED)
                return
            car.route = command.route
            self._event(car, command, VehicleEventType.ROUTE_APPLIED)
            self._result(car, command, CommandResult.COMPLETED)
        elif command.type is CommandType.ENTER_WAIT:
            self._change_state(car, command, VehicleState(command.wait_mode))
            self._result(car, command, CommandResult.COMPLETED)
        elif command.type is CommandType.STOP:
            car.halted = True
            reason = (
                StopReason(command.reason_code)
                if command.reason_code
                else StopReason.OPERATOR
            )
            self._event(car, command, VehicleEventType.STOPPED, reason)
            self._result(car, command, CommandResult.COMPLETED)
        elif command.type is CommandType.RESUME:
            car.halted = False
            self._event(car, command, VehicleEventType.RESUMED)
            self._result(car, command, CommandResult.COMPLETED)
        else:
            self._result(car, command, CommandResult.REJECTED)

    def arrive(self, vehicle_id: int) -> None:
        """Finish the current drive: move to the target, report ARRIVED."""
        car = self.cars[vehicle_id]
        command = car.drive
        if command is None:
            return
        car.x_m, car.y_m = self.places[command.target_place_key]
        car.drive = None
        self._event(car, command, VehicleEventType.ARRIVED)
        self._result(car, command, CommandResult.COMPLETED)

    def emergency_stop(
        self, vehicle_id: int, reason: StopReason = StopReason.NONE
    ) -> None:
        """The vehicle stops on its own (sensor); reason may be empty."""
        car = self.cars[vehicle_id]
        car.halted = True
        self._event(car, car.drive, VehicleEventType.EMERGENCY_STOP, reason)

    def finish_charging(self, vehicle_id: int) -> None:
        """CHARGING -> IDLE (#2). In the real system this needs battery >= 70 %."""
        car = self.cars[vehicle_id]
        self._change_state(car, None, VehicleState.IDLE)

    def dock(self, vehicle_id: int) -> None:
        """TO_DEPOT -> CHARGING (#14): the vehicle parked in its charging bay."""
        self._change_state(self.cars[vehicle_id], None, VehicleState.CHARGING)

    def publish_status(self) -> None:
        assert self.reports is not None
        for car in self.cars.values():
            self.reports.on_status(
                VehicleStatusReport(
                    vehicle_id=car.vehicle_id,
                    epoch=car.epoch,
                    seq=next(car.status_seq),
                    state=car.state,
                    x_m=car.x_m,
                    y_m=car.y_m,
                    yaw_rad=car.yaw_rad,
                    speed_mps=car.speed_mps,  # The simulator zeroes it when idle.
                    battery_v=car.battery_v,
                )
            )

    def _result(self, car: MockCar, command: VehicleCommand, result: CommandResult):
        assert self.reports is not None
        self.reports.on_command_result(
            CommandResultReport(
                command.command_id,
                car.vehicle_id,
                car.epoch,
                next(car.result_seq),
                result,
            )
        )

    def _change_state(
        self, car: MockCar, command: VehicleCommand | None, target: VehicleState
    ) -> None:
        if car.state is target:
            return
        source, car.state = car.state, target
        self._event(car, command, VehicleEventType.STATE_CHANGED, source=source)

    def _event(
        self,
        car: MockCar,
        command: VehicleCommand | None,
        kind: VehicleEventType,
        stop_reason: StopReason = StopReason.NONE,
        source: VehicleState | None = None,
    ) -> None:
        assert self.reports is not None
        self.reports.on_event(
            VehicleEventReport(
                event_key=f'{car.vehicle_no}-{next(self._keys)}',
                vehicle_id=car.vehicle_id,
                dispatch_id=command.dispatch_id if command else 0,
                command_id=command.command_id if command else 0,
                epoch=car.epoch,
                seq=next(car.event_seq),
                type=kind,
                state_from=source,
                state_to=car.state if kind is VehicleEventType.STATE_CHANGED else None,
                stop_reason=stop_reason,
            )
        )
