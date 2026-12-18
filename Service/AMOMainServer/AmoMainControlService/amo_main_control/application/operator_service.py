"""Operator commands from the FMS: STOP, RESUME, restart approval, recall, dispatch.

Each command is recorded as an OPERATOR_COMMAND event with the account that
sent it. A command that the vehicle cannot receive now is refused (409), not
queued: the operator must see that nothing happened.
- STOP works in any state, also while a restart approval is pending.
- RESUME only undoes a stop; after a reconnect, emergency stop, lost link or
  failed drive the operator approves the restart instead (which also resumes).
- Restart approval needs a connected vehicle, so a vehicle that comes back
  later still waits for a fresh approval.
- Recall takes the vehicle out of dispatch and sends it to the depot. A ride
  nobody has boarded goes back to the queue; with a passenger it is refused.
"""

from __future__ import annotations

from amo_main_control.application import motion
from amo_main_control.application.context import FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.link_service import VehicleLinkService
from amo_main_control.application.records import Vehicle
from amo_main_control.application.ride_service import NotFound, RideError
from amo_main_control.domain.enums import CommandType, RequestStatus


class OperatorRefused(RideError):
    """409: the command does not apply to the vehicle now; `code` says why."""

    def __init__(self, code: str) -> None:
        super().__init__(code)
        self.code = code


class OperatorService:
    def __init__(
        self, ctx: FmsContext, dispatch: DispatchService, links: VehicleLinkService
    ) -> None:
        self.ctx = ctx
        self.dispatch = dispatch
        self.links = links

    def stop(self, vehicle_id: int, account_id: int) -> int:
        with self.ctx.store.transaction():
            vehicle = self._connected(vehicle_id)
            command = self._command(vehicle, CommandType.STOP)
            self._audit(vehicle, 'STOP', account_id, command_id=command.id)
        self.ctx.flush()
        return command.id

    def resume(self, vehicle_id: int, account_id: int) -> int:
        with self.ctx.store.transaction():
            vehicle = self._connected(vehicle_id)
            if vehicle.awaiting_restart:
                raise OperatorRefused('RESTART_APPROVAL_REQUIRED')
            if not vehicle.stopped:
                raise OperatorRefused('NOT_STOPPED')
            command = self._command(vehicle, CommandType.RESUME)
            self._audit(vehicle, 'RESUME', account_id, command_id=command.id)
        self.ctx.flush()
        return command.id

    def approve_restart(self, vehicle_id: int, account_id: int) -> None:
        def guard(vehicle: Vehicle) -> None:  # Inside the approval transaction.
            if not vehicle.connected:
                raise OperatorRefused('VEHICLE_NOT_CONNECTED')
            if not vehicle.awaiting_restart:
                raise OperatorRefused('NOTHING_TO_APPROVE')

        self._vehicle(vehicle_id)
        self.links.approve_restart(vehicle_id, guard, {'accountId': account_id})

    def recall(self, vehicle_id: int, account_id: int) -> None:
        ctx = self.ctx
        with ctx.store.transaction() as store:
            vehicle = self._vehicle(vehicle_id)
            dispatch = store.open_dispatch_of_vehicle(vehicle_id)
            if dispatch is not None:
                request = store.requests[dispatch.request_id]
                if request.status is not RequestStatus.ASSIGNED:
                    raise OperatorRefused('PASSENGER_ON_BOARD')
            vehicle.dispatch_enabled = False
            self._audit(vehicle, 'RECALL', account_id)
            if dispatch is not None:
                self.dispatch.release(dispatch, 'RECALL')  # Sends it home.
            else:
                motion.resume(ctx, vehicle)  # Home if it was heading somewhere.
        ctx.flush()
        self.dispatch.try_dispatch()  # The released ride may go to another car.

    def set_dispatch(self, vehicle_id: int, enabled: bool, account_id: int) -> None:
        with self.ctx.store.transaction():
            vehicle = self._vehicle(vehicle_id)
            vehicle.dispatch_enabled = enabled
            action = 'DISPATCH_ON' if enabled else 'DISPATCH_OFF'
            self._audit(vehicle, action, account_id)
        if enabled:
            self.dispatch.try_dispatch()

    def _vehicle(self, vehicle_id: int) -> Vehicle:
        vehicle = self.ctx.store.vehicles.get(vehicle_id)
        if vehicle is None:
            raise NotFound(f'vehicle {vehicle_id}')
        return vehicle

    def _connected(self, vehicle_id: int) -> Vehicle:
        vehicle = self._vehicle(vehicle_id)
        if not vehicle.connected:
            raise OperatorRefused('VEHICLE_NOT_CONNECTED')
        return vehicle

    def _command(self, vehicle: Vehicle, kind: CommandType):
        dispatch = self.ctx.store.open_dispatch_of_vehicle(vehicle.id)
        return self.ctx.issue(
            vehicle, dispatch.id if dispatch else 0, kind, reason_code='OPERATOR'
        )

    def _audit(self, vehicle: Vehicle, action: str, account_id: int, **ids) -> None:
        self.ctx.event(
            'OPERATOR_COMMAND',
            f'operator-{action.lower()}-{self.ctx.store.next_id()}',
            vehicle_id=vehicle.id,
            details={'action': action, 'accountId': account_id},
            **ids,
        )
