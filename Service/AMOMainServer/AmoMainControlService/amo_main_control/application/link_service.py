"""Vehicle connections: registration, restart approval, lost links and commands.

Principle 5 (FMS 동작 명세): after a reconnect the old epoch's open commands are
EXPIRED and nothing moves until an operator approves the restart. A link silent
for `link_timeout_s` (10 s, so a short Wi-Fi drop changes nothing) also needs
approval; an unboarded ride on the way to its pickup goes to another vehicle.
"""

from __future__ import annotations

import uuid
from collections.abc import Callable
from datetime import timedelta

from amo_main_control.application import motion, restart
from amo_main_control.application.context import OPEN_COMMAND, FmsContext
from amo_main_control.application.dispatch_service import DispatchService
from amo_main_control.application.records import Command, Vehicle
from amo_main_control.domain.enums import CommandStatus, CommandType, VehicleState


class UnknownVehicle(Exception):
    pass


class VehicleLinkService:
    def __init__(self, ctx: FmsContext, dispatch: DispatchService) -> None:
        self.ctx = ctx
        self.dispatch = dispatch

    def register(
        self, vehicle_no: str, state: VehicleState | None = None
    ) -> tuple[int, str]:
        """`/amo/register`: new epoch, old commands expired, state taken over.

        `state` is the vehicle's own state at registration (proposed addition to
        the register service). A rebooted Pinky starts in CHARGING, so the FMS
        must not keep believing an older IDLE.
        """
        ctx = self.ctx
        with ctx.store.transaction() as store:
            vehicle = store.vehicle_by_no(vehicle_no)
            if vehicle is None:
                raise UnknownVehicle(vehicle_no)
            reconnect = bool(vehicle.epoch)
            for command in store.commands.values():
                if command.vehicle_id == vehicle.id and command.status in OPEN_COMMAND:
                    command.status, command.settled_at = (
                        CommandStatus.EXPIRED,
                        ctx.now(),
                    )
            vehicle.epoch, vehicle.last_seq = uuid.uuid4().hex[:12], {}
            vehicle.connected, vehicle.last_report_at = True, ctx.now()
            vehicle.awaiting_restart = vehicle.awaiting_restart or reconnect
            details, before = {'reconnect': reconnect}, vehicle.state
            if state is not None and state is not vehicle.state:
                details['state'] = f'{vehicle.state} -> {state}'
                vehicle.state, vehicle.state_mismatch_since = state, None
            ctx.event(
                'CONNECTED',
                f'connect-{vehicle.id}-{vehicle.epoch}',
                vehicle_id=vehicle.id,
                details=details,
                state_scope='VEHICLE',
                state_from=before,
                state_to=vehicle.state,
                epoch=vehicle.epoch,
            )
            result = vehicle.id, vehicle.epoch
        self.dispatch.try_dispatch()  # A new vehicle may serve a waiting ride.
        return result

    def approve_restart(
        self,
        vehicle_id: int,
        guard: Callable[[Vehicle], None] | None = None,
        details: dict | None = None,
    ) -> None:
        """Operator approval after a reconnect, lost link, stop or failed drive.

        `guard` may refuse (raise) inside the same transaction, so the check and
        the approval see the same vehicle.
        """
        ctx = self.ctx
        with ctx.store.transaction() as store:
            vehicle = store.vehicles[vehicle_id]
            if guard is not None:
                guard(vehicle)
            vehicle.awaiting_restart = False
            ctx.event(
                'RESTART_APPROVED',
                f'restart-{vehicle_id}-{vehicle.epoch}-{ctx.now().isoformat()}',
                vehicle_id=vehicle_id,
                details=details or {},
            )
            restart.settle(ctx, self.dispatch, vehicle)  # Review 3, items 1-2.
            vehicle.state_mismatch_since = None
            if vehicle.stopped:
                ctx.issue(vehicle, 0, CommandType.RESUME)  # Moves on RESUMED.
            else:
                motion.resume(ctx, vehicle)
        ctx.flush()
        self.dispatch.try_dispatch()

    def check_links(self) -> list[int]:
        """Mark vehicles silent for longer than the timeout as LINK_LOST."""
        ctx = self.ctx
        limit = ctx.now() - timedelta(seconds=ctx.settings.link_timeout_s)
        lost: list[int] = []
        with ctx.store.transaction() as store:
            for v in store.vehicles.values():
                if not v.connected or v.last_report_at is None:
                    continue
                if v.last_report_at >= limit:
                    continue
                v.connected, v.awaiting_restart = False, True
                lost.append(v.id)
                ctx.event(
                    'LINK_LOST',
                    f'lost-{v.id}-{v.epoch}-{v.last_report_at.isoformat()}',
                    vehicle_id=v.id,
                )
                dispatch = store.open_dispatch_of_vehicle(v.id)
                # A vehicle already waiting at the pickup keeps its passenger.
                if dispatch is not None and v.state is not VehicleState.WAIT_BOARDING:
                    self.dispatch.release(dispatch, 'LINK_LOST')
        ctx.flush()
        if lost:
            self.dispatch.try_dispatch()
        return lost

    def check_acks(self) -> list[int]:
        """Commands with no answer after `ack_timeout_s` count as lost.

        ROS 2 gives no error when a message is lost, so silence is the only sign.
        """
        ctx = self.ctx
        limit = ctx.now() - timedelta(seconds=ctx.settings.ack_timeout_s)
        lost: list[Command] = []
        with ctx.store.transaction() as store:
            for command in store.commands.values():
                if command.status is CommandStatus.ISSUED and command.issued_at < limit:
                    ctx.fail_command(command, 'NO_ACK')
                    lost.append(command)
        for command in lost:
            self.dispatch.drive_failed(command, 'NO_ACK')
        return [c.id for c in lost]
