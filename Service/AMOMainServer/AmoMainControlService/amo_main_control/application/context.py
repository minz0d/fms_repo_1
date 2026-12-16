"""Shared parts of the services and the rule "record first, send after commit".

Services call `issue()` inside a transaction; the command is stored as ISSUED and
queued. `flush()` sends the queue after the transaction ends, so a command is
never on the wire without a record (Main Control Python 설계, section 3).
Commands leave in commit order: one send lock covers taking and sending.
"""

from __future__ import annotations

import json
import threading
from collections.abc import Callable
from dataclasses import dataclass, field
from datetime import datetime, timedelta

from amo_main_control.application.messages import VehicleCommand
from amo_main_control.application.ports import (
    RouteEstimator,
    RoutePlan,
    VehicleCommandPort,
)
from amo_main_control.application.records import Command, Event, Vehicle
from amo_main_control.application.store import Store
from amo_main_control.domain.dispatch_policy import EnergyRule
from amo_main_control.domain.enums import CommandStatus, CommandType

OPEN_COMMAND = (CommandStatus.ISSUED, CommandStatus.ACCEPTED)
# A new command of these types replaces the vehicle's earlier open one of the
# same type (the vehicle preempts its drive, a newer route wins).
_SUPERSEDING = (CommandType.MOVE_TO, CommandType.APPLY_ROUTE)


@dataclass(frozen=True, slots=True)
class FmsSettings:
    depot_place_key: str = 'DEPOT'
    command_valid_s: float = 30.0
    ack_timeout_s: float = 5.0  # ISSUED with no answer this long -> lost.
    link_timeout_s: float = 10.0  # Short Wi-Fi drops do not move the ride.
    state_mismatch_s: float = 5.0
    energy: EnergyRule = field(default_factory=EnergyRule)
    # Dispatch lookahead: a vehicle whose ride ends within this many seconds
    # competes for the next ride with its remaining time added.
    lookahead_s: float = 120.0
    dwell_s: float = 15.0  # Boarding or alighting, per stop.
    reserve_margin_s: float = 10.0  # A busy vehicle must win by this much.
    reroute_every_s: float = 3.0  # Least time between route checks per vehicle.
    stuck_after_s: float = 45.0  # On a drive, not stopped, not moving: flag it.
    # Idle vehicles wait at the map's stands instead of the depot (stands.py).
    use_stands: bool = False
    stand_min_percent: float = 70.0  # Below this a vehicle goes to its bay.
    # Junctions and merges: 'occupancy' (first at a free zone goes) or
    # 'reservation' (planned order, room to leave, passengers first).
    junction_rule: str = 'occupancy'
    exit_room_m: float = 0.30  # Free road needed past a zone to be let in.


class FmsContext:
    def __init__(
        self,
        store: Store,
        link: VehicleCommandPort,
        routes: RouteEstimator,
        now: Callable[[], datetime],
        settings: FmsSettings | None = None,
    ) -> None:
        self.store = store
        self.link = link
        self.routes = routes
        self.now = now
        self.settings = settings or FmsSettings()
        # Where a vehicle with no ride goes; `Fms` puts the stand rule here.
        self.home_for: Callable[[Vehicle], str] = (
            lambda _: self.settings.depot_place_key
        )
        self._outbox: list[VehicleCommand] = []
        self._send_lock = threading.RLock()
        # Called after the transaction with a drive the vehicle will not do.
        self.on_drive_failed: Callable[[Command, str], None] | None = None

    def issue(
        self,
        vehicle: Vehicle,
        dispatch_id: int,
        command_type: CommandType,
        *,
        route: RoutePlan | None = None,
        route_revision_id: int = 0,
        revision_no: int = 0,
        **params: str,
    ) -> Command:
        """Record a command (call inside a transaction) and queue it for sending.

        A new MOVE_TO replaces the vehicle's earlier open ones (the vehicle
        preempts its drive), so those are closed as EXPIRED / SUPERSEDED; a new
        APPLY_ROUTE likewise replaces an open one. A route goes with the command
        as its stops; a MOVE_TO's route is revision 1 of itself.
        """
        now = self.now()
        if command_type in _SUPERSEDING:
            for old in self.store.commands.values():
                if (
                    old.vehicle_id == vehicle.id
                    and old.type is command_type
                    and old.status in OPEN_COMMAND
                ):
                    old.status, old.settled_at = CommandStatus.EXPIRED, now
                    old.outcome = 'SUPERSEDED'
        command_id = self.store.next_id()
        if route is not None:
            if command_type is CommandType.MOVE_TO:
                route_revision_id, revision_no = command_id, 1
            params['route'] = json.dumps([[lane, s] for lane, s in route.stops])
            params['route_lanes'] = ' '.join(route.lanes)
            params['route_revision_id'] = str(route_revision_id)
            params['revision_no'] = str(revision_no)
        command = Command(
            id=command_id,
            vehicle_id=vehicle.id,
            dispatch_id=dispatch_id,
            type=command_type,
            params=dict(params),
            epoch=vehicle.epoch,
            issued_at=now,
            valid_until=now + timedelta(seconds=self.settings.command_valid_s),
        )
        self.store.commands[command.id] = command
        self._outbox.append(
            VehicleCommand(
                command_id=command.id,
                vehicle_id=vehicle.id,
                dispatch_id=dispatch_id,
                epoch=vehicle.epoch,
                type=command_type,
                target_kind=params.get('target_kind', ''),
                target_place_key=params.get('target_place_key', ''),
                wait_mode=params.get('wait_mode', ''),
                reason_code=params.get('reason_code', ''),
                valid_until=command.valid_until,
                route=route.stops if route is not None else (),
                route_revision_id=route_revision_id if route is not None else 0,
                revision_no=revision_no if route is not None else 0,
            )
        )
        return command

    def event(self, event_type: str, key: str, **fields) -> Event:
        """Record a Main Control event (call inside a transaction)."""
        event = Event(
            producer='MAIN_CONTROL',
            event_key=key,
            type=event_type,
            received_at=self.now(),
            **fields,
        )
        self.store.add_event(event)
        return event

    def fail_command(self, command: Command, outcome: str, **details) -> None:
        """Close a command the vehicle will not run (inside a transaction)."""
        command.status, command.settled_at = CommandStatus.FAILED, self.now()
        command.outcome = outcome
        self.event(
            f'COMMAND_{outcome}',
            f'{outcome.lower()}-{command.id}',
            vehicle_id=command.vehicle_id,
            command_id=command.id,
            details=details,
        )

    def flush(self) -> None:
        """Send queued commands in commit order. Call after the transaction.

        A command that cannot be sent is marked FAILED (SEND_FAILED) and passed
        to `on_drive_failed`, so the ride is not left waiting on it.
        """
        failed: list[Command] = []
        with self._send_lock:
            # The store lock keeps another thread's uncommitted commands queued.
            with self.store.transaction() as store:
                queued, self._outbox = self._outbox, []
                # A command whose transaction failed has no record: never send it.
                outbox = [m for m in queued if m.command_id in store.commands]
            for message in outbox:
                try:
                    self.link.send(message)
                except Exception as error:  # noqa: BLE001 - any transport failure
                    with self.store.transaction() as store:
                        command = store.commands[message.command_id]
                        self.fail_command(command, 'SEND_FAILED', error=repr(error))
                    failed.append(command)
        for command in failed:
            if self.on_drive_failed is not None:
                self.on_drive_failed(command, 'SEND_FAILED')
