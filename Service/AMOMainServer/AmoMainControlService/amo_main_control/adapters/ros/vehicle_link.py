"""RosVehicleLink: the VehicleCommandPort over ROS 2 (IF-04, IF-05).

One bus per ROS domain (Pinky 30-33). Each domain has a `/amo/register`
service; the domain a vehicle registers in is where its topics live:

    /amo/vehicle_{id}/cmd         Main Control -> vehicle   VehicleCommand
    /amo/vehicle_{id}/cmd_result  vehicle -> Main Control   CommandResult
    /amo/vehicle_{id}/event       vehicle -> Main Control   VehicleEvent
    /amo/vehicle_{id}/status      vehicle -> Main Control   VehicleStatus

The vehicle learns its id from the register reply and only then subscribes to
`cmd`, so a command sent during registration (a waiting ride is dispatched at
once) would be lost. Commands for a vehicle therefore wait here until the first
report of its new epoch shows that it is listening. Commands of an older epoch
are dropped; the vehicle would ignore them anyway.

Locking: the link's lock is never held while calling the FMS. The FMS sends
from inside report handling (flush), so holding it there could deadlock with a
thread that is sending.
"""

from __future__ import annotations

import logging
import threading
import time
from collections import defaultdict
from collections.abc import Callable, Iterable
from datetime import UTC, datetime
from typing import Any

from amo_main_control.adapters.ros import wire
from amo_main_control.adapters.ros.bus import (
    CMD_QOS,
    EVENT_QOS,
    REGISTER,
    RESULT_QOS,
    STATUS_QOS,
    Bus,
    topic,
)
from amo_main_control.application.link_service import UnknownVehicle
from amo_main_control.application.messages import VehicleCommand

_log = logging.getLogger(__name__)


class RosVehicleLink:
    def __init__(
        self,
        buses: Iterable[Bus],
        now: Callable[[], datetime] = lambda: datetime.now(UTC),
    ) -> None:
        self.buses = {bus.domain: bus for bus in buses}
        self.now = now
        self.reports = None
        self.links = None
        self._lock = threading.RLock()
        self._domain: dict[int, int] = {}  # vehicle id -> domain of its topics
        self._epoch: dict[int, str] = {}  # vehicle id -> current epoch
        self._heard: dict[int, bool] = {}  # a report of the current epoch came
        self._pending: dict[int, list[VehicleCommand]] = defaultdict(list)
        self._publish: dict[tuple[int, int], Callable[[Any], None]] = {}
        self.dropped = 0  # Reports with values outside the interface.
        self.positions: dict[int, tuple[Any, float]] = {}  # Last status, monotonic.

    def attach(self, reports, links) -> None:
        self.reports, self.links = reports, links

    def start(self) -> None:
        """Serve `/amo/register` in every domain."""
        assert self.links is not None, 'attach() first'
        for bus in self.buses.values():
            bus.serve(REGISTER, self._register_handler(bus))

    def domain_of(self, vid: int) -> int | None:
        return self._domain.get(vid)

    def close(self) -> None:
        for bus in self.buses.values():
            bus.close()

    # VehicleCommandPort ------------------------------------------------------

    def send(self, command: VehicleCommand) -> None:
        vid = command.vehicle_id
        with self._lock:
            ready = self._heard.get(vid) and command.epoch == self._epoch.get(vid)
            if not ready:
                self._pending[vid].append(command)
                return
            publish = self._publish[(self._domain[vid], vid)]
        publish(wire.command_msg(self.buses[self._domain[vid]].types, command))

    # Registration -----------------------------------------------------------

    def _register_handler(self, bus: Bus):
        def handle(request, response):
            return self._register(bus, request, response)

        return handle

    def _register(self, bus: Bus, request, response):
        try:
            state = wire.register_state(request.state)
            vid, epoch = self.links.register(request.vehicle_no, state)
        except UnknownVehicle:
            response.accepted, response.reason = False, 'UNKNOWN_VEHICLE'
            _log.warning('Register refused: unknown vehicle %r', request.vehicle_no)
            return response
        except wire.WireError as error:
            response.accepted, response.reason = False, 'INVALID_STATE'
            _log.warning('Register refused for %r: %s', request.vehicle_no, error)
            return response
        with self._lock:
            self._open_topics(bus, vid)
            self._domain[vid], self._epoch[vid], self._heard[vid] = (
                bus.domain,
                epoch,
                False,
            )
            # Drop what was queued for an older epoch.
            self._pending[vid] = [c for c in self._pending[vid] if c.epoch == epoch]
        _log.info(
            'Vehicle %s registered in domain %d as %d (epoch %s)',
            request.vehicle_no,
            bus.domain,
            vid,
            epoch,
        )
        response.accepted, response.vehicle_id, response.epoch = True, vid, epoch
        return response

    def _open_topics(self, bus: Bus, vid: int) -> None:
        """Topics of one vehicle in one domain, once (call with the lock)."""
        if (bus.domain, vid) in self._publish:
            return
        types = bus.types
        self._publish[(bus.domain, vid)] = bus.publisher(
            topic(vid, 'cmd'), types.command, CMD_QOS
        )
        bus.subscribe(
            topic(vid, 'cmd_result'),
            types.result,
            RESULT_QOS,
            self._receiver(vid, wire.result_report, 'on_command_result'),
        )
        bus.subscribe(
            topic(vid, 'event'),
            types.event,
            EVENT_QOS,
            self._receiver(vid, wire.event_report, 'on_event'),
        )
        bus.subscribe(
            topic(vid, 'status'),
            types.status,
            STATUS_QOS,
            self._receiver(vid, wire.status_report, 'on_status'),
        )

    # Reports ----------------------------------------------------------------

    def _receiver(self, vid: int, convert, method: str):
        def receive(msg) -> None:
            try:
                report = convert(msg)
            except wire.WireError as error:
                self.dropped += 1
                _log.warning('Vehicle %d: report dropped (%s)', vid, error)
                return
            self._heard_from(vid, report.epoch)
            if method == 'on_status':  # For the traffic feed (traffic_feed.py).
                self.positions[vid] = (report, time.monotonic())
            getattr(self.reports, method)(report)  # FMS checks epoch, seq, ids.

        return receive

    def _heard_from(self, vid: int, epoch: str) -> None:
        """First report of the current epoch: send what waited for it."""
        with self._lock:
            if self._heard.get(vid) or epoch != self._epoch.get(vid):
                return
            self._heard[vid] = True
            now = self.now()
            waiting, self._pending[vid] = self._pending[vid], []
            fresh = [
                c
                for c in waiting
                if c.epoch == epoch and (c.valid_until is None or c.valid_until > now)
            ]
            domain = self._domain[vid]
            publish, types = self._publish[(domain, vid)], self.buses[domain].types
            # Publishing inside the lock keeps commands in order; no FMS call here.
            for command in fresh:
                publish(wire.command_msg(types, command))
