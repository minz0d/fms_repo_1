"""PostgreSQL store with the interface of the in-memory `Store`.

The services work on the same records in memory; a transaction writes what they
changed when it ends. If anything fails, the database and the records both go
back to how they were. Main Control is the only writer (connection.py), so the
records stay equal to the database. Opening a store, or reopening a lost
connection, reads the records back.
"""

from __future__ import annotations

import copy
import logging
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import fields
from datetime import UTC, datetime

import psycopg

from amo_main_control.adapters.db.commands import CommandRepository
from amo_main_control.adapters.db.connection import open_writer
from amo_main_control.adapters.db.dispatches import DispatchRepository
from amo_main_control.adapters.db.events import EventKeys, EventRepository
from amo_main_control.adapters.db.requests import RequestRepository
from amo_main_control.adapters.db.rows import Connection
from amo_main_control.adapters.db.vehicles import (
    VehicleRepository,
    fms_event,
    fms_fields,
)
from amo_main_control.application.records import Vehicle
from amo_main_control.application.store import Store
from amo_main_control.domain.report_check import Stream

DEFAULT_MAP_VERSION = 'v0.2'
_log = logging.getLogger(__name__)


class PgStore(Store):
    def __init__(self, dsn: str, map_version: str = DEFAULT_MAP_VERSION) -> None:
        super().__init__()
        self._dsn = dsn
        self._depth = 0
        self._vehicles = VehicleRepository()
        self._requests = RequestRepository(map_version)
        self._dispatches = DispatchRepository()
        self._commands = CommandRepository()
        self._events = EventRepository()
        self.event_keys = EventKeys(lambda *key: self._events.exists(self._conn, *key))
        self._saved: dict[str, dict] = {}  # Copies of the records as committed.
        self._saved_events = 0
        self._conn: Connection = self._open()

    def close(self) -> None:
        with self._lock:
            self._conn.close()

    def next_id(self) -> int:
        return self._conn.execute("SELECT nextval('amo_record_id')").fetchone()[0]

    @contextmanager
    def transaction(self) -> Iterator[PgStore]:
        with self._lock:
            if self._depth:  # Inside another transaction of this thread.
                yield self
                return
            self._begin()
            self._depth = 1
            try:
                yield self
                self._write()
                self._conn.execute('COMMIT')
            except BaseException:
                self._undo()
                raise
            else:
                self._remember()
            finally:
                self._depth = 0

    def _open(self) -> Connection:
        conn = open_writer(self._dsn)
        self.vehicles = self._vehicles.load(conn)
        self.requests = self._requests.load(conn)
        self.dispatches = self._dispatches.load(conn)
        epochs = [v.epoch for v in self.vehicles.values() if v.epoch]
        self.commands = self._commands.load(conn, epochs)
        self._saved = {}
        self._remember()
        return conn

    def _begin(self) -> None:
        try:
            self._start()
        except psycopg.OperationalError:
            if not self._conn.closed:
                raise  # Connected, but e.g. the vehicle rows are locked.
            _log.warning('Database connection lost; reopening')
            self._conn = self._open()
            self._start()

    def _start(self) -> None:
        self._conn.execute('BEGIN')
        try:
            self._vehicles.lock(self._conn)
        except psycopg.Error:
            if not self._conn.closed:
                self._conn.execute('ROLLBACK')
            raise

    def _undo(self) -> None:
        try:
            self._conn.execute('ROLLBACK')
        except psycopg.Error:
            self._conn.close()  # Unknown outcome: the next transaction reloads.
        for event in self.events[self._saved_events :]:
            self.event_keys.discard((event.producer, event.event_key))
        del self.events[self._saved_events :]
        for name, saved in self._saved.items():
            records = getattr(self, name)
            for key in [k for k in records if k not in saved]:
                del records[key]
            for key, before in saved.items():
                for f in fields(before):
                    setattr(
                        records[key], f.name, copy.deepcopy(getattr(before, f.name))
                    )

    def _remember(self) -> None:
        for name in ('requests', 'dispatches', 'commands'):
            saved = self._saved.setdefault(name, {})
            for key, record in getattr(self, name).items():
                if saved.get(key) != record:
                    saved[key] = copy.deepcopy(record)
        self._saved['vehicles'] = copy.deepcopy(self.vehicles)
        self._saved_events = len(self.events)

    def _write(self) -> None:
        conn, now = self._conn, datetime.now(UTC)
        for vehicle in self.vehicles.values():
            before = self._saved['vehicles'].get(vehicle.id)
            if before is None:
                self._vehicles.insert(conn, vehicle, now)
            elif before.dispatch_enabled != vehicle.dispatch_enabled:
                self._vehicles.update(conn, vehicle, now)
        for name, repository in (
            ('requests', self._requests),
            ('dispatches', self._dispatches),
            ('commands', self._commands),
        ):
            self._write_records(name, repository)
        for event in self.events[self._saved_events :]:
            self._events.insert(conn, event)
        for vehicle in self.vehicles.values():
            self._write_vehicle_side(vehicle)

    def _write_records(self, name: str, repository) -> None:
        saved, records = self._saved[name], getattr(self, name)
        # Updates first: ending a dispatch frees its call and vehicle for a new one.
        for key, record in records.items():
            if key in saved and saved[key] != record:
                repository.update(self._conn, record)
        for key, record in records.items():
            if key not in saved:
                repository.insert(self._conn, record)

    def _write_vehicle_side(self, vehicle: Vehicle) -> None:
        before = self._saved['vehicles'].get(vehicle.id) or Vehicle(vehicle.id, '')
        if fms_fields(vehicle) != fms_fields(before):
            event = fms_event(vehicle, self.next_id(), datetime.now(UTC))
            self._events.insert(self._conn, event)
        seq = vehicle.last_seq.get(Stream.STATUS)
        sample = (vehicle.epoch, seq)
        if seq is not None and sample != (
            before.epoch,
            before.last_seq.get(Stream.STATUS),
        ):
            dispatch = self.open_dispatch_of_vehicle(vehicle.id)
            self._vehicles.telemetry.insert(
                self._conn, vehicle, dispatch.id if dispatch else None
            )
