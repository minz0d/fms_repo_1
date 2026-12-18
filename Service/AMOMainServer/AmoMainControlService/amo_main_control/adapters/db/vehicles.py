"""vehicles, plus the FMS side of each vehicle kept in operation_events.

The vehicles table has no state columns. The state is the latest event with
state_scope 'VEHICLE' (an applied STATE_CHANGED, or a registration). What the FMS
itself decided (hold, link, stop) is the latest event with state_scope 'FMS'; the
store adds one whenever those fields change, so a hold survives a restart.
"""

from __future__ import annotations

from datetime import datetime
from typing import Any

from amo_main_control.adapters.db.rows import Connection
from amo_main_control.adapters.db.telemetry import TelemetryRepository
from amo_main_control.application.records import Event, Vehicle
from amo_main_control.domain.enums import StopReason, VehicleState
from amo_main_control.domain.report_check import Stream

FMS_SCOPE = 'FMS'
_LAST_SEQ = """
SELECT CASE state_scope WHEN 'RESULT' THEN 'result' ELSE 'event' END,
       max(state_sequence), max(received_at)
FROM operation_events
WHERE vehicle_id = %s AND state_epoch = %s
  AND state_scope IN ('VEHICLE', 'EVENT', 'RESULT')
GROUP BY 1
"""


class VehicleRepository:
    def __init__(self) -> None:
        self.telemetry = TelemetryRepository()

    def lock(self, conn: Connection) -> None:
        conn.execute('SELECT id FROM vehicles ORDER BY id FOR UPDATE')

    def load(self, conn: Connection) -> dict[int, Vehicle]:
        rows = conn.execute(
            'SELECT id, vehicle_no, dispatch_enabled FROM vehicles ORDER BY id'
        ).fetchall()
        vehicles = {row[0]: Vehicle(*row) for row in rows}
        for vehicle in vehicles.values():
            self._restore(conn, vehicle)
        return vehicles

    def insert(self, conn: Connection, v: Vehicle, now: datetime) -> None:
        conn.execute(
            'INSERT INTO vehicles (id, vehicle_no, dispatch_enabled, updated_at)'
            ' VALUES (%s, %s, %s, %s)',
            (v.id, v.vehicle_no, v.dispatch_enabled, now),
        )

    def update(self, conn: Connection, v: Vehicle, now: datetime) -> None:
        conn.execute(
            'UPDATE vehicles SET dispatch_enabled = %s, updated_at = %s WHERE id = %s',
            (v.dispatch_enabled, now, v.id),
        )

    def _restore(self, conn: Connection, v: Vehicle) -> None:
        state = _latest(conn, v.id, 'VEHICLE', 'state_to')
        if state is not None:
            v.state = VehicleState(state)
        fms = _latest(conn, v.id, FMS_SCOPE, 'details')
        if fms is not None:
            v.epoch, v.connected = fms['epoch'], fms['connection'] == 'CONNECTED'
            v.stopped, v.stop_reason = fms['stopped'], StopReason(fms['stopReason'])
            v.awaiting_restart, v.needs_home = fms['awaitingRestart'], fms['needsHome']
            v.state_mismatch_since = _time(fms['mismatchSince'])
            v.last_report_at = _time(fms['lastReportAt'])
            reported = fms.get('reportedState')  # Missing before Stage 5.
            v.reported_state = None if reported is None else VehicleState(reported)
        for stream, seq, received_at in conn.execute(_LAST_SEQ, (v.id, v.epoch)):
            if seq is not None:
                v.last_seq[Stream(stream)] = seq
            v.last_report_at = max(v.last_report_at or received_at, received_at)
        self.telemetry.restore(conn, v)


def fms_fields(v: Vehicle) -> dict[str, Any]:
    """The FMS side of a vehicle; a change of any of these is a new event."""
    return {
        'epoch': v.epoch,
        'connection': connection_of(v),
        'vehicleStatus': v.state,
        'stopped': v.stopped,
        'stopReason': v.stop_reason,
        'awaitingRestart': v.awaiting_restart,
        'needsHome': v.needs_home,
        'mismatchSince': _text(v.state_mismatch_since),
        'reportedState': v.reported_state,
    }


def fms_event(v: Vehicle, key: int, now: datetime) -> Event:
    return Event(
        producer='MAIN_CONTROL',
        event_key=f'fms-vehicle-{key}',
        type='FMS_VEHICLE',
        received_at=now,
        vehicle_id=v.id,
        state_scope=FMS_SCOPE,
        details=fms_fields(v) | {'lastReportAt': _text(v.last_report_at)},
    )


def connection_of(v: Vehicle) -> str:
    if not v.epoch:
        return 'UNKNOWN'
    return 'CONNECTED' if v.connected else 'DISCONNECTED'


def _latest(conn: Connection, vehicle_id: int, scope: str, column: str) -> Any:
    row = conn.execute(
        f'SELECT {column} FROM operation_events'
        ' WHERE vehicle_id = %s AND state_scope = %s ORDER BY id DESC LIMIT 1',
        (vehicle_id, scope),
    ).fetchone()
    return None if row is None else row[0]


def _text(value: datetime | None) -> str | None:
    return None if value is None else value.isoformat()


def _time(value: str | None) -> datetime | None:
    return None if value is None else datetime.fromisoformat(value)
