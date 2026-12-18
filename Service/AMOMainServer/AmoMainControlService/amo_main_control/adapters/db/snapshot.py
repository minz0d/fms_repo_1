"""Operations snapshot for the PyQt FMS, read from PostgreSQL.

Keys follow the client's parser (amo_fms/models.py at f73221a), plus
`needsOperator` per vehicle. Reads use a pool, so they never wait for the FMS.
"""

from __future__ import annotations

from types import TracebackType
from typing import Any

import psycopg
from psycopg.rows import DictRow, dict_row
from psycopg_pool import ConnectionPool, PoolTimeout

from amo_main_control.application.ports import SnapshotUnavailable
from amo_main_control.application.snapshot_format import (
    COMMAND_LIMIT,
    LIMIT,
    command_row,
    utc,
)
from amo_main_control.domain import dispatch_policy as policy
from amo_main_control.domain.enums import VehicleState

_VEHICLES = """
SELECT v.id, v.vehicle_no, v.dispatch_enabled, state.state_to, fms.details AS fms,
       t.battery_pct, t.x_m, t.y_m, t.yaw_rad, t.speed_mps, t.received_at,
       EXISTS (SELECT 1 FROM dispatches d
               WHERE d.vehicle_id = v.id AND d.status = 'ASSIGNED') AS busy
FROM vehicles v
LEFT JOIN LATERAL (
    SELECT state_to FROM operation_events
    WHERE vehicle_id = v.id AND state_scope = 'VEHICLE' ORDER BY id DESC LIMIT 1
) state ON TRUE
LEFT JOIN LATERAL (
    SELECT details FROM operation_events
    WHERE vehicle_id = v.id AND state_scope = 'FMS' ORDER BY id DESC LIMIT 1
) fms ON TRUE
LEFT JOIN LATERAL (
    SELECT battery_pct, x_m, y_m, yaw_rad, speed_mps, received_at
    FROM telemetry_samples
    WHERE vehicle_id = v.id ORDER BY received_at DESC, id DESC LIMIT 1
) t ON TRUE
ORDER BY v.vehicle_no
"""
_REQUESTS = """
SELECT r.id, p.place_key AS pickup, d.place_key AS destination, r.status
FROM service_requests r
JOIN places p ON p.id = r.pickup_place_id
LEFT JOIN places d ON d.id = r.destination_place_id
ORDER BY r.received_at DESC, r.id DESC LIMIT %s
"""
_EVENTS = """
SELECT e.id, e.received_at, e.event_type, v.vehicle_no,
       coalesce(e.details->>'message', e.details->>'cause', e.result_code,
                e.cause_code, e.producer) AS detail
FROM operation_events e LEFT JOIN vehicles v ON v.id = e.vehicle_id
WHERE e.state_scope IS DISTINCT FROM 'FMS'
ORDER BY e.received_at DESC, e.id DESC LIMIT %s
"""
_COMMANDS = """
SELECT c.id, v.vehicle_no, c.command_type, coalesce(c.params, '{}') AS params,
       c.status, c.outcome_code, c.issued_at, c.settled_at
FROM vehicle_commands c LEFT JOIN vehicles v ON v.id = c.vehicle_id
ORDER BY c.id DESC LIMIT %s
"""


def _configure(conn: psycopg.Connection[Any]) -> None:
    conn.read_only = True
    conn.isolation_level = psycopg.IsolationLevel.REPEATABLE_READ  # One moment.
    conn.row_factory = dict_row


class PgOperations:
    """Callable that returns the snapshot. Use as a context manager."""

    def __init__(self, dsn: str, timeout_s: float = 5.0) -> None:
        self._pool = ConnectionPool(
            dsn,
            min_size=1,
            max_size=4,
            timeout=timeout_s,
            open=False,
            check=ConnectionPool.check_connection,
            configure=_configure,
            kwargs={'connect_timeout': 5, 'options': '-c statement_timeout=5000'},
        )

    def __enter__(self) -> PgOperations:
        self._pool.open()
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        trace: TracebackType | None,
    ) -> None:
        self._pool.close()

    def __call__(self) -> dict[str, Any]:
        try:
            with self._pool.connection() as conn:
                return {
                    'vehicles': [_vehicle(r) for r in conn.execute(_VEHICLES)],
                    'requests': conn.execute(_REQUESTS, (LIMIT,)).fetchall(),
                    'events': [_event(r) for r in conn.execute(_EVENTS, (LIMIT,))],
                    'commands': [
                        command_row(*r.values())
                        for r in conn.execute(_COMMANDS, (COMMAND_LIMIT,))
                    ],
                    'signals': [
                        _signal(r)
                        for r in conn.execute(
                            'SELECT * FROM signal_latest ORDER BY signal_id'
                        )
                    ],
                }
        except (psycopg.Error, PoolTimeout) as error:
            raise SnapshotUnavailable(str(error)) from error


def _vehicle(row: DictRow) -> dict[str, Any]:
    fms = row['fms'] or {}  # None until the vehicle first registers.
    return {
        'id': row['id'],
        'vehicleNo': row['vehicle_no'],
        'status': row['state_to'] or 'UNKNOWN',
        'batteryPercent': row['battery_pct'],
        'connection': fms.get('connection', 'UNKNOWN'),
        # 'NONE' while stopped: the vehicle stopped without giving a reason.
        'stopReason': fms['stopReason'] if fms.get('stopped') else None,
        'xM': row['x_m'],
        'yM': row['y_m'],
        'yawRad': row['yaw_rad'],
        'speedMps': row['speed_mps'],
        'dispatchEnabled': row['dispatch_enabled'],
        'needsOperator': fms.get('awaitingRestart', False),
        'lastReportAt': utc(row['received_at']) or fms.get('lastReportAt'),
        'unavailableReason': _unavailable(row, fms),
    }


def _unavailable(row: DictRow, fms: dict[str, Any]) -> str | None:
    if not fms:
        return 'NOT_REGISTERED'
    candidate = policy.Candidate(
        vehicle_id=row['id'],
        state=VehicleState(row['state_to'] or VehicleState.CHARGING),
        dispatch_enabled=row['dispatch_enabled'],
        connected=fms.get('connection') == 'CONNECTED',
        paused=bool(fms.get('awaitingRestart') or fms.get('stopped')),
        has_open_dispatch=row['busy'],
        battery_percent=row['battery_pct'],
        pickup_eta_s=None,
    )
    return policy.unavailable_reason(candidate, policy.EnergyRule())


def _event(row: DictRow) -> dict[str, Any]:
    return {
        'id': row['id'],
        'time': utc(row['received_at']),
        'type': row['event_type'],
        'vehicle': row['vehicle_no'],
        'detail': row['detail'],
    }


def _signal(row: DictRow) -> dict[str, Any]:
    return {
        'receivedAt': utc(row['received_at']),
        'state': {
            'signalId': row['signal_id'],
            'seq': row['device_seq'],
            'phase': row['phase'],
            'mode': row['mode'],
            'holdTarget': row['hold_target'],
            'remainingMs': row['remaining_ms'],
            'uptimeMs': row['device_uptime_ms'],
            'plan': {
                'northGreenMs': row['north_green_ms'],
                'eastGreenMs': row['east_green_ms'],
                'yellowMs': row['yellow_ms'],
                'allRedMs': row['all_red_ms'],
                'eastYellowMs': row['east_yellow_ms'],
                'partnerEastMs': row['partner_east_ms'],
            },
            'planPending': row['plan_pending'],
            'lastCommand': row['last_command'],
            'commandResult': row['command_result'],
        },
    }
