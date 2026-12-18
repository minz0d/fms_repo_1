"""dispatches: which vehicle serves which call."""

from __future__ import annotations

from datetime import datetime, timedelta

from amo_main_control.adapters.db.rows import Connection, enum_or_none, values
from amo_main_control.application.records import Dispatch
from amo_main_control.domain.enums import DispatchStatus, EndReason, ServiceType


class DispatchRepository:
    def load(self, conn: Connection) -> dict[int, Dispatch]:
        rows = conn.execute(
            """
            SELECT d.id, d.request_id, d.vehicle_id, d.assigned_at,
                   extract(epoch FROM d.pickup_eta_at - d.assigned_at)::float8,
                   d.status, d.ended_at, d.end_reason_code
            FROM dispatches d JOIN service_requests r ON r.id = d.request_id
            WHERE r.service_type = %s AND d.status = ANY(%s)
            ORDER BY d.id
            """,
            (ServiceType.ONE_WAY, values(DispatchStatus)),
        )
        return {
            row[0]: Dispatch(
                *row[:5],
                status=DispatchStatus(row[5]),
                ended_at=row[6],
                end_reason=enum_or_none(EndReason, row[7]),
            )
            for row in rows
        }

    def insert(self, conn: Connection, d: Dispatch) -> None:
        conn.execute(
            """
            INSERT INTO dispatches (id, request_id, vehicle_id, status, assigned_at,
                pickup_eta_at, ended_at, end_reason_code)
            VALUES (%s, %s, %s, %s, %s, %s, %s, %s)
            """,
            (
                d.id,
                d.request_id,
                d.vehicle_id,
                d.status,
                d.assigned_at,
                _eta_at(d),
                d.ended_at,
                d.end_reason,
            ),
        )

    def update(self, conn: Connection, d: Dispatch) -> None:
        conn.execute(
            'UPDATE dispatches SET status = %s, ended_at = %s, end_reason_code = %s'
            ' WHERE id = %s',
            (d.status, d.ended_at, d.end_reason, d.id),
        )


def _eta_at(d: Dispatch) -> datetime | None:
    if d.pickup_eta_s is None:
        return None
    return d.assigned_at + timedelta(seconds=d.pickup_eta_s)
