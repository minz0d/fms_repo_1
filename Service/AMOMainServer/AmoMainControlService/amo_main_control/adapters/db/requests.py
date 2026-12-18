"""service_requests: taxi (ONE_WAY) calls. Places are stored by id, used by key."""

from __future__ import annotations

from amo_main_control.adapters.db.rows import Connection, enum_or_none, values
from amo_main_control.application.records import RideRequest
from amo_main_control.domain.enums import RequestStatus, ServiceType, WaitReason


class UnknownPlace(LookupError):
    """A pickup or destination is not a place of the configured map version."""


class RequestRepository:
    def __init__(self, map_version: str) -> None:
        self.map_version = map_version

    def load(self, conn: Connection) -> dict[int, RideRequest]:
        rows = conn.execute(
            """
            SELECT r.id, r.user_id, r.idempotency_key, p.place_key, d.place_key,
                   r.received_at, r.status, r.wait_reason_code
            FROM service_requests r
            JOIN places p ON p.id = r.pickup_place_id
            JOIN places d ON d.id = r.destination_place_id
            WHERE r.service_type = %s AND r.status = ANY(%s)
            ORDER BY r.id
            """,
            (ServiceType.ONE_WAY, values(RequestStatus)),
        )
        return {
            row[0]: RideRequest(
                *row[:6],
                status=RequestStatus(row[6]),
                wait_reason=enum_or_none(WaitReason, row[7]),
            )
            for row in rows
        }

    def insert(self, conn: Connection, r: RideRequest) -> None:
        conn.execute(
            """
            INSERT INTO service_requests (id, user_id, idempotency_key, service_type,
                pickup_place_id, destination_place_id, received_at, source_channel,
                status, wait_reason_code)
            VALUES (%s, %s, %s, %s, %s, %s, %s, 'APP', %s, %s)
            """,
            (
                r.id,
                r.user_id,
                r.idempotency_key,
                ServiceType.ONE_WAY,
                self._place_id(conn, r.pickup),
                self._place_id(conn, r.destination),
                r.received_at,
                r.status,
                r.wait_reason,
            ),
        )

    def update(self, conn: Connection, r: RideRequest) -> None:
        conn.execute(
            'UPDATE service_requests SET status = %s, wait_reason_code = %s'
            ' WHERE id = %s',
            (r.status, r.wait_reason, r.id),
        )

    def _place_id(self, conn: Connection, key: str) -> int:
        row = conn.execute(
            """
            SELECT p.id FROM places p JOIN map_versions m ON m.id = p.map_version_id
            WHERE m.version_key = %s AND p.place_key = %s
            """,
            (self.map_version, key),
        ).fetchone()
        if row is None:
            raise UnknownPlace(f'{key} is not on map {self.map_version}')
        return row[0]
