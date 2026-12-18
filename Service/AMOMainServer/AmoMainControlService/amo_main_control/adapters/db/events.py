"""operation_events: the append-only log of everything that happened."""

from __future__ import annotations

from collections.abc import Callable

from psycopg.types.json import Jsonb

from amo_main_control.adapters.db.rows import Connection
from amo_main_control.application.records import Event


class EventRepository:
    def insert(self, conn: Connection, e: Event) -> None:
        # A refused report may name a vehicle or command that does not exist. The
        # sub-selects store NULL then; details.reported keeps what was received.
        conn.execute(
            """
            INSERT INTO operation_events (id, vehicle_id, request_id, dispatch_id,
                command_id, producer, event_key, event_type, state_scope, state_from,
                state_to, state_epoch, state_sequence, result_code, received_at,
                details)
            VALUES (nextval('amo_record_id'),
                (SELECT id FROM vehicles WHERE id = %s),
                (SELECT id FROM service_requests WHERE id = %s),
                (SELECT id FROM dispatches WHERE id = %s),
                (SELECT id FROM vehicle_commands WHERE id = %s),
                %s, %s, %s, %s, %s, %s, %s, %s, %s, %s, %s)
            """,
            (
                e.vehicle_id,
                e.request_id,
                e.dispatch_id,
                e.command_id,
                e.producer,
                e.event_key,
                e.type,
                e.state_scope,
                e.state_from,
                e.state_to,
                e.epoch,
                e.seq,
                e.result_code,
                e.received_at,
                Jsonb(e.details),
            ),
        )

    def exists(self, conn: Connection, producer: str, event_key: str) -> bool:
        row = conn.execute(
            'SELECT 1 FROM operation_events WHERE producer = %s AND event_key = %s',
            (producer, event_key),
        ).fetchone()
        return row is not None


class EventKeys(set[tuple[str, str]]):
    """Keys seen by this process; older ones are looked up in the database."""

    def __init__(self, stored: Callable[[str, str], bool]) -> None:
        super().__init__()
        self._stored = stored

    def __contains__(self, key: object) -> bool:
        if super().__contains__(key):
            return True
        return isinstance(key, tuple) and self._stored(*key)
