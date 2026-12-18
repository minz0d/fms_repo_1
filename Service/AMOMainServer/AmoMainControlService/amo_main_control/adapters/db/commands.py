"""vehicle_commands: recorded before they are sent (IF-04)."""

from __future__ import annotations

from collections.abc import Iterable

from psycopg.types.json import Jsonb

from amo_main_control.adapters.db.rows import Connection, values
from amo_main_control.application.context import OPEN_COMMAND
from amo_main_control.application.records import Command
from amo_main_control.domain.enums import CommandStatus, CommandType


class CommandRepository:
    def load(self, conn: Connection, epochs: Iterable[str]) -> dict[int, Command]:
        """Open commands, and all of the vehicles' current epochs."""
        rows = conn.execute(
            """
            SELECT id, vehicle_id, coalesce(dispatch_id, 0), command_type,
                   coalesce(params, '{}'), connection_epoch, issued_at, status,
                   settled_at, coalesce(outcome_code, ''), valid_until
            FROM vehicle_commands
            WHERE (status = ANY(%s) OR connection_epoch = ANY(%s))
              AND command_type = ANY(%s)
            ORDER BY id
            """,
            (list(OPEN_COMMAND), list(epochs), values(CommandType)),
        )
        return {
            row[0]: Command(
                *row[:3],
                CommandType(row[3]),
                *row[4:7],
                status=CommandStatus(row[7]),
                settled_at=row[8],
                outcome=row[9],
                valid_until=row[10],
            )
            for row in rows
        }

    def insert(self, conn: Connection, c: Command) -> None:
        conn.execute(
            """
            INSERT INTO vehicle_commands (id, vehicle_id, dispatch_id, command_type,
                params, issuer_ref, connection_epoch, issued_at, valid_until, status,
                settled_at, outcome_code)
            VALUES (%s, %s, %s, %s, %s, 'FMS', %s, %s, %s, %s, %s, %s)
            """,
            (
                c.id,
                c.vehicle_id,
                c.dispatch_id or None,
                c.type,
                Jsonb(c.params),
                c.epoch,
                c.issued_at,
                c.valid_until,
                c.status,
                c.settled_at,
                c.outcome or None,
            ),
        )

    def update(self, conn: Connection, c: Command) -> None:
        conn.execute(
            'UPDATE vehicle_commands SET status = %s, settled_at = %s,'
            ' outcome_code = %s WHERE id = %s',
            (c.status, c.settled_at, c.outcome or None, c.id),
        )
