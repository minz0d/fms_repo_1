"""Shared shape of the operations snapshot (memory and PostgreSQL readers).

Added in Stage 5 for the FMS screen (관제 기술조사 · Pinky Pro 다중 차량 관제):
- `commands[]`: the newest commands, so the screen can tell "sent, no answer
  yet" (`ISSUED`) from accepted, done, refused or lost (`FAILED` `NO_ACK`).
- per vehicle `lastReportAt`: when anything last came from it, to show how old
  a position is; `unavailableReason`: why it cannot take a ride now.
"""

from __future__ import annotations

from datetime import UTC, datetime
from typing import Any

LIMIT = 50  # Newest requests and events.
COMMAND_LIMIT = 20


def utc(value: datetime | None) -> str | None:
    if value is None:
        return None
    return value.astimezone(UTC).isoformat().replace('+00:00', 'Z')


def command_row(
    command_id: int,
    vehicle_no: str | None,
    command_type: str,
    params: dict[str, Any],
    status: str,
    outcome: str | None,
    issued_at: datetime,
    settled_at: datetime | None,
) -> dict[str, Any]:
    target = ' '.join(
        str(params[k])
        for k in ('target_kind', 'target_place_key', 'wait_mode', 'reason_code')
        if params.get(k)
    )
    return {
        'id': command_id,
        'vehicle': vehicle_no,
        'type': command_type,
        'target': target or None,
        'status': status,
        'outcome': outcome or None,
        'issuedAt': utc(issued_at),
        'settledAt': utc(settled_at),
    }
