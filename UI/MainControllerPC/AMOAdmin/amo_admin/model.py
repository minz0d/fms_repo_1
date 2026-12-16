"""The operations snapshot as typed records (keys in interfaces/tcp/README.md).

Parsing is lenient: a missing or malformed field becomes None or a default, so
an older or newer server still draws. Times are UTC.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import UTC, datetime
from typing import Any

from amo_admin.signal_state import SignalState, parse_signals


@dataclass(frozen=True, slots=True)
class Vehicle:
    id: int
    number: str
    status: str
    connection: str
    battery_percent: float | None = None
    stop_reason: str | None = None
    x_m: float | None = None
    y_m: float | None = None
    yaw_rad: float | None = None
    speed_mps: float | None = None
    dispatch_enabled: bool = True
    needs_operator: bool = False
    last_report_at: datetime | None = None
    unavailable_reason: str | None = None
    stuck_since: datetime | None = None  # On a drive but not moving since then.

    @property
    def stopped(self) -> bool:
        return self.stop_reason is not None

    @property
    def held(self) -> bool:
        """Waiting at a junction or merge for Main Control: it goes by itself."""
        return self.stop_reason == 'INTERSECTION_WAIT'

    @property
    def needs_attention(self) -> bool:
        """Shown in the alert list: the operator should look at it."""
        # A vehicle that never registered (UNKNOWN) may simply be switched off.
        lost = self.connection == 'DISCONNECTED'
        stuck = self.stuck_since is not None
        return self.needs_operator or (self.stopped and not self.held) or lost or stuck

    def age_s(self, now: datetime) -> float | None:
        if self.last_report_at is None:
            return None
        return max(0.0, (now - self.last_report_at).total_seconds())


@dataclass(frozen=True, slots=True)
class Request:
    id: int
    pickup: str
    destination: str | None
    status: str


@dataclass(frozen=True, slots=True)
class Event:
    id: int
    time: datetime | None
    type: str
    vehicle: str | None
    detail: str | None


@dataclass(frozen=True, slots=True)
class Command:
    id: int
    vehicle: str | None
    type: str
    target: str | None
    status: str
    outcome: str | None
    issued_at: datetime | None
    settled_at: datetime | None


@dataclass(frozen=True, slots=True)
class Snapshot:
    vehicles: tuple[Vehicle, ...] = ()
    requests: tuple[Request, ...] = ()
    events: tuple[Event, ...] = ()
    commands: tuple[Command, ...] = ()
    signals: tuple[SignalState, ...] = ()
    received_at: datetime = field(default_factory=lambda: datetime.now(UTC))

    def vehicle(self, vehicle_id: int) -> Vehicle | None:
        return next((v for v in self.vehicles if v.id == vehicle_id), None)


def parse(document: Any, received_at: datetime | None = None) -> Snapshot:
    """Raise ValueError only if the document is not an object at all."""
    if not isinstance(document, dict):
        raise ValueError('snapshot is not an object')
    return Snapshot(
        vehicles=tuple(_rows(document, 'vehicles', _vehicle)),
        requests=tuple(_rows(document, 'requests', _request)),
        events=tuple(_rows(document, 'events', _event)),
        commands=tuple(_rows(document, 'commands', _command)),
        signals=parse_signals(document.get('signals'), _time),
        received_at=received_at or datetime.now(UTC),
    )


def _rows(document: dict, key: str, build) -> list:
    rows = document.get(key)
    if not isinstance(rows, list):
        return []
    out = []
    for row in rows:
        if isinstance(row, dict) and isinstance(row.get('id'), int):
            out.append(build(row))
    return out


def _vehicle(r: dict) -> Vehicle:
    return Vehicle(
        id=r['id'],
        number=str(r.get('vehicleNo') or f'#{r["id"]}'),
        status=str(r.get('status') or 'UNKNOWN'),
        connection=str(r.get('connection') or 'UNKNOWN'),
        battery_percent=_number(r.get('batteryPercent')),
        stop_reason=_text(r.get('stopReason')),
        x_m=_number(r.get('xM')),
        y_m=_number(r.get('yM')),
        yaw_rad=_number(r.get('yawRad')),
        speed_mps=_number(r.get('speedMps')),
        dispatch_enabled=r.get('dispatchEnabled') is not False,
        needs_operator=r.get('needsOperator') is True,
        last_report_at=_time(r.get('lastReportAt')),
        unavailable_reason=_text(r.get('unavailableReason')),
        stuck_since=_time(r.get('stuckSince')),
    )


def _request(r: dict) -> Request:
    return Request(r['id'], str(r.get('pickup') or '?'), _text(r.get('destination')),
                   str(r.get('status') or 'UNKNOWN'))  # fmt: skip


def _event(r: dict) -> Event:
    return Event(r['id'], _time(r.get('time')), str(r.get('type') or '?'),
                 _text(r.get('vehicle')), _text(r.get('detail')))  # fmt: skip


def _command(r: dict) -> Command:
    return Command(
        r['id'], _text(r.get('vehicle')), str(r.get('type') or '?'),
        _text(r.get('target')), str(r.get('status') or 'UNKNOWN'),
        _text(r.get('outcome')), _time(r.get('issuedAt')), _time(r.get('settledAt')),
    )  # fmt: skip


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, int | float):
        return None
    return float(value) if math.isfinite(value) else None


def _text(value: Any) -> str | None:
    return value if isinstance(value, str) and value else None


def _time(value: Any) -> datetime | None:
    if not isinstance(value, str):
        return None
    try:
        parsed = datetime.fromisoformat(value.replace('Z', '+00:00'))
    except ValueError:
        return None
    return parsed if parsed.tzinfo else parsed.replace(tzinfo=UTC)
