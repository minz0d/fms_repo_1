"""Operations snapshot built from the store in memory (simulation without a DB).

Same keys and meaning as adapters/db/snapshot.py, which reads PostgreSQL. With a
database the PostgreSQL reader is used, so the snapshot shows what was committed.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from typing import Any

from amo_main_control.application.records import Event, Vehicle
from amo_main_control.application.snapshot_format import (
    COMMAND_LIMIT,
    LIMIT,
    command_row,
    utc,
)
from amo_main_control.application.store import Store
from amo_main_control.domain import dispatch_policy as policy


class MemoryOperations:
    def __init__(
        self,
        store: Store,
        energy: policy.EnergyRule | None = None,
        signals: Callable[[], list[dict[str, Any]]] | None = None,
    ) -> None:
        """`signals`: latest signal controller states (simulation), if any."""
        self._store = store
        self._energy = energy or policy.EnergyRule()
        self._signals = signals or list

    def __call__(self) -> dict[str, Any]:
        with self._store.transaction() as store:
            vehicles = sorted(store.vehicles.values(), key=lambda v: v.vehicle_no)
            requests = sorted(
                store.requests.values(),
                key=lambda r: (r.received_at, r.id),
                reverse=True,
            )[:LIMIT]
            # Position in the event list: stable between polls.
            events = [
                (n, e) for n, e in enumerate(store.events) if e.state_scope != 'FMS'
            ][-LIMIT:]
            commands = sorted(store.commands.values(), key=lambda c: -c.id)
            return {
                'vehicles': [self._vehicle(store, v) for v in vehicles],
                'requests': [
                    {
                        'id': r.id,
                        'pickup': r.pickup,
                        'destination': r.destination,
                        'status': str(r.status),
                    }
                    for r in requests
                ],
                'events': [_event(store, e, n) for n, e in reversed(events)],
                'commands': [
                    command_row(
                        c.id,
                        _vehicle_no(store, c.vehicle_id),
                        str(c.type),
                        c.params,
                        str(c.status),
                        c.outcome,
                        c.issued_at,
                        c.settled_at,
                    )  # fmt: skip
                    for c in commands[:COMMAND_LIMIT]
                ],
                'signals': self._signals(),
            }

    def _vehicle(self, store: Store, v: Vehicle) -> dict[str, Any]:
        registered, sampled = bool(v.epoch), bool(v.last_seq)
        candidate = policy.Candidate(
            vehicle_id=v.id,
            state=v.state,
            dispatch_enabled=v.dispatch_enabled,
            connected=v.connected,
            paused=v.awaiting_restart or v.stopped,
            has_open_dispatch=store.open_dispatch_of_vehicle(v.id) is not None,
            battery_percent=v.battery.percent,
            pickup_eta_s=None,
        )
        return {
            'id': v.id,
            'vehicleNo': v.vehicle_no,
            'status': str(v.state) if registered else 'UNKNOWN',
            'batteryPercent': v.battery.percent,
            'connection': _connection(v),
            'stopReason': str(v.stop_reason) if v.stopped else None,
            'xM': _number(v.x_m) if sampled else None,
            'yM': _number(v.y_m) if sampled else None,
            'yawRad': _number(v.yaw_rad) if sampled else None,
            'speedMps': _number(v.speed_mps) if sampled else None,
            'dispatchEnabled': v.dispatch_enabled,
            'needsOperator': v.awaiting_restart,
            'stuckSince': utc(v.stuck_since),
            'lastReportAt': utc(v.last_report_at),
            'unavailableReason': (
                policy.unavailable_reason(candidate, self._energy)
                if registered
                else 'NOT_REGISTERED'
            ),
        }


def _connection(v: Vehicle) -> str:
    if not v.epoch:
        return 'UNKNOWN'
    return 'CONNECTED' if v.connected else 'DISCONNECTED'


def _vehicle_no(store: Store, vehicle_id: int | None) -> str | None:
    vehicle = store.vehicles.get(vehicle_id) if vehicle_id else None
    return vehicle.vehicle_no if vehicle else None


def _seconds(value: Any) -> str | None:
    return f'{float(value):.0f}' if isinstance(value, int | float) else None


def event_detail(store: Store, e: Event) -> str:
    """The event's facts as `key=value` words; the screen names them in Korean.

    Keys: to, lanes, eta (s), avoid, blocked, rev, zone, after (vehicle), why,
    for (s), lane, near (vehicle), gap (m),
    request, from, state, place, stop, command, result, refused (a report
    that was not applied: its result code). Empty values are left out.
    """
    d, t = e.details, e.type
    words: dict[str, Any] = {}
    if t == 'ROUTE_PLANNED':
        words = {
            'to': d.get('target'),
            'lanes': len(d.get('lanes') or ()),
            'eta': _seconds(d.get('eta_s')),
            'avoid': ','.join(d.get('closed') or ())
            if d.get('avoids_others')
            else None,
        }
    elif t == 'ROUTE_CHANGED':
        words = {'blocked': d.get('blocked'), 'rev': d.get('revision_no')}
    elif t == 'INTERSECTION_HOLD':
        words = {
            'zone': d.get('zone'),
            'after': _vehicle_no(store, d.get('holder')),
            'why': d.get('why'),
        }
    elif t == 'INTERSECTION_GRANT':
        words = {'zone': d.get('zone')}
    elif t == 'VEHICLE_STUCK':
        words = {
            'for': _seconds(d.get('stood_s')),
            'lane': d.get('lane'),
            'near': d.get('near'),
            'gap': d.get('near_m'),
        }
    elif t == 'VEHICLE_UNSTUCK':
        words = {'for': _seconds(d.get('stood_s'))}
    elif t.startswith(('PASSENGER_', 'REQUEST_', 'DISPATCH_ENDED')):
        words = {'request': e.request_id}
    elif t in ('DISPATCH_RESERVED', 'DISPATCH_ASSIGNED'):
        words = {'request': e.request_id, 'eta': _seconds(d.get('pickup_eta_s'))}
    elif e.producer == 'VEHICLE':
        command = store.commands.get(e.command_id) if e.command_id else None
        words = {
            'command': command.type if command else None,
            'result': d.get('result'),
            'from': e.state_from,
            'state': e.state_to,
            'place': d.get('place'),
            'stop': d.get('stop_reason'),
        }
        if e.result_code and str(e.result_code) != 'APPLIED':
            words['refused'] = e.result_code
    text = ' '.join(f'{k}={v}' for k, v in words.items() if v not in (None, '', 0))
    if text:
        return text
    return str(
        d.get('message')
        or d.get('cause')
        or (str(e.result_code) if e.result_code else None)
        or e.producer
    )


def _event(store: Store, e: Event, index: int) -> dict[str, Any]:
    detail = event_detail(store, e)
    return {
        'id': index + 1,  # Events have no id before they are stored.
        'time': utc(e.received_at),
        'type': e.type,
        'vehicle': _vehicle_no(store, e.vehicle_id),
        'detail': str(detail),
    }


def _number(value: float) -> float | None:
    return value if math.isfinite(value) else None
