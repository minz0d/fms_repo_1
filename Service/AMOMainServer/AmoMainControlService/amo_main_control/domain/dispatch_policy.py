"""Dispatch rule: which vehicle takes a paid ride request.

Source: FMS 동작 명세, "배차 규칙".
1. Requests are served in server receive order (received_at), not called_at.
2. Candidates: dispatch enabled, connected, not paused, no open dispatch,
   state IDLE or TO_DEPOT (reassign while returning), enough battery.
3. Pick the earliest pickup ETA; on a tie, more battery.

Lookahead (proposed, on top of the rule): a vehicle still on a ride that ends
soon competes with the time it has left added to its pickup ETA
(`busy_for_s`). If it would reach the pickup earlier than any free vehicle by
`reserve_margin_s`, the request waits for it (`Decision.reserved_vehicle_id`)
instead of sending a farther free vehicle; the real assignment happens when
the vehicle is free, through the same rule. A free vehicle that is about as
fast still wins, so a ride never waits on a job that may overrun.

Energy: on the Pinky Pro the constant load (Pi 5, LiDAR, camera, Wi-Fi) is most
of the power, so energy for a job is about drain rate x time (finding from
pinky-security-patrol energy_planner.py). The drain rate is not calibrated yet.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass, field
from datetime import datetime

from amo_main_control.domain.enums import VehicleState, WaitReason

DISPATCHABLE_STATES = frozenset({VehicleState.IDLE, VehicleState.TO_DEPOT})


@dataclass(frozen=True, slots=True)
class EnergyRule:
    min_percent: float = 25.0  # 7.0 V on Pinky's default line.
    drain_percent_per_min: float = 1.0  # Placeholder until measured.

    def required_percent(self, seconds: float) -> float:
        return self.min_percent + self.drain_percent_per_min * seconds / 60.0


@dataclass(frozen=True, slots=True)
class Candidate:
    vehicle_id: int
    state: VehicleState
    dispatch_enabled: bool
    connected: bool
    paused: bool
    has_open_dispatch: bool
    battery_percent: float | None
    pickup_eta_s: float | None  # None: no route from the vehicle to the pickup.
    # Lookahead: seconds until the vehicle's current ride ends (None: free now,
    # or busy too long to count). pickup_eta_s then includes this time.
    busy_for_s: float | None = None


@dataclass(frozen=True, slots=True)
class Decision:
    vehicle_id: int | None
    pickup_eta_s: float | None = None
    wait_reason: WaitReason | None = None
    # No vehicle now, but this busy one will be the fastest: wait for it.
    reserved_vehicle_id: int | None = None
    # Why each other vehicle was not chosen, for the dispatch event log (SR-035).
    rejected: dict[int, str] = field(default_factory=dict)


def reject_reason(
    c: Candidate, job_s: float, rule: EnergyRule
) -> tuple[str | None, bool]:
    """Return (reason or None, rejected only for battery)."""
    if not c.dispatch_enabled:
        return 'DISPATCH_DISABLED', False
    if not c.connected:
        return 'NOT_CONNECTED', False
    if c.paused:
        return 'PAUSED', False
    if c.has_open_dispatch and c.busy_for_s is None:
        return 'BUSY', False
    if not c.has_open_dispatch and c.state not in DISPATCHABLE_STATES:
        return f'STATE_{c.state}', False
    if c.pickup_eta_s is None:
        return 'NO_ROUTE', False
    if c.battery_percent is None:
        return 'BATTERY_UNKNOWN', False
    needed = rule.required_percent(c.pickup_eta_s + job_s)
    if c.battery_percent < needed:
        return f'BATTERY {c.battery_percent:.0f} < {needed:.0f} %', True
    return None, False


def unavailable_reason(c: Candidate, rule: EnergyRule) -> str | None:
    """Why a vehicle cannot take a new ride now, for the FMS screen.

    None if it could, or if it is serving a ride already (busy is not a fault).
    Unlike `reject_reason` this needs no ride: only the minimum battery counts.
    """
    if not c.dispatch_enabled:
        return 'DISPATCH_DISABLED'
    if not c.connected:
        return 'NOT_CONNECTED'
    if c.paused:
        return 'PAUSED'
    if c.has_open_dispatch:
        return None
    if c.state not in DISPATCHABLE_STATES:
        return f'STATE_{c.state}'
    if c.battery_percent is None:
        return 'BATTERY_UNKNOWN'
    if c.battery_percent < rule.min_percent:
        return 'BATTERY_LOW'
    return None


def pick(
    candidates: Iterable[Candidate],
    trip_s: float,
    return_s: float,
    rule: EnergyRule | None = None,
    reserve_margin_s: float = 10.0,
) -> Decision:
    """Choose a vehicle. trip_s: pickup -> destination, return_s: dest -> depot."""
    rule = rule or EnergyRule()
    eligible: list[Candidate] = []
    rejected: dict[int, str] = {}
    battery_only = False
    for c in candidates:
        reason, battery = reject_reason(c, trip_s + return_s, rule)
        if reason is None:
            eligible.append(c)
        else:
            rejected[c.vehicle_id] = reason
            battery_only = battery_only or battery
    if not eligible:
        wait = (
            WaitReason.BATTERY_LIMIT
            if battery_only
            else WaitReason.NO_AVAILABLE_VEHICLE
        )
        return Decision(None, wait_reason=wait, rejected=rejected)

    def order(c: Candidate) -> tuple[float, float]:
        return (c.pickup_eta_s or 0.0, -(c.battery_percent or 0.0))

    free = [c for c in eligible if c.busy_for_s is None]
    busy = [c for c in eligible if c.busy_for_s is not None]
    best = min(free, key=order) if free else None
    soon = min(busy, key=order) if busy else None
    if soon is not None and (
        best is None or (soon.pickup_eta_s or 0.0) + reserve_margin_s < order(best)[0]
    ):
        for c in eligible:
            if c is not soon:
                rejected[c.vehicle_id] = f'LATER_ETA {c.pickup_eta_s:.0f} s'
        rejected[soon.vehicle_id] = f'BUSY_FOR {soon.busy_for_s:.0f} s'
        return Decision(
            None,
            soon.pickup_eta_s,
            wait_reason=WaitReason.NO_AVAILABLE_VEHICLE,
            reserved_vehicle_id=soon.vehicle_id,
            rejected=rejected,
        )
    assert best is not None
    for c in eligible:
        if c is not best:
            rejected[c.vehicle_id] = f'LATER_ETA {c.pickup_eta_s:.0f} s'
    return Decision(best.vehicle_id, best.pickup_eta_s, rejected=rejected)


@dataclass(frozen=True, slots=True)
class QueuedRequest:
    request_id: int
    received_at: datetime


def service_order(requests: Iterable[QueuedRequest]) -> list[int]:
    """Request ids in the order they get a vehicle (receive time, then id)."""
    return [
        r.request_id
        for r in sorted(requests, key=lambda r: (r.received_at, r.request_id))
    ]
