"""Intersection and merge arbitration: one vehicle in a conflict zone at a time.

IF-06 as behaviour, with the commands the vehicles already run (STOP / RESUME,
stop reason INTERSECTION_WAIT) instead of the grant messages: Main Control holds
a vehicle at the end of an entry lane (the stop or yield line) while the zone is
busy, and releases it when the zone is free, one at a time (`holder`). Vehicles
already on a zone lane that is not an entry (the loop lane a merge joins) have
priority: they are never held, they only make the zone busy.

Pure functions over positions; the service around them sends the commands.
Positions: vehicle id -> (lane id, distance along, lane length), for connected
vehicles that stand on a lane.
"""

from __future__ import annotations

from collections.abc import Collection, Mapping
from dataclasses import dataclass, field

Position = tuple[str, float, float]

HOLD_BEFORE_END_M = 0.20  # On an entry lane this close to its end: wants in.
HOLD_TIMEOUT_S = 45.0  # A holder that never clears the zone loses its grant.


@dataclass(slots=True)
class ZoneState:
    holder: int | None = None
    granted_at: float = 0.0
    held: set[int] = field(default_factory=set)  # Vehicles stopped at its entries.


@dataclass(frozen=True, slots=True)
class Actions:
    hold: tuple[int, ...] = ()  # Send STOP (INTERSECTION_WAIT).
    release: tuple[int, ...] = ()  # Send RESUME.


def wants_in(zone, position: Position | None) -> bool:
    """Standing on an entry lane, close to its end (the line)."""
    if position is None:
        return False
    lane, s, length = position
    return lane in zone.entries and length - s <= HOLD_BEFORE_END_M


def inside(zone, position: Position | None) -> bool:
    return position is not None and zone.occupies(position[0], position[1])


def step(
    zone,
    state: ZoneState,
    positions: Mapping[int, Position | None],
    now_s: float,
    driving: Collection[int] | None = None,
) -> Actions:
    """Update the zone's state for these positions; return the commands to send.

    Order: 1. a holder that left the zone (or timed out, or vanished) releases
    it; 2. the zone is busy if someone holds it or stands inside it; 3. every
    vehicle that wants in is held while busy; when free, the first waiting one
    (the longest held first, else any) is granted and released.

    `driving`: the vehicles on a drive. Only those want in: a vehicle boarding
    at a kerb stop near the end of an entry lane (S1, S3 on G-3) is not about
    to enter, and granting it the zone would block it for the grant timeout.
    None: every vehicle counts (the rule on its own, in tests).
    """
    hold: list[int] = []
    release: list[int] = []
    if state.holder is not None:
        pos = positions.get(state.holder)
        gone = state.holder not in positions
        through = pos is not None and not inside(zone, pos) and not wants_in(zone, pos)
        timed_out = now_s - state.granted_at > HOLD_TIMEOUT_S
        if gone or through or timed_out:
            state.holder = None
    busy_by = [
        vid
        for vid, pos in positions.items()
        if vid != state.holder and inside(zone, pos)
    ]
    busy = state.holder is not None or bool(busy_by)
    waiting = [
        vid
        for vid, pos in positions.items()
        if wants_in(zone, pos) and (driving is None or vid in driving)
    ]
    # Vehicles that drove on (or disappeared) are no longer held by this zone.
    for vid in list(state.held):
        if vid not in waiting and vid != state.holder:
            state.held.discard(vid)
            if vid in positions:
                release.append(vid)  # Let it go rather than leave it stopped.
    if busy:
        for vid in waiting:
            if vid != state.holder and vid not in state.held:
                state.held.add(vid)
                hold.append(vid)
        return Actions(tuple(hold), tuple(release))
    if waiting:
        first = next((v for v in waiting if v in state.held), waiting[0])
        state.holder, state.granted_at = first, now_s
        if first in state.held:
            state.held.discard(first)
            release.append(first)
        for vid in waiting:
            if vid != first and vid not in state.held:
                state.held.add(vid)
                hold.append(vid)
    return Actions(tuple(hold), tuple(release))
