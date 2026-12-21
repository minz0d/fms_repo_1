"""Junction and merge arbitration by planned order (the 'reservation' rule).

The occupancy rule (`intersections.step`) lets in whoever reaches a free zone
first. This rule plans the order of the vehicles approaching a zone and makes
each one wait for the one before it to clear, which is how a multi-robot plan
is executed safely when robots run late (an action dependency graph): the
order is kept, not the clock. It adds three things to the occupancy rule:

1. Room to leave. A vehicle whose way out of the zone is blocked by a standing
   vehicle is not let in, so it never stops inside the junction or the merge.
2. Passengers first. A vehicle carrying a passenger that will reach the line
   within `YIELD_WITHIN_S` goes before an empty one already waiting there. The
   empty one waits at most `MAX_YIELD_S` for it.
3. Hand-over. A vehicle that was given the zone but cannot move (its guard or
   the operator stopped it before the line) gives it up after `HANDOVER_S`,
   instead of keeping everyone waiting for the grant timeout.

Occupancy stays the safety rule: nobody is let in while a vehicle is inside.
Pure functions; `application/intersections.py` builds the approaches.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

from amo_main_control.domain.intersections import (
    HOLD_TIMEOUT_S,
    Position,
    inside,
    wants_in,
)

YIELD_WITHIN_S = 3.0
MAX_YIELD_S = 10.0
HANDOVER_S = 5.0

PASSENGER, PICKUP, EMPTY = 0, 1, 2  # Priority: lower goes first.


@dataclass(frozen=True, slots=True)
class Approach:
    """A vehicle on an entry lane whose route goes into the zone."""

    eta_s: float  # Seconds until it reaches the line (0 at the line).
    priority: int = EMPTY
    able: bool = True  # May move now (not stopped by its guard or the operator).
    exit_clear: bool = True  # Room to leave the zone on its route.


@dataclass(slots=True)
class Reservation:
    holder: int | None = None
    granted_at: float = 0.0
    held: set[int] = field(default_factory=set)  # Vehicles stopped at its entries.
    order: tuple[int, ...] = ()  # Planned order through the zone, first first.
    at_line_since: dict[int, float] = field(default_factory=dict)
    unable_since: float | None = None  # The holder cannot move since then.
    why: dict[int, str] = field(default_factory=dict)  # Held: BUSY, EXIT, YIELD.


@dataclass(frozen=True, slots=True)
class Actions:
    hold: tuple[int, ...] = ()  # Send STOP (INTERSECTION_WAIT).
    release: tuple[int, ...] = ()  # Send RESUME.


def plan_order(
    approaches: Mapping[int, Approach],
    at_line_since: Mapping[int, float],
    now_s: float,
) -> tuple[int, ...]:
    """The order in which the approaching vehicles go through the zone.

    Vehicles that can go (able, with room to leave) come first, by the time
    they reach the line. A passenger ride gets `YIELD_WITHIN_S` of head start,
    and a vehicle that has waited `MAX_YIELD_S` at the line yields to no one.
    """

    def key(vid: int) -> tuple[bool, float, float, int, int]:
        a = approaches[vid]
        waited = now_s - at_line_since[vid] if vid in at_line_since else 0.0
        if waited >= MAX_YIELD_S:
            when = -waited
        else:
            when = a.eta_s - (YIELD_WITHIN_S if a.priority == PASSENGER else 0.0)
        since = at_line_since.get(vid, now_s + a.eta_s)
        return (not (a.able and a.exit_clear), when, since, a.priority, vid)

    return tuple(sorted(approaches, key=key))


def step(
    zone,
    state: Reservation,
    positions: Mapping[int, Position | None],
    now_s: float,
    approaches: Mapping[int, Approach],
) -> Actions:
    """Update the zone for these positions and approaches; return the commands.

    `approaches`: the vehicles on a drive that are on an entry lane and whose
    route enters the zone. Vehicles not in it are never held (a vehicle at a
    kerb stop on an entry lane is not about to enter).
    """
    hold: list[int] = []
    release: list[int] = []
    at_line = [v for v in approaches if wants_in(zone, positions.get(v))]
    for vid in at_line:
        state.at_line_since.setdefault(vid, now_s)
    for vid in list(state.at_line_since):
        if vid not in at_line:
            del state.at_line_since[vid]

    if state.holder is not None:
        holder, pos = state.holder, positions.get(state.holder)
        is_inside = inside(zone, pos)
        gone = holder not in positions
        through = pos is not None and not is_inside and not wants_in(zone, pos)
        timed_out = now_s - state.granted_at > HOLD_TIMEOUT_S
        approach = approaches.get(holder)
        stuck = not is_inside and approach is not None and not approach.able
        if not stuck:
            state.unable_since = None
        elif state.unable_since is None:
            state.unable_since = now_s
        handed_over = stuck and now_s - (state.unable_since or now_s) >= HANDOVER_S
        if gone or through or timed_out or handed_over:
            state.holder, state.unable_since = None, None

    state.order = plan_order(approaches, state.at_line_since, now_s)
    busy_by = [v for v, p in positions.items() if v != state.holder and inside(zone, p)]
    busy = state.holder is not None or bool(busy_by)

    # Vehicles that drove on (or disappeared) are no longer held by this zone.
    for vid in list(state.held):
        if vid not in at_line and vid != state.holder:
            state.held.discard(vid)
            state.why.pop(vid, None)
            if vid in positions:
                release.append(vid)

    def keep(vid: int, why: str) -> None:
        state.why[vid] = why
        if vid not in state.held:
            state.held.add(vid)
            hold.append(vid)

    first = next(
        (v for v in state.order if approaches[v].able and approaches[v].exit_clear),
        None,
    )
    for vid in at_line:
        if vid == state.holder:
            continue
        if not busy and vid == first:
            state.holder, state.granted_at = vid, now_s
            busy = True
            state.why.pop(vid, None)
            if vid in state.held:
                state.held.discard(vid)
                release.append(vid)
        elif not approaches[vid].exit_clear:
            keep(vid, 'EXIT')
        elif busy:
            keep(vid, 'BUSY')
        else:
            keep(vid, 'YIELD')  # Free, but the vehicle ahead in the order is coming.
    return Actions(tuple(hold), tuple(release))
