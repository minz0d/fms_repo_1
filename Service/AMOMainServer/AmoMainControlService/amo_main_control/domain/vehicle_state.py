"""Vehicle state machine: the 26 transitions of the integrated State Architecture.

The FMS orders a transition with a command; the vehicle's STATE_CHANGED report
confirms it. Stop reasons and dispatch exclusion are not states.
Source: FMS 동작 명세, "차량 상태 머신 (VehicleState)".
"""

from __future__ import annotations

from dataclasses import dataclass

from amo_main_control.domain.enums import VehicleState as S

INITIAL_STATE = S.CHARGING


@dataclass(frozen=True, slots=True)
class Transition:
    number: int
    source: S
    target: S
    trigger: str
    services: str


TRANSITIONS: tuple[Transition, ...] = (
    Transition(2, S.CHARGING, S.IDLE, 'battery >= 70 %', 'all'),
    Transition(3, S.CHARGING, S.OFF_DUTY, 'end of operation', 'all'),
    Transition(4, S.IDLE, S.TO_PICKUP, 'call assigned', 'taxi, rent'),
    Transition(5, S.IDLE, S.TO_CARGO_DEPOT, 'cargo call assigned', 'cargo'),
    Transition(6, S.TO_PICKUP, S.WAIT_BOARDING, 'arrived at pickup', 'all'),
    Transition(7, S.TO_PICKUP, S.TO_DEPOT, 'call cancelled', 'all'),
    Transition(8, S.WAIT_BOARDING, S.TO_DEPOT, 'cancelled or no-show', 'all'),
    Transition(9, S.WAIT_BOARDING, S.TO_DEST, 'boarding confirmed', 'all'),
    Transition(10, S.TO_DEST, S.STOPPED_WAIT, 'arrived at destination', 'all'),
    Transition(11, S.STOPPED_WAIT, S.TO_DEST, 'extra destination', 'taxi, rent'),
    Transition(12, S.STOPPED_WAIT, S.TO_DEPOT, 'trip ended', 'taxi, rent'),
    Transition(13, S.TO_DEPOT, S.TO_PICKUP, 'reassigned while returning', 'all'),
    Transition(14, S.TO_DEPOT, S.CHARGING, 'arrived at charging bay', 'all'),
    Transition(15, S.TO_CARGO_DEPOT, S.COUPLE_WAIT, 'cargo loaded', 'cargo'),
    Transition(16, S.TO_CARGO_DEPOT, S.CHARGING, 'cancelled before loading', 'cargo'),
    Transition(17, S.COUPLE_WAIT, S.TO_PICKUP, 'cart coupled', 'cargo'),
    Transition(18, S.STOPPED_WAIT, S.TO_CARGO_DEPOT, 'cargo delivered', 'cargo'),
    Transition(19, S.TO_CARGO_DEPOT, S.DECOUPLE_WAIT, 'arrived to decouple', 'cargo'),
    Transition(20, S.DECOUPLE_WAIT, S.TO_DEPOT, 'cart decoupled', 'cargo'),
    Transition(21, S.TO_DEST, S.RETURN_WAIT, 'rental time over', 'rent'),
    Transition(22, S.RETURN_WAIT, S.TO_DEPOT, 'alighting confirmed', 'rent'),
    Transition(23, S.STOPPED_WAIT, S.PARKING, 'park command', 'rent'),
    Transition(24, S.PARKING, S.PARK_WAIT, 'parked', 'rent'),
    Transition(25, S.PARK_WAIT, S.TO_DEPOT, 'returned while parked', 'rent'),
    Transition(26, S.PARK_WAIT, S.TO_DEST, 'destination entered', 'rent'),
)

# Proposals, not in the spec table yet (Interface v2 / State Architecture):
# a vehicle that rebooted with a passenger on board starts again in CHARGING
# (or IDLE) and, after the operator's restart approval, drives on to the
# destination. Decided by the control team lead on 2026-12-08.
PROPOSED: tuple[Transition, ...] = (
    Transition(27, S.CHARGING, S.TO_DEST, 'ride resumed after reboot', 'all'),
    Transition(28, S.IDLE, S.TO_DEST, 'ride resumed after reboot', 'all'),
)

_BY_PAIR = {(t.source, t.target): t for t in TRANSITIONS + PROPOSED}


class InvalidTransition(ValueError):
    pass


def find(source: S, target: S) -> Transition | None:
    """Return the transition from source to target, or None if not allowed."""
    return _BY_PAIR.get((source, target))


def check(source: S, target: S) -> Transition:
    transition = find(source, target)
    if transition is None:
        raise InvalidTransition(f'{source} -> {target} is not in the state table')
    return transition


def targets(source: S) -> frozenset[S]:
    return frozenset(t.target for t in TRANSITIONS + PROPOSED if t.source == source)
