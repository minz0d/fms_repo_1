"""Ride request state machine (service_requests.status).

Source: FMS 동작 명세, "호출 상태 머신 (RequestStatus)".
"""

from __future__ import annotations

from amo_main_control.domain.enums import RequestStatus as R

ALLOWED: frozenset[tuple[R, R]] = frozenset(
    {
        (R.RECEIVED, R.ON_HOLD),
        (R.ON_HOLD, R.RECEIVED),
        (R.RECEIVED, R.ASSIGNED),
        (R.RECEIVED, R.WAITING_DISPATCH),
        (R.WAITING_DISPATCH, R.ASSIGNED),
        # Proposal (not in the spec table yet): the vehicle refused or failed the
        # drive to the pickup, or was lost, before boarding -> back to the queue.
        (R.ASSIGNED, R.WAITING_DISPATCH),
        (R.ASSIGNED, R.IN_PROGRESS),
        (R.IN_PROGRESS, R.COMPLETED),
        (R.IN_PROGRESS, R.ASSIGNED),  # Reassigned after a recall; open question.
        (R.RECEIVED, R.CANCELLED),
        (R.ON_HOLD, R.CANCELLED),
        (R.WAITING_DISPATCH, R.CANCELLED),
        (R.ASSIGNED, R.CANCELLED),
    }
)

# A user may cancel only before boarding is confirmed (409 BOARDED after).
CANCELLABLE: frozenset[R] = frozenset(
    {R.RECEIVED, R.ON_HOLD, R.WAITING_DISPATCH, R.ASSIGNED}
)

OPEN: frozenset[R] = frozenset(
    {R.RECEIVED, R.ON_HOLD, R.WAITING_DISPATCH, R.ASSIGNED, R.IN_PROGRESS}
)


class InvalidRequestTransition(ValueError):
    pass


def advance(current: R, target: R) -> R:
    if (current, target) not in ALLOWED:
        raise InvalidRequestTransition(f'request {current} -> {target} not allowed')
    return target
