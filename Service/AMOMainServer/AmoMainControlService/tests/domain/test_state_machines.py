import pytest

from amo_main_control.domain import request_state, vehicle_state
from amo_main_control.domain.enums import RequestStatus as R
from amo_main_control.domain.enums import VehicleState as S


def test_table_has_the_25_transitions_after_the_initial_state() -> None:
    numbers = [t.number for t in vehicle_state.TRANSITIONS]
    assert numbers == list(range(2, 27))
    assert len({(t.source, t.target) for t in vehicle_state.TRANSITIONS}) == 25
    assert vehicle_state.INITIAL_STATE is S.CHARGING


def test_proposed_transitions_are_kept_apart_from_the_spec_table() -> None:
    assert [t.number for t in vehicle_state.PROPOSED] == [27, 28]
    spec = {(t.source, t.target) for t in vehicle_state.TRANSITIONS}
    assert not spec & {(t.source, t.target) for t in vehicle_state.PROPOSED}
    assert vehicle_state.find(S.CHARGING, S.TO_DEST) is not None
    assert vehicle_state.find(S.IDLE, S.TO_DEST) is not None


def test_taxi_round_trip_is_allowed() -> None:
    path = [
        S.CHARGING,
        S.IDLE,
        S.TO_PICKUP,
        S.WAIT_BOARDING,
        S.TO_DEST,
        S.STOPPED_WAIT,
        S.TO_DEPOT,
        S.CHARGING,
    ]
    for source, target in zip(path, path[1:], strict=False):
        vehicle_state.check(source, target)


@pytest.mark.parametrize(
    ('source', 'target'),
    [
        (S.IDLE, S.CHARGING),  # Charging = waiting (12-04): no IDLE -> CHARGING.
        (S.IDLE, S.STOPPED_WAIT),
        (S.TO_DEST, S.WAIT_BOARDING),
    ],
)
def test_transitions_not_in_the_table_are_rejected(source: S, target: S) -> None:
    assert vehicle_state.find(source, target) is None
    with pytest.raises(vehicle_state.InvalidTransition):
        vehicle_state.check(source, target)


def test_request_cannot_be_cancelled_after_boarding() -> None:
    assert R.IN_PROGRESS not in request_state.CANCELLABLE
    with pytest.raises(request_state.InvalidRequestTransition):
        request_state.advance(R.IN_PROGRESS, R.CANCELLED)


def test_request_happy_path() -> None:
    status = R.RECEIVED
    for target in (R.ASSIGNED, R.IN_PROGRESS, R.COMPLETED):
        status = request_state.advance(status, target)
    assert status is R.COMPLETED
