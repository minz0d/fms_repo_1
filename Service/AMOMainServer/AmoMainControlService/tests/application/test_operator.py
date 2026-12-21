"""Stage 5 operator commands: STOP, RESUME, restart approval, recall, dispatch."""

import pytest

from amo_main_control.application.operator_service import OperatorRefused
from amo_main_control.application.ride_service import NotFound
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandType,
    RequestStatus,
    StopReason,
    VehicleState,
)

OPS = 7  # Account id of the operator.


def drive_to_pickup(fms, link, car, key='k1'):
    request = fms.rides.request_ride(1, key, 'S1', 'S2')
    link.pump()
    return request


def audit(fms, action):
    return [
        e
        for e in fms.store.events
        if e.type in ('OPERATOR_COMMAND', 'RESTART_APPROVED')
        and e.details.get('action', 'RESTART_APPROVAL') == action
    ]


def test_stop_then_resume_continues_the_drive(world) -> None:
    fms, link, _, car1, _ = world
    drive_to_pickup(fms, link, car1)
    vehicle = fms.store.vehicles[car1.vehicle_id]
    fms.operator.stop(car1.vehicle_id, OPS)
    link.pump()
    assert vehicle.stopped and vehicle.stop_reason is StopReason.OPERATOR
    assert car1.halted
    assert audit(fms, 'STOP')[0].details == {'action': 'STOP', 'accountId': OPS}

    fms.operator.resume(car1.vehicle_id, OPS)
    link.pump()
    assert not vehicle.stopped and not car1.halted
    assert vehicle.state is VehicleState.TO_PICKUP


def test_resume_is_refused_when_nothing_is_stopped(world) -> None:
    fms, _, _, car1, _ = world
    with pytest.raises(OperatorRefused) as refused:
        fms.operator.resume(car1.vehicle_id, OPS)
    assert refused.value.code == 'NOT_STOPPED'
    assert audit(fms, 'RESUME') == []


def test_emergency_stop_needs_approval_not_resume(world) -> None:
    fms, link, _, car1, _ = world
    drive_to_pickup(fms, link, car1)
    link.emergency_stop(car1.vehicle_id, StopReason.OBSTACLE)
    with pytest.raises(OperatorRefused) as refused:
        fms.operator.resume(car1.vehicle_id, OPS)
    assert refused.value.code == 'RESTART_APPROVAL_REQUIRED'

    fms.operator.approve_restart(car1.vehicle_id, OPS)  # Sends RESUME itself.
    link.pump()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert not vehicle.awaiting_restart and not vehicle.stopped
    assert audit(fms, 'RESTART_APPROVAL')[0].details == {'accountId': OPS}


def test_approval_is_refused_while_the_vehicle_is_away(world) -> None:
    fms, link, clock, car1, car2 = world
    link.cars.pop(car1.vehicle_id)  # PINKY-01 goes silent.
    clock.advance(11)
    link.publish_status()
    fms.tick()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.awaiting_restart and not vehicle.connected
    with pytest.raises(OperatorRefused) as refused:
        fms.operator.approve_restart(car1.vehicle_id, OPS)
    assert refused.value.code == 'VEHICLE_NOT_CONNECTED'
    assert vehicle.awaiting_restart  # Still waits for a fresh approval.
    with pytest.raises(OperatorRefused):
        fms.operator.approve_restart(car2.vehicle_id, OPS)  # Nothing to approve.
    with pytest.raises(OperatorRefused):
        fms.operator.stop(car1.vehicle_id, OPS)


def test_recall_returns_an_unboarded_ride_to_the_queue(world) -> None:
    fms, link, _, car1, car2 = world
    request = drive_to_pickup(fms, link, car1)
    fms.operator.recall(car1.vehicle_id, OPS)
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert not vehicle.dispatch_enabled
    assert link.sent[-2].type is CommandType.MOVE_TO
    home = [c for c in link.sent if c.vehicle_id == car1.vehicle_id][-1]
    assert (home.type, home.target_kind) == (CommandType.MOVE_TO, 'DEPOT')
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == car2.vehicle_id
    link.pump()
    assert vehicle.state is VehicleState.TO_DEPOT


def test_recall_is_refused_with_a_passenger_on_board(world) -> None:
    fms, link, _, car1, _ = world
    request = drive_to_pickup(fms, link, car1)
    link.arrive(car1.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b'
    )
    with pytest.raises(OperatorRefused) as refused:
        fms.operator.recall(car1.vehicle_id, OPS)
    assert refused.value.code == 'PASSENGER_ON_BOARD'
    assert fms.store.vehicles[car1.vehicle_id].dispatch_enabled
    assert request.status is RequestStatus.IN_PROGRESS


def test_dispatch_off_and_on(world) -> None:
    fms, link, _, car1, car2 = world
    fms.operator.set_dispatch(car1.vehicle_id, False, OPS)
    fms.operator.set_dispatch(car2.vehicle_id, False, OPS)
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert request.status is RequestStatus.WAITING_DISPATCH
    fms.operator.set_dispatch(car1.vehicle_id, True, OPS)  # Serves the waiting ride.
    assert request.status is RequestStatus.ASSIGNED
    assert [e.details['action'] for e in fms.store.events if e.type == (
        'OPERATOR_COMMAND'
    )] == ['DISPATCH_OFF', 'DISPATCH_OFF', 'DISPATCH_ON']  # fmt: skip


def test_unknown_vehicle_is_not_found(world) -> None:
    fms, *_ = world
    for command in (fms.operator.stop, fms.operator.recall):
        with pytest.raises(NotFound):
            command(999_999, OPS)
