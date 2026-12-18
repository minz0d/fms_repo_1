"""Review findings 1-9 (2026-12-08) reproduced with mock vehicles."""

import pytest

from amo_main_control.application.ride_service import InvalidRide
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandStatus,
    CommandType,
    DispatchStatus,
    RequestStatus,
    StopReason,
    VehicleState,
)


def drive_to_pickup(fms, link, car, key='k1'):
    request = fms.rides.request_ride(1, key, 'S1', 'S2')
    link.pump()
    link.arrive(car.vehicle_id)
    link.pump()
    return request


def moves_sent(link, vehicle_id, kind):
    return [
        c
        for c in link.sent
        if c.vehicle_id == vehicle_id
        and c.type is CommandType.MOVE_TO
        and c.target_kind == kind
    ]


def test_1_boarding_while_stopped_waits_for_resume(world) -> None:
    fms, link, _, car1, _ = world
    request = drive_to_pickup(fms, link, car1)
    link.emergency_stop(car1.vehicle_id, StopReason.OBSTACLE)
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b1'
    )
    assert request.status is RequestStatus.IN_PROGRESS
    assert moves_sent(link, car1.vehicle_id, 'DEST') == []  # Not while stopped.

    fms.links.approve_restart(car1.vehicle_id)  # Sends RESUME first.
    assert moves_sent(link, car1.vehicle_id, 'DEST') == []
    link.pump()  # Vehicle reports RESUMED -> now it may leave.
    assert len(moves_sent(link, car1.vehicle_id, 'DEST')) == 1


def test_1_reconnected_vehicle_gets_no_drive_before_approval(world) -> None:
    fms, link, _, car1, _ = world
    request = drive_to_pickup(fms, link, car1)
    car1 = link.connect('PINKY-01', 'S1')  # Reconnect, still WAIT_BOARDING.
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b1'
    )
    assert moves_sent(link, car1.vehicle_id, 'DEST') == []
    fms.links.approve_restart(car1.vehicle_id)
    assert len(moves_sent(link, car1.vehicle_id, 'DEST')) == 1  # 4: re-sent.


def test_2_emergency_stop_without_reason_from_old_dispatch_is_applied(world) -> None:
    fms, link, _, car1, _ = world
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    link.cars[car1.vehicle_id].drive = None  # Report carries dispatch 0.
    link.emergency_stop(car1.vehicle_id)  # Empty reason.
    assert vehicle.stopped and vehicle.awaiting_restart
    other = fms.rides.request_ride(2, 'k2', 'S3', 'S4')
    dispatch = fms.store.open_dispatch_of_request(other.id)
    assert dispatch.vehicle_id != car1.vehicle_id  # Stopped car not dispatched.


def test_3_cancel_right_after_dispatch_sends_the_vehicle_home(world) -> None:
    fms, link, _, car1, car2 = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    fms.rides.cancel(request.id, 1)  # Vehicle has not started yet.
    link.pump()
    assert link.cars[car1.vehicle_id].state is VehicleState.TO_DEPOT
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_DEPOT
    # The next customer is served normally by a consistent vehicle.
    nxt = fms.rides.request_ride(2, 'k2', 'S1', 'S2')
    car = fms.store.open_dispatch_of_request(nxt.id).vehicle_id
    link.pump()
    link.arrive(car)
    link.pump()
    fms.perception.on_passenger_check(
        nxt.id, car, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b2'
    )
    assert nxt.status is RequestStatus.IN_PROGRESS


def test_4_refused_pickup_goes_to_the_other_vehicle(world) -> None:
    fms, link, _, car1, car2 = world
    link.cars[car1.vehicle_id].refuse.add(CommandType.MOVE_TO)
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    first = fms.store.open_dispatch_of_request(request.id)
    assert first.vehicle_id == car1.vehicle_id
    link.pump()
    assert first.status is DispatchStatus.CANCELLED
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car2.vehicle_id


def test_4_lost_link_before_boarding_reassigns(world) -> None:
    fms, link, clock, car1, car2 = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    clock.advance(6)
    link.cars.pop(car1.vehicle_id)  # car1 goes silent.
    link.publish_status()  # car2 still reports.
    clock.advance(6)
    assert fms.links.check_links() == [car1.vehicle_id]
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car2.vehicle_id


def test_5_status_with_newer_seq_does_not_drop_a_state_change(world) -> None:
    fms, link, _, car1, _ = world
    for _ in range(20):
        link.publish_status()  # Status counter runs far ahead.
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_PICKUP


def test_6_unsent_command_is_failed_and_the_ride_reassigned(world) -> None:
    fms, link, _, car1, car2 = world
    link.fail_sends = True
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    failed = [c for c in fms.store.commands.values() if c.outcome == 'SEND_FAILED']
    assert failed and all(c.status is CommandStatus.FAILED for c in failed)
    assert request.status is RequestStatus.WAITING_DISPATCH  # Not stuck ASSIGNED.
    link.fail_sends = False
    fms.links.approve_restart(car2.vehicle_id)  # Any later trigger retries.
    assert request.status is RequestStatus.ASSIGNED


def test_7_waiting_ride_is_dispatched_when_a_link_comes_back(world) -> None:
    fms, link, clock, car1, car2 = world
    clock.advance(11)
    fms.links.check_links()  # Both lost.
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert request.status is RequestStatus.WAITING_DISPATCH
    link.publish_status()  # Links come back, but a lost link needs approval.
    assert request.status is RequestStatus.WAITING_DISPATCH
    fms.links.approve_restart(car1.vehicle_id)
    assert request.status is RequestStatus.ASSIGNED


def test_8_unknown_place_is_refused(world) -> None:
    fms, *_ = world
    with pytest.raises(InvalidRide):
        fms.rides.request_ride(1, 'k1', 'S1', 'NOWHERE')


def test_9_mismatch_then_confirmed_are_both_recorded(world) -> None:
    fms, link, _, car1, _ = world
    request = drive_to_pickup(fms, link, car1)
    for result, key in ((CheckResult.MISMATCH, 'r1'), (CheckResult.CONFIRMED, 'r2')):
        fms.perception.on_passenger_check(
            request.id, car1.vehicle_id, CheckKind.BOARDING, result, key
        )
    checks = [e for e in fms.store.events if e.type == 'PASSENGER_BOARDING']
    assert [e.details['result'] for e in checks] == ['MISMATCH', 'CONFIRMED']
    assert request.status is RequestStatus.IN_PROGRESS


def test_state_disagreement_is_warned_not_overwritten(world) -> None:
    fms, link, clock, car1, _ = world
    link.cars[car1.vehicle_id].state = VehicleState.TO_DEST  # Lost STATE_CHANGED.
    link.publish_status()
    clock.advance(6)
    link.publish_status()
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.IDLE
    assert any(e.type == 'STATE_MISMATCH' for e in fms.store.events)
