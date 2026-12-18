"""End-to-end taxi ride with mock vehicles (no DB, no ROS, no motion)."""

import pytest

from amo_main_control.application.messages import VehicleEventReport
from amo_main_control.application.perception_service import CheckRejected
from amo_main_control.application.ride_service import (
    AlreadyBoarded,
    IdempotencyConflict,
)
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandStatus,
    CommandType,
    DispatchStatus,
    RequestStatus,
    ResultCode,
    VehicleEventType,
    VehicleState,
    WaitReason,
)


def test_full_taxi_ride(world) -> None:
    fms, link, _, car1, car2 = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == car1.vehicle_id  # nearer
    assert request.status is RequestStatus.ASSIGNED
    assert link.sent[-1].type is CommandType.MOVE_TO

    link.pump()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.state is VehicleState.TO_PICKUP

    link.arrive(car1.vehicle_id)  # ARRIVED -> FMS sends ENTER_WAIT
    link.pump()
    assert vehicle.state is VehicleState.WAIT_BOARDING

    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'r1'
    )
    assert request.status is RequestStatus.IN_PROGRESS
    link.pump()
    assert vehicle.state is VehicleState.TO_DEST

    link.arrive(car1.vehicle_id)
    link.pump()
    assert vehicle.state is VehicleState.STOPPED_WAIT

    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.ALIGHTING, CheckResult.CONFIRMED, 'r2'
    )
    assert request.status is RequestStatus.COMPLETED
    assert dispatch.status is DispatchStatus.COMPLETED
    link.pump()
    assert vehicle.state is VehicleState.TO_DEPOT

    codes = [e.result_code for e in fms.store.events if e.producer == 'VEHICLE']
    assert set(codes) == {ResultCode.APPLIED}
    assert all(
        c.status is CommandStatus.COMPLETED
        for c in fms.store.commands.values()
        if c.type is CommandType.ENTER_WAIT
    )


def test_same_key_returns_the_first_request_and_different_body_conflicts(
    world,
) -> None:
    fms, *_ = world
    first = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert fms.rides.request_ride(1, 'k1', 'S1', 'S2') is first
    with pytest.raises(IdempotencyConflict):
        fms.rides.request_ride(1, 'k1', 'S1', 'S4')


def test_third_request_waits_then_gets_the_freed_vehicle(world) -> None:
    fms, link, *_ = world
    fms.rides.request_ride(1, 'a', 'S1', 'S2')
    fms.rides.request_ride(2, 'b', 'S3', 'S4')
    third = fms.rides.request_ride(3, 'c', 'S2', 'S1')
    assert third.status is RequestStatus.WAITING_DISPATCH
    assert third.wait_reason is WaitReason.NO_AVAILABLE_VEHICLE

    first = next(r for r in fms.store.requests.values() if r.idempotency_key == 'a')
    link.pump()
    fms.rides.cancel(first.id, 1)  # Before boarding: allowed, vehicle returns.
    link.pump()  # Vehicle reports TO_DEPOT -> dispatch runs again.
    assert third.status is RequestStatus.ASSIGNED  # Returning vehicle reassigned.


def test_cancel_after_boarding_is_refused(world) -> None:
    fms, link, _, car1, _ = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    link.arrive(car1.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'r3'
    )
    with pytest.raises(AlreadyBoarded):
        fms.rides.cancel(request.id, 1)


def test_boarding_before_arrival_is_rejected(world) -> None:
    fms, link, _, car1, _ = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    with pytest.raises(CheckRejected):
        fms.perception.on_passenger_check(
            request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'r4'
        )


def test_reconnect_expires_old_commands_and_waits_for_restart_approval(world) -> None:
    fms, link, _, car1, car2 = world
    fms.rides.request_ride(1, 'k1', 'S1', 'S2')  # Goes to car1, not yet pumped.
    old = [c for c in fms.store.commands.values() if c.vehicle_id == car1.vehicle_id]
    car1 = link.connect('PINKY-01', 'S3')  # Reconnect: new epoch.
    assert all(c.status is CommandStatus.EXPIRED for c in old)
    link.pump()  # The old MOVE_TO is not executed by the new epoch.
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.IDLE
    assert fms.store.vehicles[car1.vehicle_id].awaiting_restart

    # A late report from the old epoch is refused but kept as an event.
    code = fms.reports.on_event(
        VehicleEventReport(
            event_key='late-1',
            vehicle_id=car1.vehicle_id,
            dispatch_id=0,
            command_id=0,
            epoch=old[0].epoch,
            seq=999,
            type=VehicleEventType.ARRIVED,
        )
    )
    assert code is ResultCode.STALE_EPOCH
    assert fms.store.events[-1].result_code is ResultCode.STALE_EPOCH
    fms.links.approve_restart(car1.vehicle_id)
    assert not fms.store.vehicles[car1.vehicle_id].awaiting_restart


def test_silent_vehicle_is_marked_link_lost(world) -> None:
    fms, link, clock, car1, _ = world
    clock.advance(5)
    assert fms.links.check_links() == []  # A short Wi-Fi drop changes nothing.
    clock.advance(6)
    lost = fms.links.check_links()
    assert car1.vehicle_id in lost
    assert not fms.store.vehicles[car1.vehicle_id].connected
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert request.status is RequestStatus.WAITING_DISPATCH  # No connected vehicle.


def _ride_to_the_destination(fms, link, car, request) -> None:
    link.pump()
    link.arrive(car.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b'
    )
    link.pump()
    link.arrive(car.vehicle_id)
    link.pump()
    assert fms.store.vehicles[car.vehicle_id].state is VehicleState.STOPPED_WAIT


def test_next_ride_waits_for_the_vehicle_about_to_finish_nearby(world) -> None:
    """Lookahead: a vehicle dropping off at S2 beats a far free one for S2."""
    fms, link, _, car1, car2 = world
    first = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    _ride_to_the_destination(fms, link, car1, first)
    car2.x_m, car2.y_m = -1.0, 0.0  # The free vehicle is 30 s away.
    link.publish_status()

    second = fms.rides.request_ride(2, 'k2', 'S2', 'S1')
    assert second.status is RequestStatus.WAITING_DISPATCH
    assert fms.store.open_dispatch_of_vehicle(car2.vehicle_id) is None
    reserved = [e for e in fms.store.events if e.type == 'DISPATCH_RESERVED']
    assert [(e.request_id, e.vehicle_id) for e in reserved] == [
        (second.id, car1.vehicle_id)
    ]
    assert reserved[0].details['pickup_eta_s'] == pytest.approx(15.0)  # Dwell.

    fms.perception.on_passenger_check(
        first.id, car1.vehicle_id, CheckKind.ALIGHTING, CheckResult.CONFIRMED, 'a'
    )
    link.pump()  # TO_DEPOT: free, and the nearest to S2.
    assert second.status is RequestStatus.ASSIGNED
    assert fms.store.open_dispatch_of_request(second.id).vehicle_id == car1.vehicle_id


def test_next_ride_goes_to_a_free_vehicle_that_is_about_as_fast(world) -> None:
    fms, link, _, car1, car2 = world
    first = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    _ride_to_the_destination(fms, link, car1, first)  # car2 waits at S4, 7 s away.
    second = fms.rides.request_ride(2, 'k2', 'S2', 'S1')
    assert second.status is RequestStatus.ASSIGNED
    assert fms.store.open_dispatch_of_request(second.id).vehicle_id == car2.vehicle_id
    assert not [e for e in fms.store.events if e.type == 'DISPATCH_RESERVED']
