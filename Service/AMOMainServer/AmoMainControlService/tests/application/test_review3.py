"""Review 3 items 1-2: a vehicle must not stay stuck after restart approval."""

from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandType,
    DispatchStatus,
    RequestStatus,
    VehicleState,
)


def to_pickup(fms, link, car):
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    return request


def aboard(fms, link, car):
    request = to_pickup(fms, link, car)
    link.arrive(car.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b'
    )
    link.pump()
    return request


def test_1_approval_adopts_the_vehicles_own_state(world) -> None:
    fms, link, clock, car1, _ = world
    car1.state = VehicleState.CHARGING  # The vehicle disagrees, silently.
    for _ in range(6):
        clock.advance(1)
        link.publish_status()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.awaiting_restart and vehicle.state is VehicleState.IDLE

    fms.links.approve_restart(car1.vehicle_id)
    assert vehicle.state is VehicleState.CHARGING
    adopted = [e for e in fms.store.events if e.type == 'STATE_ADOPTED']
    assert adopted[0].details == {'fms': 'IDLE', 'vehicle': 'CHARGING'}
    for _ in range(10):  # Before the fix it was held again after 5 s.
        clock.advance(1)
        link.publish_status()
    assert not vehicle.awaiting_restart


def test_1_one_lagging_sample_does_not_overwrite_the_state(world) -> None:
    fms, link, clock, car1, _ = world
    link.emergency_stop(car1.vehicle_id)
    car1.state = VehicleState.CHARGING
    link.publish_status()  # One sample only: no mismatch seen for 5 s.
    fms.links.approve_restart(car1.vehicle_id)
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.IDLE


def test_2_unboarded_ride_leaves_a_rebooted_vehicle(world) -> None:
    fms, link, _, car1, car2 = world
    request = to_pickup(fms, link, car1)
    link.arrive(car1.vehicle_id)
    link.pump()  # Waiting at the pickup: kept even when the link drops.
    car1 = link.connect('PINKY-01', 'S1', VehicleState.CHARGING)  # Rebooted.
    fms.links.approve_restart(car1.vehicle_id)
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == car2.vehicle_id
    assert request.status is RequestStatus.ASSIGNED
    old = [d for d in fms.store.dispatches.values() if d.vehicle_id == car1.vehicle_id]
    assert old[0].status is DispatchStatus.CANCELLED


def test_2_rebooted_vehicle_with_a_passenger_drives_on(world) -> None:
    fms, link, _, car1, _ = world
    request = aboard(fms, link, car1)
    car1 = link.connect('PINKY-01', 'S1', VehicleState.CHARGING)  # Rebooted.
    assert link.pump() == 0  # Nothing moves before the approval.
    fms.links.approve_restart(car1.vehicle_id)
    drive = link.sent[-1]
    assert (drive.type, drive.target_kind) == (CommandType.MOVE_TO, 'DEST')
    link.pump()
    vehicle = fms.store.vehicles[car1.vehicle_id]
    assert vehicle.state is VehicleState.TO_DEST  # Proposed transition 27.

    link.arrive(car1.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.ALIGHTING, CheckResult.CONFIRMED, 'a'
    )
    assert request.status is RequestStatus.COMPLETED


def test_2_passenger_ride_also_continues_from_idle(world) -> None:
    fms, link, _, car1, _ = world
    aboard(fms, link, car1)
    car1 = link.connect('PINKY-01', 'S1', VehicleState.IDLE)
    fms.links.approve_restart(car1.vehicle_id)
    link.pump()
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_DEST
