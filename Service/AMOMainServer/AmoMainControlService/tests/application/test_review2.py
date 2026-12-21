"""Second review (2026-12-08 11:46) reproduced with mock vehicles."""

import threading
import time

from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandType,
    RequestStatus,
    StopReason,
    VehicleState,
)


def ride(fms, link, user, key, pickup, dest):
    """One full ride; returns the vehicle id that served it."""
    request = fms.rides.request_ride(user, key, pickup, dest)
    vid = fms.store.open_dispatch_of_request(request.id).vehicle_id
    link.pump()
    link.arrive(vid)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, vid, CheckKind.BOARDING, CheckResult.CONFIRMED, f'{key}-b'
    )
    link.pump()
    link.arrive(vid)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, vid, CheckKind.ALIGHTING, CheckResult.CONFIRMED, f'{key}-a'
    )
    link.pump()
    assert request.status is RequestStatus.COMPLETED
    return vid


def test_reassigned_on_the_way_home_still_returns_after_the_second_ride(world):
    fms, link, _, car1, car2 = world
    link.cars.pop(car2.vehicle_id)  # Only car1 serves.
    fms.store.vehicles[car2.vehicle_id].dispatch_enabled = False
    assert ride(fms, link, 1, 'a', 'S1', 'S2') == car1.vehicle_id
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_DEPOT
    assert ride(fms, link, 2, 'b', 'S2', 'S4') == car1.vehicle_id  # Reassigned.
    assert link.cars[car1.vehicle_id].state is VehicleState.TO_DEPOT  # Goes home.
    third = fms.rides.request_ride(3, 'c', 'S4', 'S1')
    assert third.status is RequestStatus.ASSIGNED


def test_a_unanswered_command_releases_the_ride_and_approval_resends(world):
    fms, link, clock, car1, car2 = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.inbox.clear()  # The MOVE_TO is lost on the way.
    clock.advance(6)
    link.publish_status()
    fms.links.check_acks()
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car2.vehicle_id
    assert fms.store.vehicles[car1.vehicle_id].awaiting_restart
    assert any(e.type == 'NEEDS_OPERATOR' for e in fms.store.events)


def test_b_refusal_after_boarding_waits_for_the_operator_then_retries(world):
    fms, link, _, car1, _ = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    link.arrive(car1.vehicle_id)
    link.pump()
    link.cars[car1.vehicle_id].refuse.add(CommandType.MOVE_TO)
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'b'
    )
    link.pump()  # Refuses MOVE_TO DEST.
    assert fms.store.vehicles[car1.vehicle_id].awaiting_restart
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car1.vehicle_id
    link.cars[car1.vehicle_id].refuse.clear()
    fms.links.approve_restart(car1.vehicle_id)
    link.pump()
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.TO_DEST


def test_c_rebooted_idle_vehicle_is_resynced_at_registration(world):
    fms, link, _, car1, _ = world
    link.connect('PINKY-01', 'S3', state=VehicleState.CHARGING)  # Reboot.
    assert fms.store.vehicles[car1.vehicle_id].state is VehicleState.CHARGING


def test_c_lasting_disagreement_takes_the_vehicle_out_of_dispatch(world):
    fms, link, clock, car1, car2 = world
    link.cars[car1.vehicle_id].state = VehicleState.CHARGING  # Lost update.
    link.publish_status()
    clock.advance(6)
    link.publish_status()
    request = fms.rides.request_ride(1, 'k1', 'S3', 'S1')  # car1 is nearest.
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car2.vehicle_id


def test_d_emergency_stop_with_a_reused_event_key_after_reboot(world):
    fms, link, _, car1, _ = world
    link.emergency_stop(car1.vehicle_id, StopReason.OBSTACLE)
    fms.links.approve_restart(car1.vehicle_id)
    link.pump()  # RESUME -> RESUMED.
    car = link.connect('PINKY-01', 'S3')  # Reboot; key counter starts over.
    link._keys = iter(range(1, 100))
    link.emergency_stop(car.vehicle_id, StopReason.OBSTACLE)
    assert fms.store.vehicles[car1.vehicle_id].stopped


def test_e_commands_leave_in_commit_order(world):
    fms, link, _, car1, _ = world
    sent, ctx, calls = [], fms.ctx, []

    def slow_first_send(message) -> None:
        calls.append(message.command_id)
        if len(calls) == 1:
            time.sleep(0.05)  # The first send is slow; others must wait.
        sent.append(message.command_id)

    link.send = slow_first_send
    vehicle = fms.store.vehicles[car1.vehicle_id]

    def issue_and_flush():
        with ctx.store.transaction():
            ctx.issue(vehicle, 0, CommandType.RESUME)
        ctx.flush()

    threads = [threading.Thread(target=issue_and_flush) for _ in range(5)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert sent == sorted(sent) and len(sent) == 5


def test_f_vehicle_lost_right_after_dispatch_is_sent_home_after_approval(world):
    fms, link, clock, car1, car2 = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()  # car1 is on its way to S1.
    clock.advance(6)
    link.cars[car2.vehicle_id].drive = None
    saved = link.cars.pop(car1.vehicle_id)
    link.publish_status()
    clock.advance(6)
    fms.links.check_links()
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car2.vehicle_id
    link.cars[car1.vehicle_id] = saved  # Link back (same epoch).
    link.publish_status()
    fms.links.approve_restart(car1.vehicle_id)
    link.pump()
    assert saved.state is VehicleState.TO_DEPOT


def test_short_drop_keeps_a_vehicle_waiting_at_the_pickup(world):
    fms, link, clock, car1, _ = world
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    link.pump()
    link.arrive(car1.vehicle_id)
    link.pump()
    link.cars.pop(car1.vehicle_id)
    clock.advance(11)
    fms.links.check_links()
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car1.vehicle_id


def test_an_idle_vehicle_away_from_home_waits_after_approval(world):
    """Track test 2026-12-17: approval sent an IDLE car home (no IDLE -> TO_DEPOT
    in the spec), its report was refused and the next pickup was held."""
    fms, link, clock, car1, car2 = world
    vehicle = fms.store.vehicles[car1.vehicle_id]
    vehicle.needs_home = vehicle.awaiting_restart = True
    fms.links.approve_restart(car1.vehicle_id)
    link.pump()
    assert link.cars[car1.vehicle_id].state is VehicleState.IDLE
    assert not vehicle.needs_home and not vehicle.awaiting_restart
    link.cars[car2.vehicle_id].drive = None  # Only car1 can serve.
    fms.store.vehicles[car2.vehicle_id].awaiting_restart = True
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car1.vehicle_id
    link.pump()
    clock.advance(6)
    link.publish_status()
    link.arrive(car1.vehicle_id)
    link.pump()
    assert vehicle.state is VehicleState.WAIT_BOARDING
    assert not vehicle.awaiting_restart
