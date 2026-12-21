"""A vehicle on a drive that does not move is flagged for the operator."""

from __future__ import annotations

from fms_world import Clock

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.simulator import GRAPH, SIM_PLACES
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.application.fms import Fms
from amo_main_control.application.snapshot import MemoryOperations, event_detail
from amo_main_control.domain.enums import VehicleState


def on_lane(car, lane: str, s: float) -> None:
    car.x_m, car.y_m, car.yaw_rad = GRAPH.lanes[lane].at(s)


def world():
    clock = Clock()
    link = MockVehicleLink(SIM_PLACES)
    fms = Fms(link, LaneRoutes(GRAPH, speed_mps=0.1), clock)
    link.attach(fms.reports, fms.links)
    for no in ('PINKY-01', 'PINKY-02'):
        fms.add_vehicle(no)
    a = link.connect('PINKY-01', 'S9', VehicleState.IDLE)
    b = link.connect('PINKY-02', 'S5', VehicleState.IDLE)
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = False
    link.publish_status()
    fms.rides.request_ride(1, 'k1', 'S2', 'S5')  # A drives to S2.
    link.pump()
    assert fms.store.vehicles[a.vehicle_id].state is VehicleState.TO_PICKUP
    return fms, link, clock, a, b


def wait(fms, link, clock, seconds: int) -> None:
    for _ in range(seconds):
        clock.advance(1.0)
        link.publish_status()
        fms.tick()
        link.pump()


def stuck_events(fms, kind: str = 'VEHICLE_STUCK'):
    return [e for e in fms.store.events if e.type == kind]


def test_a_driving_vehicle_that_stands_still_is_flagged_once() -> None:
    fms, link, clock, a, b = world()
    on_lane(a, 'x_n_e', 0.3)  # Standing inside the junction.
    on_lane(b, 'e_wb', 0.16)
    wait(fms, link, clock, 44)
    assert stuck_events(fms) == []
    wait(fms, link, clock, 3)
    va = fms.store.vehicles[a.vehicle_id]
    assert va.stuck_since is not None
    (event,) = stuck_events(fms)
    assert event.vehicle_id == a.vehicle_id
    assert event.details['lane'] == 'x_n_e' and event.details['near'] == 'PINKY-02'
    assert 'lane=x_n_e' in event_detail(fms.store, event)
    wait(fms, link, clock, 60)
    assert len(stuck_events(fms)) == 1  # Not repeated while it stands.
    row = next(v for v in MemoryOperations(fms.store)()['vehicles'] if v['id'] == va.id)
    assert row['stuckSince'] is not None


def test_moving_on_clears_the_flag() -> None:
    fms, link, clock, a, b = world()
    wait(fms, link, clock, 50)
    assert fms.store.vehicles[a.vehicle_id].stuck_since is not None
    on_lane(a, 'bottom_b', 0.5)
    wait(fms, link, clock, 2)
    assert fms.store.vehicles[a.vehicle_id].stuck_since is None
    assert len(stuck_events(fms, 'VEHICLE_UNSTUCK')) == 1


def test_a_vehicle_that_keeps_moving_is_never_flagged() -> None:
    fms, link, clock, a, b = world()
    for i in range(120):
        on_lane(a, 'bottom_b', 0.05 + 0.005 * i)  # 5 mm/s: slow, but moving.
        wait(fms, link, clock, 1)
    assert stuck_events(fms) == []


def test_a_vehicle_held_or_stopped_is_not_stuck() -> None:
    fms, link, clock, a, b = world()
    fms.operator.stop(a.vehicle_id, account_id=1)
    link.pump()
    wait(fms, link, clock, 90)
    assert stuck_events(fms) == []


def test_a_vehicle_waiting_for_a_passenger_is_not_stuck() -> None:
    fms, link, clock, a, b = world()
    link.arrive(a.vehicle_id)  # At the pickup: WAIT_BOARDING, not driving.
    link.pump()
    wait(fms, link, clock, 90)
    assert stuck_events(fms) == []
