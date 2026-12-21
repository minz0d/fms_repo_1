"""The reservation rule at junctions and merges, through the whole FMS."""

from __future__ import annotations

from fms_world import Clock

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.simulator import GRAPH, SIM_PLACES
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.application.context import FmsSettings
from amo_main_control.application.fms import Fms
from amo_main_control.application.snapshot import event_detail
from amo_main_control.domain.enums import CommandType, StopReason, VehicleState


def on_lane(car, lane: str, s: float) -> None:
    car.x_m, car.y_m, car.yaw_rad = GRAPH.lanes[lane].at(s)


def world(rule: str = 'reservation'):
    clock = Clock()
    link = MockVehicleLink(SIM_PLACES)
    settings = FmsSettings(junction_rule=rule)
    fms = Fms(link, LaneRoutes(GRAPH, speed_mps=0.1), clock, settings)
    link.attach(fms.reports, fms.links)
    for no in ('PINKY-01', 'PINKY-02'):
        fms.add_vehicle(no)
    a = link.connect('PINKY-01', 'S6', VehicleState.IDLE)  # On n_sb.
    b = link.connect('PINKY-02', 'S8', VehicleState.IDLE)
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = False
    link.publish_status()
    return fms, link, a, b


def commands(fms, kind):
    return [c for c in fms.store.commands.values() if c.type is kind]


def to_s1_with_b_boarding_there(fms, link, a, b) -> None:
    """A drives S6 -> S1 through the junction; B then stands at S1, boarding."""
    fms.rides.request_ride(1, 'k1', 'S1', 'S5')
    link.pump()
    drive = commands(fms, CommandType.MOVE_TO)[-1]
    assert drive.params['route_lanes'].split() == ['n_sb', 'x_n_w', 'w_wb_b']
    on_lane(b, *GRAPH.access('S1'))  # 11 cm past the junction's exit.
    b.state = VehicleState.WAIT_BOARDING
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].state = VehicleState.WAIT_BOARDING
    link.publish_status()  # Main Control knows where B stands.
    on_lane(a, 'n_sb', 0.30)  # At the stop line.
    link.publish_status()
    link.pump()


def test_no_room_past_the_junction_holds_the_vehicle_at_the_line() -> None:
    fms, link, a, b = world()
    to_s1_with_b_boarding_there(fms, link, a, b)
    va = fms.store.vehicles[a.vehicle_id]
    assert va.stopped and va.stop_reason is StopReason.INTERSECTION_WAIT
    assert fms.intersections.states['junction'].holder is None  # Junction free.
    hold = [e for e in fms.store.events if e.type == 'INTERSECTION_HOLD'][-1]
    assert hold.details['why'] == 'EXIT'
    assert 'why=EXIT' in event_detail(fms.store, hold)
    # B drives off: there is room, A is released.
    on_lane(b, 'left_in_d', 0.3)
    b.speed_mps = 0.08
    link.publish_status()
    link.pump()
    assert len(commands(fms, CommandType.RESUME)) == 1
    assert not va.stopped
    assert fms.intersections.states['junction'].holder == a.vehicle_id


def test_the_occupancy_rule_lets_it_in_to_stop_inside_the_junction() -> None:
    """The default rule, for contrast: nothing is held for the blocked exit."""
    fms, link, a, b = world('occupancy')
    to_s1_with_b_boarding_there(fms, link, a, b)
    assert commands(fms, CommandType.STOP) == []
    assert fms.intersections.states['junction'].holder == a.vehicle_id


def test_a_vehicle_stopping_at_a_kerb_on_the_entry_lane_is_not_an_approach() -> None:
    fms, link, a, b = world()
    on_lane(a, 'bottom_b', 0.1)
    link.publish_status()
    fms.rides.request_ride(1, 'k1', 'S4', 'S5')  # S4 is on e_eb, a merge entry.
    link.pump()
    on_lane(a, 'e_eb', 0.2)  # Arriving at S4, 25 cm before the yield line.
    on_lane(b, 'right_in_c', 0.1)  # Loop traffic in the merge.
    b.speed_mps = 0.08
    link.publish_status()
    link.pump()
    assert commands(fms, CommandType.STOP) == []


def test_rule_comes_from_the_environment(monkeypatch) -> None:
    import pytest

    from amo_main_control.config import Settings

    assert Settings.from_env().junction_rule == 'occupancy'
    monkeypatch.setenv('AMO_TRAFFIC', 'reservation')
    assert Settings.from_env().junction_rule == 'reservation'
    monkeypatch.setenv('AMO_TRAFFIC', 'fastest')
    with pytest.raises(ValueError):
        Settings.from_env()
