"""Idle vehicles wait at stands instead of the depot when the flag is on."""

from __future__ import annotations

import pytest
from fms_world import Clock

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.simulator import GRAPH, SIM_PLACES
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.application.context import FmsSettings
from amo_main_control.application.fms import Fms
from amo_main_control.application.ride_service import InvalidRide
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandType,
    VehicleState,
)

STANDS = ('W1', 'W2', 'W3', 'W4')


def world(use_stands: bool = True, cars=(('PINKY-01', 'S9'), ('PINKY-02', 'S5'))):
    clock = Clock()
    link = MockVehicleLink(SIM_PLACES)
    settings = FmsSettings(use_stands=use_stands)
    fms = Fms(link, LaneRoutes(GRAPH, speed_mps=0.1), clock, settings)
    link.attach(fms.reports, fms.links)
    connected = []
    for no, place in cars:
        fms.add_vehicle(no)
        car = link.connect(no, place, VehicleState.IDLE)
        car.battery_v = 8.2
        connected.append(car)
    link.publish_status()
    return fms, link, connected


def finish_ride(fms, link, car, pickup: str, dest: str, key: str) -> None:
    """Drive one ride to its end; the vehicle is then sent home."""
    request = fms.rides.request_ride(1, key, pickup, dest)
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == car.vehicle_id
    link.pump()
    link.arrive(car.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id, car.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, f'{key}b'
    )
    link.pump()
    link.arrive(car.vehicle_id)
    link.pump()
    fms.perception.on_passenger_check(
        request.id,
        car.vehicle_id,
        CheckKind.ALIGHTING,
        CheckResult.CONFIRMED,
        f'{key}a',
    )
    link.pump()
    link.publish_status()


def home_drive(fms, car):
    drive = [
        c
        for c in fms.store.commands.values()
        if c.vehicle_id == car.vehicle_id and c.type is CommandType.MOVE_TO
    ][-1]
    assert drive.params['target_kind'] == 'DEPOT'
    return drive.params['target_place_key']


def only(fms, car) -> None:
    """Take every other vehicle out of dispatch, so `car` gets the ride."""
    with fms.store.transaction() as store:
        for vehicle in store.vehicles.values():
            vehicle.dispatch_enabled = vehicle.id == car.vehicle_id


def test_without_the_flag_a_finished_vehicle_goes_to_the_depot() -> None:
    fms, link, (a, b) = world(use_stands=False)
    only(fms, a)
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    assert home_drive(fms, a) == 'DEPOT'


def test_a_finished_vehicle_is_sent_to_a_stand_as_a_drive_home() -> None:
    fms, link, (a, b) = world()
    only(fms, a)
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    vehicle = fms.store.vehicles[a.vehicle_id]
    assert home_drive(fms, a) in STANDS
    assert vehicle.state is VehicleState.TO_DEPOT  # Still open to a new ride.
    assert a.route[-1][0] == GRAPH.access(home_drive(fms, a))[0]


def test_two_vehicles_never_share_a_stand() -> None:
    fms, link, (a, b) = world()
    only(fms, a)
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    first = home_drive(fms, a)
    only(fms, b)
    finish_ride(fms, link, b, 'S8', 'S2', 'k2')  # The same drop-off point.
    second = home_drive(fms, b)
    assert second in STANDS and second != first
    assert fms.stands.taken(fms.store.vehicles[b.vehicle_id]) == {a.vehicle_id: first}


def test_a_stand_stays_taken_while_its_vehicle_waits_there() -> None:
    fms, link, (a, b) = world()
    only(fms, a)
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    first = home_drive(fms, a)
    link.arrive(a.vehicle_id)
    link.dock(a.vehicle_id)
    link.finish_charging(a.vehicle_id)
    link.publish_status()
    assert fms.store.vehicles[a.vehicle_id].state is VehicleState.IDLE
    assert fms.stands.home_for(fms.store.vehicles[b.vehicle_id]) != first


def test_a_vehicle_called_away_frees_its_stand() -> None:
    fms, link, (a, b) = world()
    only(fms, a)
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    first = home_drive(fms, a)
    fms.rides.request_ride(1, 'k2', 'S5', 'S8')  # Reassigned while returning.
    link.pump()
    assert fms.store.vehicles[a.vehicle_id].state is VehicleState.TO_PICKUP
    assert first not in fms.stands.taken(fms.store.vehicles[b.vehicle_id]).values()


def test_a_vehicle_standing_on_a_stand_holds_it_without_any_command() -> None:
    fms, link, (a, b) = world()
    b.x_m, b.y_m = SIM_PLACES['W3']  # Parked there before Main Control started.
    link.publish_status()
    assert fms.stands.taken(fms.store.vehicles[a.vehicle_id]) == {b.vehicle_id: 'W3'}


def test_low_battery_goes_to_the_depot() -> None:
    fms, link, (a, b) = world()
    only(fms, a)
    a.battery_v = 7.3
    for _ in range(20):
        link.publish_status()
    assert fms.store.vehicles[a.vehicle_id].battery.percent < 70.0
    finish_ride(fms, link, a, 'S8', 'S2', 'k1')
    assert home_drive(fms, a) == 'DEPOT'


def test_with_every_stand_taken_the_depot_is_home() -> None:
    cars = tuple((f'PINKY-0{i}', place) for i, place in enumerate(STANDS, start=1))
    fms, link, parked = world(cars=(*cars, ('PINKY-05', 'S9')))
    assert fms.stands.home_for(fms.store.vehicles[parked[-1].vehicle_id]) == 'DEPOT'


def test_stands_spread_the_fleet_for_coverage() -> None:
    """Four vehicles finishing at one stop end up on four different stands."""
    names = tuple((f'PINKY-0{i}', 'S9') for i in range(1, 5))
    fms, link, cars = world(cars=names)
    homes = []
    for i, car in enumerate(cars):
        only(fms, car)
        finish_ride(fms, link, car, 'S8', 'S2', f'k{i}')
        homes.append(home_drive(fms, car))
    assert sorted(homes) == list(STANDS)


def test_a_stand_is_not_a_ride_stop() -> None:
    fms, link, (a, b) = world(use_stands=False)
    with pytest.raises(InvalidRide):
        fms.rides.request_ride(1, 'k1', 'W1', 'S2')
    with pytest.raises(InvalidRide):
        fms.rides.request_ride(1, 'k2', 'S2', 'W1')


def test_flag_comes_from_the_environment(monkeypatch) -> None:
    from amo_main_control.config import Settings

    assert Settings.from_env().use_stands is False
    monkeypatch.setenv('AMO_STANDS', '1')
    assert Settings.from_env().use_stands is True
