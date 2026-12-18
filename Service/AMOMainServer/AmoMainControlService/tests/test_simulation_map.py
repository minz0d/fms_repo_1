"""Simulation on the G-3 map: lanes, signals and depot bays (simulated only)."""

from contextlib import ExitStack

from amo_main_control.adapters.mock.signals import MockSignalController
from amo_main_control.adapters.mock.simulator import (
    BAYS,
    GRAPH,
    HEADS,
    SIM_PLACES,
    STOP_GAP_M,
)
from amo_main_control.adapters.mock.trips import LaneRoutes, plan_trip, where
from amo_main_control.config import Settings
from amo_main_control.runtime import build


def simulation():
    stack = ExitStack()
    runtime = build(Settings(simulation=True, dev_password='pw'), stack)
    return runtime, stack


def test_heads_follow_the_controller_phases() -> None:
    signals = MockSignalController(HEADS)
    seen = set()
    for _ in range(60):
        signals.step(1.0)
        seen.add((signals.phase, tuple(signals.head_state(h) for h in HEADS)))
    for phase, states in seen:
        lights = dict(zip(HEADS, states, strict=True))
        assert (lights['TL-N'] == 'GREEN') == (phase == 'NORTH_GREEN')
        assert lights['TL-W'] == lights['TL-E']  # Same west-east phase.
        assert not (lights['TL-N'] != 'RED' and lights['TL-W'] != 'RED')


def test_cars_drive_on_lanes_and_wait_at_red() -> None:
    runtime, stack = simulation()
    with stack:
        sim = runtime.simulator
        waited = 0
        for _ in range(300):
            sim.step(0.5)
            for car_id, (_, trip) in sim._trips.items():
                x, y, _, lane = where(trip)
                if lane is not None:
                    assert GRAPH.locate((x, y), [lane])[2] < 0.01
                for at, head in trip.stops:
                    gap = at - trip.travelled
                    if abs(gap - STOP_GAP_M) < 1e-6:  # Held at the line.
                        car = sim.link.cars[car_id]
                        assert sim.signals.head_state(head) != 'GREEN' or car.halted
                        waited += 1
        assert waited > 0  # Some car met a red light in 150 s.
        snapshot = runtime.staff.operations()
        assert snapshot['signals'][0]['state']['phase'] == sim.signals.phase


def test_route_estimates_follow_the_lanes() -> None:
    routes = LaneRoutes(GRAPH, speed_mps=0.1)
    straight = 3.4  # S1 -> S4 drives round the loop, about 3.4 m.
    assert abs(routes.between('S1', 'S4') - straight / 0.1) < 1.0 / 0.1
    assert routes.between('S1', 'NOWHERE') is None
    trip = plan_trip(GRAPH, (*GRAPH.places['S4'][0], 0.0), 'S3')
    assert [head for _, head in trip.stops] == ['TL-W']


def test_each_car_starts_in_its_own_depot_bay() -> None:
    runtime, stack = simulation()
    with stack:
        cars = sorted(runtime.simulator.link.cars.values(), key=lambda c: c.vehicle_no)
        assert [(c.x_m, c.y_m) for c in cars] == [SIM_PLACES[b] for b in BAYS]
        assert len(set(BAYS)) == len(cars) == 4


def test_cars_keep_their_distance_on_the_road() -> None:
    """Mock cars follow at a gap instead of driving through each other."""
    import math

    runtime, stack = simulation()
    with stack:
        sim = runtime.simulator
        yard = [SIM_PLACES[k] for k in (*BAYS, 'DEPOT')]
        closest = math.inf
        for _ in range(600):
            sim.step(1.0)
            cars = list(sim.link.cars.values())
            for i, a in enumerate(cars):
                if min(math.dist((a.x_m, a.y_m), p) for p in yard) < 0.3:
                    continue  # The yard: cars may creep past each other there.
                for b in cars[i + 1 :]:
                    closest = min(closest, math.dist((a.x_m, a.y_m), (b.x_m, b.y_m)))
        assert closest > 0.1


def test_with_stands_idle_cars_wait_on_the_road_not_in_their_bays() -> None:
    """A car that reaches a stand stays there; only the depot leads to a bay."""
    import math

    stack = ExitStack()
    settings = Settings(
        simulation=True, dev_password='pw', use_stands=True, sim_ride_every_s=150.0
    )
    runtime = build(settings, stack)
    with stack:
        sim = runtime.simulator
        stands = {k: SIM_PLACES[k] for k in GRAPH.places_of('stand')}
        seen: set[str] = set()
        for _ in range(900):
            sim.step(1.0)
            for car in sim.link.cars.values():
                for key, point in stands.items():
                    idle = car.drive is None and car.speed_mps == 0.0
                    if idle and math.dist((car.x_m, car.y_m), point) < 0.02:
                        seen.add(key)
        assert seen  # Some car waited at a stand, standing on it.
