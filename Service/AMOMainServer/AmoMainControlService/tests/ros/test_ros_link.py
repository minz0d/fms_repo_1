"""Stage 6: Main Control and fake Pinkies over IF-04/05, one bus per ROS domain.

MemoryBus runs the same link code as rclpy without ROS, and lets the tests lose,
reorder and replay messages. No motion; simulated results only.
"""

from dataclasses import replace

import pytest
from fms_world import PLACES, Clock

from amo_main_control.adapters.mock.routes import StraightLineRoutes
from amo_main_control.adapters.ros import msgs, wire
from amo_main_control.adapters.ros.bus import MemoryBus, topic
from amo_main_control.adapters.ros.fake_pinky import FakePinky, RegisterRefused
from amo_main_control.adapters.ros.vehicle_link import RosVehicleLink
from amo_main_control.application.fms import Fms
from amo_main_control.domain.enums import (
    CheckKind,
    CheckResult,
    CommandStatus,
    CommandType,
    DispatchStatus,
    RequestStatus,
    ResultCode,
    VehicleState,
)

DOMAINS = (30, 31, 32, 33)
NOS = ('PINKY-01', 'PINKY-02', 'PINKY-03', 'PINKY-04')
START = ('S3', 'S4', 'DEPOT', 'DEPOT')


class World:
    def __init__(self) -> None:
        self.clock = Clock()
        self.buses = {d: MemoryBus(d) for d in DOMAINS}
        self.link = RosVehicleLink(self.buses.values(), now=self.clock)
        routes = StraightLineRoutes(PLACES, speed_mps=0.1)
        self.fms = Fms(self.link, routes, self.clock)
        self.link.attach(self.fms.reports, self.fms.links)
        for no in NOS:
            self.fms.add_vehicle(no)
        self.link.start()
        self.cars = [
            FakePinky(self.buses[d], no, PLACES, at, state='IDLE', now=self.clock)
            for d, no, at in zip(DOMAINS, NOS, START, strict=True)
        ]

    def pump(self) -> None:
        while any(bus.queue for bus in self.buses.values()):
            for bus in self.buses.values():
                bus.pump()

    def vehicle(self, car: FakePinky):
        return self.fms.store.vehicles[car.vehicle_id]

    def codes(self) -> list[ResultCode]:
        return [e.result_code for e in self.fms.store.events if e.producer == 'VEHICLE']


@pytest.fixture
def world() -> World:
    w = World()
    for car in w.cars:
        car.connect()
    w.pump()
    return w


def test_each_pinky_registers_in_its_own_domain(world) -> None:
    ids = [car.vehicle_id for car in world.cars]
    assert len(set(ids)) == 4 and all(car.epoch for car in world.cars)
    for domain, car in zip(DOMAINS, world.cars, strict=True):
        vehicle = world.vehicle(car)
        assert vehicle.connected and vehicle.epoch == car.epoch
        assert vehicle.state is VehicleState.IDLE  # Taken from the register call.
        status = [n for n, _ in world.buses[domain].published if n.endswith('status')]
        assert status == [topic(car.vehicle_id, 'status')]


def test_full_taxi_ride_end_to_end(world) -> None:
    fms, car1 = world.fms, world.cars[0]  # PINKY-01 is at S3, nearest to S1.
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == car1.vehicle_id
    world.pump()
    vehicle = world.vehicle(car1)
    assert vehicle.state is VehicleState.TO_PICKUP and car1.drive is not None

    for _ in range(200):  # Drive at 0.1 m/s in 0.1 s steps.
        car1.step(0.1)
        world.pump()
        if vehicle.state is VehicleState.WAIT_BOARDING:
            break
    assert vehicle.state is VehicleState.WAIT_BOARDING
    assert (car1.x_m, car1.y_m) == PLACES['S1']

    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.BOARDING, CheckResult.CONFIRMED, 'r1'
    )
    world.pump()
    assert request.status is RequestStatus.IN_PROGRESS
    assert vehicle.state is VehicleState.TO_DEST

    car1.arrive()
    world.pump()
    assert vehicle.state is VehicleState.STOPPED_WAIT
    fms.perception.on_passenger_check(
        request.id, car1.vehicle_id, CheckKind.ALIGHTING, CheckResult.CONFIRMED, 'r2'
    )
    world.pump()
    assert request.status is RequestStatus.COMPLETED
    assert dispatch.status is DispatchStatus.COMPLETED
    assert vehicle.state is VehicleState.TO_DEPOT

    car1.arrive()
    world.pump()
    assert vehicle.state is VehicleState.CHARGING  # The car docked by itself.
    assert set(world.codes()) == {ResultCode.APPLIED}
    assert all(
        c.status is CommandStatus.COMPLETED
        for c in fms.store.commands.values()
        if c.vehicle_id == car1.vehicle_id
    )


def test_operator_stop_and_resume_reach_the_vehicle(world) -> None:
    car = world.cars[1]
    world.fms.operator.stop(car.vehicle_id, account_id=1)
    world.pump()
    assert car.halted
    world.fms.operator.resume(car.vehicle_id, account_id=1)
    world.pump()
    assert not car.halted
    kinds = [c.type for c in world.fms.store.commands.values()]
    assert kinds == [CommandType.STOP, CommandType.RESUME]
    assert all(
        c.status is CommandStatus.COMPLETED for c in world.fms.store.commands.values()
    )


def test_command_sent_while_registering_waits_for_the_first_report() -> None:
    w = World()
    request = w.fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    assert request.status is RequestStatus.WAITING_DISPATCH  # No vehicle yet.
    car, bus = w.cars[0], w.buses[30]
    # Main Control restarted on a database that still holds PINKY-01's battery,
    # so the waiting ride is dispatched inside the register call.
    battery = w.fms.store.vehicle_by_no('PINKY-01').battery
    battery.update(7.4)
    call, seen = bus.call, {}

    def register(name, request, timeout_s=2.0):
        reply = call(name, request, timeout_s)  # The ride is dispatched in here,
        seen['cmd'] = [n for n, _ in bus.published if n.endswith('/cmd')]
        return reply  # before the car has subscribed to its cmd topic.

    bus.call = register
    car.connect()
    assert seen['cmd'] == []  # Held back until the car's first status.
    w.pump()
    assert w.vehicle(car).state is VehicleState.TO_PICKUP
    sent = [m for n, m in bus.published if n.endswith('/cmd')]
    assert [m.epoch for m in sent] == [car.epoch]  # Only the new epoch's MOVE_TO.


def test_waiting_ride_is_dispatched_when_the_battery_is_first_known() -> None:
    w = World()
    request = w.fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    car = w.cars[0]
    car.connect()  # Registered without a battery reading: not eligible yet.
    assert request.status is RequestStatus.WAITING_DISPATCH
    w.pump()  # Its first status gives the battery level.
    assert request.status is RequestStatus.ASSIGNED
    assert w.vehicle(car).state is VehicleState.TO_PICKUP


def test_lost_command_fails_after_the_ack_timeout_and_the_ride_moves_on(world) -> None:
    car1 = world.cars[0]
    world.buses[30].drop = lambda name, msg: name.endswith('/cmd')  # Wi-Fi drop.
    request = world.fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    world.pump()
    first = next(iter(world.fms.store.commands.values()))
    assert first.vehicle_id == car1.vehicle_id and car1.drive is None

    world.clock.advance(6)  # Past ack_timeout_s (5 s).
    for car in world.cars:
        car.publish_status()  # Links stay alive; only the command was lost.
    world.pump()
    world.fms.tick()
    world.pump()
    assert first.status is CommandStatus.FAILED and first.outcome == 'NO_ACK'
    dispatch = world.fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id != car1.vehicle_id
    other = next(c for c in world.cars if c.vehicle_id == dispatch.vehicle_id)
    assert other.drive is not None  # Another car got the next MOVE_TO.


def test_reports_reordered_between_topics_still_apply(world) -> None:
    car, bus = world.cars[0], world.buses[30]
    world.fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    # Hold the vehicle's reports and deliver them in reverse topic order.
    bus.pump()  # MOVE_TO reaches the car; its answers are now queued.
    queued = list(bus.queue)
    bus.queue.clear()
    bus.queue.extend(reversed(queued))
    world.pump()
    assert world.vehicle(car).state is VehicleState.TO_PICKUP
    assert set(world.codes()) == {ResultCode.APPLIED}


def test_old_status_seq_is_not_applied(world) -> None:
    car, bus = world.cars[0], world.buses[30]
    car.publish_status()
    old = bus.queue[-1][1]
    world.pump()
    car.x_m = 1.5
    car.publish_status()
    world.pump()
    bus.queue.append((topic(car.vehicle_id, 'status'), replace(old)))  # Late copy.
    world.pump()
    assert world.vehicle(car).x_m == 1.5  # The late copy (older seq) was ignored.


def test_restarted_pinky_gets_a_new_epoch_and_waits_for_approval(world) -> None:
    fms, car, bus = world.fms, world.cars[0], world.buses[30]
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    world.pump()
    move = next(iter(fms.store.commands.values()))
    old_epoch = car.epoch
    stale = msgs.VehicleEvent(
        event_key='old-1',
        vehicle_id=car.vehicle_id,
        epoch=old_epoch,
        seq=99,
        type='ARRIVED',
    )

    car.restart(state='CHARGING')  # Process restart in the middle of the drive.
    world.pump()
    vehicle = world.vehicle(car)
    assert car.epoch != old_epoch and vehicle.epoch == car.epoch
    assert move.status is CommandStatus.EXPIRED
    assert vehicle.awaiting_restart and vehicle.state is VehicleState.CHARGING
    assert car.drive is None

    bus.queue.append((topic(car.vehicle_id, 'event'), stale))  # From before.
    world.pump()
    assert world.codes()[-1] is ResultCode.STALE_EPOCH

    old_cmd = wire.command_msg(bus.types, replace(_wire_command(move), epoch=old_epoch))
    bus.queue.append((topic(car.vehicle_id, 'cmd'), old_cmd))  # Replayed command.
    world.pump()
    assert car.drive is None  # Never run a command of an older epoch.
    assert fms.store.open_dispatch_of_request(request.id) is not None


def test_same_command_twice_runs_once(world) -> None:
    car, bus = world.cars[1], world.buses[31]
    world.fms.operator.stop(car.vehicle_id, account_id=1)
    sent = [m for n, m in bus.published if n.endswith('/cmd')]
    bus.queue.append((topic(car.vehicle_id, 'cmd'), sent[-1]))  # Redelivered.
    world.pump()
    results = [m for n, m in bus.published if n.endswith('cmd_result')]
    assert [r.result for r in results] == ['ACCEPTED', 'COMPLETED']


def test_expired_command_is_rejected_by_the_vehicle(world) -> None:
    car, bus = world.cars[1], world.buses[31]
    world.fms.operator.stop(car.vehicle_id, account_id=1)
    world.clock.advance(31)  # Past command_valid_s (30 s) before delivery.
    world.pump()
    assert not car.halted
    results = [m for n, m in bus.published if n.endswith('cmd_result')]
    assert [(r.result, r.reason_code) for r in results] == [('REJECTED', 'EXPIRED')]


def test_unknown_vehicle_and_bad_state_are_refused() -> None:
    w = World()
    stranger = FakePinky(w.buses[30], 'PINKY-99', PLACES, 'S1', now=w.clock)
    with pytest.raises(RegisterRefused, match='UNKNOWN_VEHICLE'):
        stranger.connect()
    odd = FakePinky(w.buses[31], 'PINKY-02', PLACES, 'S1', state='FLYING', now=w.clock)
    with pytest.raises(RegisterRefused, match='INVALID_STATE'):
        odd.connect()


def test_report_with_an_unknown_value_is_dropped(world) -> None:
    car, bus = world.cars[2], world.buses[32]
    before = len(world.fms.store.events)
    bad = msgs.VehicleEvent(
        event_key='x', vehicle_id=car.vehicle_id, epoch=car.epoch, seq=50, type='JUMPED'
    )
    bus.queue.append((topic(car.vehicle_id, 'event'), bad))
    world.pump()
    assert world.link.dropped == 1
    assert len(world.fms.store.events) == before


def test_wire_round_trip_of_times_and_battery() -> None:
    clock = Clock()
    stamp = wire.to_time(msgs.STAND_INS, clock())
    assert wire.from_time(stamp) == clock()
    assert wire.from_time(msgs.Time()) is None
    status = msgs.VehicleStatus(vehicle_id=1, epoch='e', seq=1, state='IDLE')
    status.battery_pct = 50.0
    assert wire.status_report(status).battery_v == pytest.approx(7.2)
    status.battery_pct = float('nan')  # No reading yet.
    assert wire.status_report(status).battery_v == 0.0


def _wire_command(command):
    """The IF-04 message the FMS sent for a stored command."""
    from amo_main_control.application.messages import VehicleCommand

    return VehicleCommand(
        command_id=command.id,
        vehicle_id=command.vehicle_id,
        dispatch_id=command.dispatch_id,
        epoch=command.epoch,
        type=command.type,
        target_kind=command.params.get('target_kind', ''),
        target_place_key=command.params.get('target_place_key', ''),
        valid_until=command.valid_until,
    )


def test_route_rides_the_wire_and_an_apply_route_is_taken() -> None:
    """On the lane graph the MOVE_TO carries stops; APPLY_ROUTE changes them."""
    from amo_main_control.adapters.mock.simulator import GRAPH, SIM_PLACES
    from amo_main_control.adapters.mock.trips import LaneRoutes

    clock = Clock()
    bus = MemoryBus(30)
    link = RosVehicleLink([bus], now=clock)
    fms = Fms(link, LaneRoutes(GRAPH, speed_mps=0.1), clock)
    link.attach(fms.reports, fms.links)
    fms.add_vehicle('PINKY-01')
    fms.add_vehicle('PINKY-02')
    link.start()
    a = FakePinky(bus, 'PINKY-01', SIM_PLACES, 'S9', state='IDLE', now=clock)
    b = FakePinky(bus, 'PINKY-02', SIM_PLACES, 'S8', state='IDLE', now=clock)
    for car in (a, b):
        car.connect()
    bus.pump()
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = False
    b.x_m, b.y_m, b.yaw_rad = GRAPH.lanes['top_in_a'].at(0.2)
    b.publish_status()
    bus.pump()

    fms.rides.request_ride(1, 'k1', 'S2', 'S5')
    bus.pump()
    assert a.drive is not None and a.drive.type == 'MOVE_TO'
    assert a.drive.route_lanes[-1] == GRAPH.access('S2')[0]
    assert a.route == list(zip(a.drive.route_lanes, a.drive.route_s, strict=True))
    first = list(a.route)

    a.x_m, a.y_m, a.yaw_rad = GRAPH.lanes['bottom_c'].at(0.05)
    b.x_m, b.y_m, b.yaw_rad = GRAPH.lanes['left_in_b'].at(0.1)
    a.publish_status()
    b.publish_status()
    bus.pump()
    assert a.route != first
    assert 'left_in_b' not in [lane for lane, _ in a.route]
    applied = [
        c for c in fms.store.commands.values() if c.type is CommandType.APPLY_ROUTE
    ]
    assert len(applied) == 1
    assert applied[0].status is CommandStatus.COMPLETED
    assert fms.store.vehicles[a.vehicle_id].awaiting_restart is False


def test_approval_after_a_restart_sends_the_drive_again_in_the_new_epoch(world) -> None:
    """KC-155 check: the FMS side does re-issue; if the robot stays put, look at
    the agent (amo-fms commands shows the new MOVE_TO and its result)."""
    fms, car = world.fms, world.cars[0]
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    world.pump()
    car.restart(state='TO_PICKUP')  # The agent was started with its old state.
    world.pump()
    assert car.drive is None
    fms.links.approve_restart(car.vehicle_id)
    world.pump()
    vehicle = world.vehicle(car)
    drives = [
        c
        for c in fms.store.commands.values()
        if c.type is CommandType.MOVE_TO and c.vehicle_id == car.vehicle_id
    ]
    assert [c.status for c in drives] == [CommandStatus.EXPIRED, CommandStatus.ACCEPTED]
    assert drives[-1].epoch == vehicle.epoch
    assert car.drive is not None and car.drive.command_id == drives[-1].id
    assert fms.store.open_dispatch_of_request(request.id).vehicle_id == car.vehicle_id


def test_restart_as_charging_releases_the_ride_and_redispatches_when_idle() -> None:
    clock = Clock()
    bus = MemoryBus(31)
    link = RosVehicleLink([bus], now=clock)
    fms = Fms(link, StraightLineRoutes(PLACES, speed_mps=0.1), clock)
    link.attach(fms.reports, fms.links)
    fms.add_vehicle('PINKY-02')
    link.start()
    car = FakePinky(bus, 'PINKY-02', PLACES, 'S4', state='IDLE', now=clock)
    car.connect()
    bus.pump()
    request = fms.rides.request_ride(1, 'k1', 'S1', 'S2')
    bus.pump()
    car.restart(state='CHARGING')  # Agent restarted with the default state.
    bus.pump()
    fms.links.approve_restart(car.vehicle_id)
    bus.pump()
    assert request.status is RequestStatus.WAITING_DISPATCH  # Cannot drive yet.
    car.battery_pct, car.charge_to_idle_pct = 80.0, 70.0
    car.step(1.0)  # CHARGING -> IDLE
    bus.pump()
    assert request.status is RequestStatus.ASSIGNED
    assert car.drive is not None and car.drive.type == 'MOVE_TO'
