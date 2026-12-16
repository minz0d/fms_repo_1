"""Routes go with the MOVE_TO, avoid other vehicles, and change when blocked."""

from __future__ import annotations

import json

from fms_world import Clock

from amo_main_control.adapters.mock.mock_vehicle import MockVehicleLink
from amo_main_control.adapters.mock.simulator import GRAPH, SIM_PLACES
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.application.fms import Fms
from amo_main_control.domain.enums import (
    CommandStatus,
    CommandType,
    StopReason,
    VehicleState,
)

INNER = ['bottom_b', 'bottom_c', 'bottom_e', 'bottom_f', 'bl_in', 'left_in_a',
         'left_in_b', 'left_in_c', 'left_in_d']  # fmt: skip  # S9 -> S2, shortest.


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
    b = link.connect('PINKY-02', 'S8', VehicleState.IDLE)
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = False  # B only stands around.
    link.publish_status()
    return fms, link, clock, a, b


def drives(fms, vehicle_id: int, kind=CommandType.MOVE_TO):
    return [
        c
        for c in fms.store.commands.values()
        if c.vehicle_id == vehicle_id and c.type is kind
    ]


def events(fms, kind: str):
    return [e for e in fms.store.events if e.type == kind]


def driving(fms, car, state=VehicleState.TO_PICKUP) -> None:
    """Put a vehicle on a drive, as far as the intersection rule can tell."""
    car.state = state
    with fms.store.transaction() as store:
        store.vehicles[car.vehicle_id].state = state


def merge_held(fms, link, a, b) -> None:
    """B on the top loop, A at the north yield line: A is held."""
    on_lane(b, 'top_in_b', 0.2)
    b.speed_mps = 0.08
    link.publish_status()
    driving(fms, a)
    on_lane(a, 'n_nb_b', 0.30)
    link.publish_status()
    link.pump()
    assert fms.store.vehicles[a.vehicle_id].stop_reason is StopReason.INTERSECTION_WAIT


def ride(fms, pickup: str, dest: str, key: str = 'k1'):
    return fms.rides.request_ride(1, key, pickup, dest)


def test_move_to_carries_the_planned_route() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)  # Far from A's way.
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    drive = drives(fms, a.vehicle_id)[-1]
    assert drive.params['route_lanes'].split() == INNER
    stops = json.loads(drive.params['route'])
    assert stops[-1][0] == GRAPH.access('S2')[0]
    assert len(stops) < len(INNER)  # Only the choices, not every lane.
    assert (drive.params['route_revision_id'], drive.params['revision_no']) == (
        str(drive.id),
        '1',
    )
    sent = link.sent[-1]
    assert sent.route == tuple((lane, s) for lane, s in stops)
    assert (sent.route_revision_id, sent.revision_no) == (drive.id, 1)
    assert a.route == sent.route  # The mock car took it.
    planned = events(fms, 'ROUTE_PLANNED')[-1]
    assert planned.details['lanes'] == INNER
    assert planned.details['closed'] == ['top_in_a']  # Known, not in the way.


def test_route_avoids_a_lane_another_vehicle_stands_on() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'left_in_b', 0.1)  # On the shortest way to S2.
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    drive = drives(fms, a.vehicle_id)[-1]
    lanes = drive.params['route_lanes'].split()
    assert 'left_in_b' not in lanes
    assert lanes[-1] == 'left_in_d'
    assert 'left_out_a' in lanes  # The outer lane around B.
    planned = events(fms, 'ROUTE_PLANNED')[-1]
    assert planned.details == {
        **planned.details,
        'closed': ['left_in_b'],
        'avoids_others': True,
    }


def test_no_way_around_falls_back_to_the_plain_route() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'bottom_c', 0.1)  # The only lane out of S9.
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    drive = drives(fms, a.vehicle_id)[-1]
    assert drive.params['route_lanes'].split() == INNER
    assert events(fms, 'ROUTE_PLANNED')[-1].details['avoids_others'] is False


def test_a_lane_taken_on_the_way_gets_a_new_route_revision() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    drive = drives(fms, a.vehicle_id)[-1]
    assert drive.params['route_lanes'].split() == INNER

    on_lane(a, 'bottom_c', 0.05)  # A is under way...
    on_lane(b, 'left_in_b', 0.1)  # ...and B stops on A's route ahead.
    link.publish_status()
    applied = drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)
    assert len(applied) == 1
    new = applied[0]
    assert new.dispatch_id == drive.dispatch_id
    assert new.params['route_revision_id'] == str(drive.id)
    assert new.params['revision_no'] == '2'
    assert 'left_in_b' not in new.params['route_lanes'].split()
    assert new.params['route_lanes'].split()[0] == 'bottom_c'
    changed = events(fms, 'ROUTE_CHANGED')[-1]
    assert changed.details['blocked'] == 'left_in_b'
    assert changed.details['revision_no'] == 2
    link.pump()  # The vehicle applies it.
    assert a.route == tuple((lane, s) for lane, s in json.loads(new.params['route']))
    assert fms.store.commands[new.id].status is CommandStatus.COMPLETED
    assert drive.status is CommandStatus.ACCEPTED  # The drive itself goes on.

    link.publish_status()  # Nothing more: the new route is clear.
    clock.advance(5)
    fms.tick()
    assert len(drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)) == 1


def test_blocked_lane_with_no_way_around_keeps_the_route() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    on_lane(a, 'bottom_b', 0.3)
    on_lane(b, 'bottom_c', 0.1)  # No other way out of the bottom road.
    link.publish_status()
    clock.advance(5)
    fms.tick()
    assert drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE) == []
    assert events(fms, 'ROUTE_CHANGED') == []


def test_route_checks_are_throttled_per_vehicle() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    on_lane(a, 'bottom_c', 0.05)
    on_lane(b, 'left_in_b', 0.1)
    link.publish_status()
    assert len(drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)) == 1
    # B moves on to another lane of the new route within the throttle window.
    on_lane(b, 'left_out_b', 0.1)
    link.publish_status()
    assert len(drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)) == 1
    clock.advance(fms.ctx.settings.reroute_every_s)
    link.publish_status()
    applied = drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)
    assert len(applied) == 2
    assert applied[0].status is CommandStatus.EXPIRED  # Superseded by revision 3.
    assert applied[1].params['revision_no'] == '3'


def test_refused_apply_route_does_not_hold_the_vehicle() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    a.refuse.add(CommandType.APPLY_ROUTE)
    on_lane(a, 'bottom_c', 0.05)
    on_lane(b, 'left_in_b', 0.1)
    link.publish_status()
    link.pump()
    new = drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)[-1]
    assert fms.store.commands[new.id].status is CommandStatus.REJECTED
    vehicle = fms.store.vehicles[a.vehicle_id]
    assert vehicle.awaiting_restart is False
    assert fms.store.open_dispatch_of_vehicle(a.vehicle_id) is not None


def test_moving_traffic_ahead_does_not_trigger_a_detour() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    on_lane(a, 'bottom_c', 0.05)
    on_lane(b, 'left_in_b', 0.1)
    b.speed_mps = 0.08  # Driving on: it will be gone.
    link.publish_status()
    assert drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE) == []
    b.speed_mps = 0.0  # Now it stands there (kerb, hold, guard).
    clock.advance(fms.ctx.settings.reroute_every_s)
    link.publish_status()
    assert len(drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE)) == 1


def test_merging_vehicle_is_held_while_loop_traffic_passes_then_released() -> None:
    """IF-06 behaviour with STOP / RESUME: one vehicle in the merge at a time."""
    fms, link, clock, a, b = world()
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = True
    # B drives along the top loop; A arrives at the merge from the north road.
    on_lane(b, 'top_in_b', 0.2)
    b.speed_mps = 0.08
    link.publish_status()
    driving(fms, a)
    on_lane(a, 'n_nb_b', 0.30)  # 8 cm before the yield line.
    link.publish_status()
    link.pump()
    holds = [c for c in fms.store.commands.values() if c.type is CommandType.STOP]
    assert len(holds) == 1 and holds[0].vehicle_id == a.vehicle_id
    assert holds[0].params['reason_code'] == 'INTERSECTION_WAIT'
    va = fms.store.vehicles[a.vehicle_id]
    assert va.stopped and va.stop_reason is StopReason.INTERSECTION_WAIT
    assert va.awaiting_restart is False  # Not an operator matter.
    assert [e.type for e in fms.store.events if e.type.startswith('INTERSECTION')] == [
        'INTERSECTION_HOLD'
    ]
    link.publish_status()  # Still held, nothing new.
    link.pump()
    assert (
        len([c for c in fms.store.commands.values() if c.type is CommandType.STOP]) == 1
    )
    on_lane(b, 'top_in_c', 0.4)  # Past the merge, at S11.
    link.publish_status()
    link.pump()
    resumes = [c for c in fms.store.commands.values() if c.type is CommandType.RESUME]
    assert len(resumes) == 1 and resumes[0].vehicle_id == a.vehicle_id
    assert not fms.store.vehicles[a.vehicle_id].stopped
    assert fms.intersections.states['merge-YL-N'].holder == a.vehicle_id


def test_operator_stop_on_a_held_vehicle_is_not_undone_by_the_release() -> None:
    fms, link, clock, a, b = world()
    merge_held(fms, link, a, b)
    fms.operator.stop(a.vehicle_id, account_id=1)  # The operator wants it to stay.
    link.pump()
    on_lane(b, 'top_in_c', 0.4)  # The merge is free now.
    link.publish_status()
    link.pump()
    assert [
        c for c in fms.store.commands.values() if c.type is CommandType.RESUME
    ] == []
    assert fms.store.vehicles[a.vehicle_id].stopped


def test_vehicle_boarding_near_the_line_is_neither_held_nor_given_the_zone() -> None:
    fms, link, clock, a, b = world()
    on_lane(a, 'n_nb_b', 0.26)  # At S3, boarding: 12 cm before the yield line.
    driving(fms, a, VehicleState.WAIT_BOARDING)
    link.publish_status()
    link.pump()
    assert fms.intersections.states['merge-YL-N'].holder is None
    on_lane(b, 'top_in_b', 0.2)
    b.speed_mps = 0.08
    link.publish_status()
    link.pump()
    assert [c for c in fms.store.commands.values() if c.type is CommandType.STOP] == []


def test_snapshot_events_carry_their_facts_as_words() -> None:
    from amo_main_control.application.snapshot import event_detail

    fms, link, clock, a, b = world()
    on_lane(b, 'left_in_b', 0.1)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    planned = [e for e in fms.store.events if e.type == 'ROUTE_PLANNED'][-1]
    text = event_detail(fms.store, planned)
    assert text.startswith('to=S2 lanes=') and 'avoid=left_in_b' in text
    departed = [e for e in fms.store.events if e.type == 'DEPARTED'][-1]
    assert 'command=MOVE_TO' in event_detail(fms.store, departed)
    result = [e for e in fms.store.events if e.type == 'COMMAND_RESULT'][-1]
    assert 'result=' in event_detail(fms.store, result)


def test_a_vehicle_waiting_at_a_junction_is_not_detoured_around() -> None:
    fms, link, clock, a, b = world()
    on_lane(b, 'top_in_a', 0.2)
    link.publish_status()
    ride(fms, 'S2', 'S5')
    link.pump()
    on_lane(a, 'bottom_c', 0.05)
    on_lane(b, 'left_in_b', 0.1)
    driving(fms, b, VehicleState.TO_DEST)  # On a drive, standing: a red light.
    b.speed_mps = 0.0
    link.publish_status()
    assert drives(fms, a.vehicle_id, CommandType.APPLY_ROUTE) == []


def test_a_vehicle_inside_the_depot_yard_is_not_sent_on_a_new_ride() -> None:
    fms, link, clock, a, b = world()
    with fms.store.transaction() as store:
        store.vehicles[b.vehicle_id].dispatch_enabled = True
    on_lane(a, 'depot_aisle', 0.1)  # On its way into its bay.
    driving(fms, a, VehicleState.TO_DEPOT)
    on_lane(b, 'top_in_a', 0.2)  # Far away, but free.
    link.publish_status()
    request = ride(fms, 'S8', 'S2')
    dispatch = fms.store.open_dispatch_of_request(request.id)
    assert dispatch is not None and dispatch.vehicle_id == b.vehicle_id


def test_home_place_can_be_a_kerb_stop_in_ros_mode() -> None:
    import os

    from amo_main_control.config import Settings

    os.environ['AMO_HOME_PLACE'] = 'S9'
    try:
        assert Settings.from_env().home_place_key == 'S9'
    finally:
        del os.environ['AMO_HOME_PLACE']
    assert Settings().home_place_key == 'DEPOT'
