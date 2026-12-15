"""Junction and merge order by reservation: room to leave, passengers first."""

from amode_map.graph import ConflictZone

from amo_main_control.domain import reservations as rules
from amo_main_control.domain.reservations import Approach

JUNCTION = ConflictZone(
    'junction',
    frozenset({'x_w_e', 'x_w_n', 'x_n_w', 'x_n_e', 'x_e_w', 'x_e_n'}),
    frozenset({'w_eb', 'n_sb', 'e_wb'}),
)
W_LINE = ('w_eb', 0.25, 0.32)  # At the line.
N_LINE = ('n_sb', 0.30, 0.38)
N_FAR = ('n_sb', 0.02, 0.38)  # On the entry lane, not at the line yet.
INSIDE = ('x_w_e', 0.2, 0.52)
PAST = ('e_eb', 0.1, 0.45)


def test_free_zone_lets_the_vehicle_at_the_line_through_without_a_stop() -> None:
    state = rules.Reservation()
    actions = rules.step(JUNCTION, state, {1: W_LINE}, 0.0, {1: Approach(0.0)})
    assert actions == rules.Actions()
    assert state.holder == 1 and state.order == (1,)


def test_the_next_vehicle_waits_for_the_one_before_it_to_clear() -> None:
    state = rules.Reservation()
    rules.step(JUNCTION, state, {1: W_LINE}, 0.0, {1: Approach(0.0)})
    both = {1: Approach(0.0), 2: Approach(0.0)}
    actions = rules.step(JUNCTION, state, {1: INSIDE, 2: N_LINE}, 1.0, both)
    assert actions.hold == (2,) and state.why[2] == 'BUSY'
    # Vehicle 1 runs late inside the junction: the order holds, 2 keeps waiting.
    late = rules.step(JUNCTION, state, {1: INSIDE, 2: N_LINE}, 30.0, {2: Approach(0.0)})
    assert late == rules.Actions()
    done = rules.step(JUNCTION, state, {1: PAST, 2: N_LINE}, 31.0, {2: Approach(0.0)})
    assert done.release == (2,) and state.holder == 2


def test_no_room_to_leave_keeps_a_vehicle_out_and_the_zone_free() -> None:
    state = rules.Reservation()
    blocked = {1: Approach(0.0, exit_clear=False), 2: Approach(0.0)}
    actions = rules.step(JUNCTION, state, {1: W_LINE, 2: N_LINE}, 0.0, blocked)
    assert actions.hold == (1,) and state.why[1] == 'EXIT'
    assert state.holder == 2  # The other one goes; the junction is not blocked.
    # The way out clears, the zone is free again: now it may go.
    clear = {1: Approach(0.0)}
    actions = rules.step(JUNCTION, state, {1: W_LINE, 2: PAST}, 5.0, clear)
    assert actions.release == (1,) and state.holder == 1


def test_a_passenger_ride_about_to_arrive_goes_before_an_empty_vehicle() -> None:
    state = rules.Reservation()
    coming = {
        1: Approach(0.0, rules.EMPTY),
        2: Approach(2.0, rules.PASSENGER),
    }
    actions = rules.step(JUNCTION, state, {1: W_LINE, 2: N_FAR}, 0.0, coming)
    assert actions.hold == (1,) and state.why[1] == 'YIELD'
    assert state.order == (2, 1) and state.holder is None
    arrived = {1: Approach(0.0, rules.EMPTY), 2: Approach(0.0, rules.PASSENGER)}
    actions = rules.step(JUNCTION, state, {1: W_LINE, 2: N_LINE}, 2.0, arrived)
    assert state.holder == 2 and actions == rules.Actions()  # Never stopped.


def test_a_passenger_ride_still_far_away_is_not_waited_for() -> None:
    state = rules.Reservation()
    coming = {1: Approach(0.0, rules.EMPTY), 2: Approach(3.5, rules.PASSENGER)}
    rules.step(JUNCTION, state, {1: W_LINE, 2: N_FAR}, 0.0, coming)
    assert state.holder == 1


def test_nobody_yields_for_longer_than_the_limit() -> None:
    state = rules.Reservation()
    coming = {1: Approach(0.0, rules.EMPTY), 2: Approach(2.0, rules.PASSENGER)}
    positions = {1: W_LINE, 2: N_FAR}
    rules.step(JUNCTION, state, positions, 0.0, coming)
    assert state.holder is None
    # The passenger ride keeps "arriving in 2 s" and never does.
    actions = rules.step(JUNCTION, state, positions, rules.MAX_YIELD_S, coming)
    assert actions.release == (1,) and state.holder == 1


def test_a_granted_vehicle_that_cannot_move_hands_the_zone_over() -> None:
    state = rules.Reservation()
    rules.step(JUNCTION, state, {1: W_LINE}, 0.0, {1: Approach(0.0)})
    stuck = {1: Approach(0.0, able=False), 2: Approach(0.0)}
    positions = {1: W_LINE, 2: N_LINE}
    actions = rules.step(JUNCTION, state, positions, 1.0, stuck)
    assert actions.hold == (2,) and state.holder == 1  # Not yet.
    actions = rules.step(JUNCTION, state, positions, 1.0 + rules.HANDOVER_S, stuck)
    assert state.holder == 2 and actions.release == (2,)
    assert 1 in actions.hold  # It must not drive in when its own stop ends.


def test_a_vehicle_stuck_inside_keeps_the_zone() -> None:
    state = rules.Reservation()
    rules.step(JUNCTION, state, {1: W_LINE}, 0.0, {1: Approach(0.0)})
    waiting = {2: Approach(0.0)}
    for t in (1.0, 20.0, 60.0):  # Past the grant timeout too: it is still inside.
        rules.step(JUNCTION, state, {1: INSIDE, 2: N_LINE}, t, waiting)
        assert state.holder != 2


def test_vehicles_not_approaching_on_their_route_are_never_held() -> None:
    state = rules.Reservation()
    actions = rules.step(JUNCTION, state, {1: INSIDE, 2: N_LINE}, 0.0, {})
    assert actions == rules.Actions() and state.held == set()
