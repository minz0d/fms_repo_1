"""One vehicle in a conflict zone at a time: the holding rule."""

from amode_map.graph import ConflictZone

from amo_main_control.domain import intersections as rules

MERGE = ConflictZone(
    'merge-YL-N',
    frozenset({'turn_n_to_top', 'top_in_c', 'top_in_b'}),
    frozenset({'n_nb_b'}),
    (('top_in_c', 0.15),),
)
AT_LINE = ('n_nb_b', 0.3, 0.38)  # 8 cm before the end: wants in.
FAR = ('n_nb_b', 0.05, 0.38)
IN_LINK = ('turn_n_to_top', 0.1, 0.39)
LOOP = ('top_in_b', 0.2, 0.4)
PAST_MERGE = ('top_in_c', 0.4, 0.6)  # At the kerb (S11), clear of the merge.


def test_free_zone_grants_the_vehicle_at_the_line() -> None:
    state = rules.ZoneState()
    actions = rules.step(MERGE, state, {1: AT_LINE}, 0.0)
    assert actions == rules.Actions()
    assert state.holder == 1


def test_loop_traffic_holds_the_merging_vehicle_until_it_has_passed() -> None:
    state = rules.ZoneState()
    actions = rules.step(MERGE, state, {1: AT_LINE, 2: LOOP}, 0.0)
    assert actions.hold == (1,) and actions.release == ()
    assert state.holder is None and state.held == {1}
    # Still coming: nothing more to send.
    assert rules.step(MERGE, state, {1: AT_LINE, 2: LOOP}, 1.0) == rules.Actions()
    # The loop vehicle is past the merge point (waiting at the kerb): release.
    actions = rules.step(MERGE, state, {1: AT_LINE, 2: PAST_MERGE}, 2.0)
    assert actions.release == (1,)
    assert state.holder == 1 and state.held == set()


def test_holder_keeps_the_zone_while_inside_and_frees_it_after() -> None:
    state = rules.ZoneState(holder=1, granted_at=0.0)
    rules.step(MERGE, state, {1: IN_LINK, 2: AT_LINE}, 1.0)
    assert state.holder == 1 and state.held == {2}
    actions = rules.step(MERGE, state, {1: ('top_in_a', 0.1, 0.4), 2: AT_LINE}, 5.0)
    assert state.holder == 2
    assert actions.release == (2,)


def test_vehicle_far_from_the_line_is_not_held() -> None:
    state = rules.ZoneState()
    actions = rules.step(MERGE, state, {1: FAR, 2: LOOP}, 0.0)
    assert actions == rules.Actions()
    assert state.held == set()


def test_holder_that_vanishes_or_times_out_frees_the_zone() -> None:
    state = rules.ZoneState(holder=1, granted_at=0.0)
    rules.step(MERGE, state, {2: AT_LINE}, 1.0)  # Holder 1 disconnected.
    assert state.holder == 2
    state = rules.ZoneState(holder=1, granted_at=0.0)
    rules.step(MERGE, state, {1: IN_LINK, 2: AT_LINE}, rules.HOLD_TIMEOUT_S + 1)
    assert state.holder is None  # The grant lapsed; the zone is still occupied.
    assert state.held == {2}
    rules.step(MERGE, state, {1: ('top_in_a', 0.1, 0.4), 2: AT_LINE}, 60.0)
    assert state.holder == 2


def test_a_held_vehicle_that_drove_on_is_released_not_forgotten() -> None:
    state = rules.ZoneState()
    rules.step(MERGE, state, {1: AT_LINE, 2: LOOP}, 0.0)
    actions = rules.step(MERGE, state, {1: IN_LINK, 2: LOOP}, 1.0)  # Crept in.
    assert actions.release == (1,)
    assert state.held == set()


def test_only_driving_vehicles_want_in() -> None:
    state = rules.ZoneState()
    actions = rules.step(MERGE, state, {1: AT_LINE, 2: LOOP}, 0.0, driving={2})
    assert actions == rules.Actions()  # 1 is boarding at the kerb, not entering.
    assert state.holder is None and state.held == set()
