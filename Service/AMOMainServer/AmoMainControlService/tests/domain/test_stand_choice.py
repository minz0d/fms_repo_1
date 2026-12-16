"""Waiting stands: the free stand that covers the ride stops best."""

from __future__ import annotations

from amo_main_control.domain import stands

STOPS = ('S1', 'S2')
ETA = {
    ('W1', 'S1'): 5.0, ('W1', 'S2'): 40.0,
    ('W2', 'S1'): 30.0, ('W2', 'S2'): 6.0,
    ('W3', 'S1'): 20.0, ('W3', 'S2'): 20.0,
    ('DEPOT', 'S1'): 25.0, ('DEPOT', 'S2'): 25.0,
}  # fmt: skip


def test_worst_wait_is_the_slowest_stop_from_its_nearest_vehicle() -> None:
    assert stands.worst_wait(['W1'], STOPS, ETA) == 40.0
    assert stands.worst_wait(['W1', 'W2'], STOPS, ETA) == 6.0
    assert stands.worst_wait([], STOPS, ETA) == float('inf')


def test_first_vehicle_takes_the_stand_in_the_middle() -> None:
    drive = {'W1': 1.0, 'W2': 1.0, 'W3': 50.0}
    assert stands.choose(['W1', 'W2', 'W3'], [], STOPS, ETA, drive) == 'W3'


def test_next_vehicle_fills_the_gap_the_others_leave() -> None:
    drive = {'W2': 30.0, 'W3': 1.0}
    assert stands.choose(['W2', 'W3'], ['W1'], STOPS, ETA, drive) == 'W2'


def test_equal_coverage_goes_to_the_nearer_stand() -> None:
    eta = {**ETA, ('W2', 'S1'): 5.0, ('W2', 'S2'): 40.4}  # As good as W1.
    assert stands.choose(['W1', 'W2'], [], STOPS, eta, {'W1': 9.0, 'W2': 3.0}) == 'W2'
    assert stands.choose(['W1', 'W2'], [], STOPS, eta, {'W1': 3.0, 'W2': 9.0}) == 'W1'


def test_a_stand_with_no_way_there_is_not_chosen() -> None:
    assert stands.choose(['W3'], [], STOPS, ETA, {'W3': None}) is None
    assert stands.choose([], ['W1'], STOPS, ETA, {}) is None
