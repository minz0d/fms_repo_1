"""AMO_AVOID_ROADS: routes and bookings stay off the named road groups."""

import pytest

from amo_main_control.adapters.mock.simulator import GRAPH
from amo_main_control.adapters.mock.trips import LaneRoutes
from amo_main_control.config import Settings
from amo_main_control.runtime import ConfigError, avoided_lanes

INNER = ('junction', 'link', 'road_e', 'road_n', 'road_w', 'depot')


def at(place):
    (x, y), _lane = GRAPH.places[place]
    return x, y


def test_the_home_run_from_s2_keeps_to_the_loop():
    plain = LaneRoutes(GRAPH, 0.1)
    loop = LaneRoutes(GRAPH, 0.1, avoided_lanes(Settings(avoid_roads=INNER)))
    x, y = at('S2')
    short = plain.plan(x, y, 1.5708, 'S9')
    assert 'turn_top_to_n' in short.lanes  # Through the middle road.
    route = loop.plan(x, y, 1.5708, 'S9')
    assert route is not None and route.seconds > short.seconds
    assert {GRAPH.lanes[k].road for k in route.lanes} <= {
        'loop_left',
        'loop_top',
        'loop_right',
        'loop_bottom',
        'loop_corner',
    }


def test_stops_off_the_loop_cannot_be_booked_and_loop_stops_can():
    loop = LaneRoutes(GRAPH, 0.1, avoided_lanes(Settings(avoid_roads=INNER)))
    for stop in ('S1', 'S3', 'S4', 'S6', 'S10'):
        assert loop.between('S2', stop) is None
    for a, b in (('S2', 'S5'), ('S5', 'S7'), ('S7', 'S9'), ('S9', 'S2'), ('S12', 'S8')):
        assert loop.between(a, b) is not None


def test_closed_lanes_add_to_the_avoided_ones():
    loop = LaneRoutes(GRAPH, 0.1, avoided_lanes(Settings(avoid_roads=INNER)))
    x, y = at('S5')
    assert loop.plan(x, y, 0.0, 'S7', frozenset({'top_in_b', 'top_out_b'})) is None


def test_unknown_road_group_is_a_config_error():
    with pytest.raises(ConfigError, match='unknown road groups'):
        avoided_lanes(Settings(avoid_roads=('junctions',)))


def test_settings_read_the_list():
    import os

    os.environ['AMO_AVOID_ROADS'] = 'junction, link'
    try:
        assert Settings.from_env().avoid_roads == ('junction', 'link')
    finally:
        del os.environ['AMO_AVOID_ROADS']
