"""Following distance: PYTHONPATH=.:runtime/basic_drive:maps python3 -m pytest -q
test_fms_traffic.py (uses the stand-in controller of test_fms_link.py)."""

import json
import math
from types import SimpleNamespace

import fms_horizon
import fms_traffic
import pytest
from test_fms_link import rig, start, tick  # noqa: F401  (rig is a fixture)


@pytest.fixture
def road(rig):  # noqa: F811
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    rig.link.corners = rig.link.gaps = []
    logs = []
    rig.link.traffic = fms_traffic.Traffic(rig.link, logs.append, on=True)
    rig.g3.d = 0.10
    path = rig.link.run.path

    def other(ahead_m, off=0.0, turn=0.0, v=0.0, age_ms=0, vid=2):
        x, y, yaw = path.at(0.10 + ahead_m)
        x, y = x - off * math.sin(yaw), y + off * math.cos(yaw)
        doc = {'vehicles': [dict(id=vid, x=x, y=y, yaw=yaw + turn, v=v, age_ms=age_ms)]}
        rig.link.traffic.on_message(json.dumps(doc), rig.clock[0])

    return SimpleNamespace(rig=rig, logs=logs, other=other)


def test_a_robot_ahead_in_the_lane_slows_the_car(road):
    road.other(0.45)
    out = tick(road.rig)
    assert out.state == 'fms_follow' and 0.02 < out.v < 0.06
    assert out.w / out.v == pytest.approx(0.3 / 0.06)  # Same curvature.
    assert road.rig.link.status()['ahead'] == {'vehicle': 2, 'gap_m': 0.29}


def test_too_close_it_stops_and_waits_then_goes_on(road):
    road.other(0.22)
    out = tick(road.rig)
    assert out.state == 'fms_follow' and out.v == out.w == 0.0
    assert road.rig.g3.progress_at == road.rig.clock[0]  # Not a stall.
    road.rig.link.traffic.on_message('{"vehicles": []}', road.rig.clock[0])
    assert tick(road.rig).state == 'G3'
    assert any('stopped' in x for x in road.logs) and any(
        'clear' in x for x in road.logs
    )


def test_robots_beside_behind_or_facing_are_ignored(road):
    for kwargs in (dict(ahead_m=0.3, off=0.2), dict(ahead_m=-0.3),
                   dict(ahead_m=0.3, turn=math.pi), dict(ahead_m=1.5)):  # fmt: skip
        road.other(**kwargs)
        assert tick(road.rig).state == 'G3', kwargs


def test_a_moving_robot_is_placed_where_it_has_driven_since_its_report(road):
    road.other(0.25, v=0.10, age_ms=1000)  # Now 0.35 ahead: slow, not stop.
    out = tick(road.rig)
    assert out.state == 'fms_follow' and out.v > 0


def test_without_a_feed_the_car_drives_on(road):
    road.other(0.22)
    road.rig.clock[0] += 2.0
    assert tick(road.rig).state == 'G3'
    assert road.rig.link.status()['traffic'] == 'lost'


def test_no_speed_up_on_a_straight_with_a_robot_ahead(road):
    nav = fms_horizon.Navigator(road.rig.link, None, print, vmax=0.10)
    nav.events = [('corner', 2.0, 2.4, {}), ('destination', 3.0, 3.0, {})]
    road.rig.link.nav = nav
    road.rig.g3.task = SimpleNamespace(kind='straight')
    road.rig.g3.n.brain.config = SimpleNamespace(limits=SimpleNamespace(v_max=0.06))
    nav.check_camera = lambda t: None
    tick(road.rig)
    assert road.rig.g3.cap_hint == pytest.approx(0.10)
    road.other(0.9)
    tick(road.rig)
    assert road.rig.g3.cap_hint is None
