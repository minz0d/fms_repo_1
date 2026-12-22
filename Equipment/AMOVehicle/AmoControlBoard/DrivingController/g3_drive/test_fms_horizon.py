"""Navigation layer: PYTHONPATH=.:runtime/basic_drive:maps python3 -m pytest -q
test_fms_horizon.py (uses the stand-in controller of test_fms_link.py)."""

import math
from types import SimpleNamespace

import fms_assist
import fms_horizon as nav
import pytest
from amode_drive.geometry import compose, inverse
from test_fms_link import GRAPH, rig, start, tick  # noqa: F401  (rig is a fixture)


@pytest.fixture
def run(rig):  # noqa: F811
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    rig.link.corners = rig.link.gaps = []
    live = fms_assist.LivePose()
    live.board_odom, live.std_xy, live.std_yaw = rig.link.board, 0.01, 0.02
    logs = []
    rig.link.assist = fms_assist.Assist(rig.link, live, logs.append, False, False)
    rig.link.nav = nav.Navigator(rig.link, live, logs.append, vmax=0.10)
    rig.link.nav.reset()
    limits = SimpleNamespace(v_max=0.06)
    rig.g3.n.brain.config = SimpleNamespace(limits=limits)
    rig.g3.task = SimpleNamespace(kind='straight')
    return SimpleNamespace(rig=rig, live=live, logs=logs, limits=limits)


def test_the_events_of_a_route_are_listed_in_order():
    t = run_of('S1', 'S3')
    kinds = [e[0] for e in nav.events_of(t, GRAPH)]
    assert kinds[0] == 'merge' and kinds[-1] == 'destination'
    assert kinds.count('corner') == 2 and 'junction' in kinds
    corner = next(e for e in nav.events_of(t, GRAPH) if e[0] == 'corner')
    assert corner[3]['turn'] in ('left', 'right') and corner[3]['radius_m'] > 0.1


def run_of(a, b):
    import g3_plan

    def pose(p):
        lane, s = GRAPH.access(p)
        return tuple(GRAPH.lanes[lane].at(s))

    return g3_plan.plan(GRAPH, pose(a), pose(b))


def test_speed_advice_is_fast_on_straights_and_brakes_before_events():
    events = [('corner', 2.0, 2.4, {}), ('destination', 4.0, 4.0, {})]
    assert nav.advice(events, 0.2, 0.10) == pytest.approx(0.10)
    assert nav.advice(events, 2.0 - nav.MARGIN, 0.10) == pytest.approx(nav.BASE_V)
    assert nav.advice(events, 2.2, 0.10) == pytest.approx(nav.BASE_V)
    v = [nav.advice(events, s / 100, 0.10) for s in range(100, 166)]
    assert all(a >= b - 1e-9 for a, b in zip(v, v[1:], strict=False))  # Braking.
    assert nav.advice(events, 0.2) == pytest.approx(nav.BASE_V)  # Default: no change.
    assert nav.eta(events, 0.0, 4.0) == pytest.approx(4.0 / nav.BASE_V, rel=0.02)
    assert nav.eta(events, 0.0, 4.0, 0.10) < 0.8 * nav.eta(events, 0.0, 4.0)


def test_the_speed_cap_goes_to_the_controller_only_on_straights(run):
    run.rig.g3.d = 0.60  # 0.12 m before the corner: G3's own speed.
    tick(run.rig)
    assert run.rig.g3.cap_hint is None
    run.rig.g3.d = 0.05
    run.rig.link.nav.events = [('corner', 1.5, 1.9, {}), ('destination', 3, 3, {})]
    tick(run.rig)
    assert run.rig.g3.cap_hint == pytest.approx(0.10) and run.limits.v_max == 0.10
    run.rig.g3.task.kind = 'bend'
    tick(run.rig)
    assert run.rig.g3.cap_hint is None and run.limits.v_max == nav.BASE_V
    assert 'next' in run.rig.link.status() and run.rig.link.status()['eta_s'] > 0


def test_a_camera_lane_off_the_map_lane_is_logged(run):
    g3, path = run.rig.g3, run.rig.link.run.path
    s = 0.30
    car = path.at(s)
    odom = compose(inverse(run.live.board_odom), car)
    run.rig.odom[0] = run.live.wheel = odom
    g3.d = s

    def camera(off):
        pts = []
        for k in range(6):
            x, y, yaw = path.at(s + 0.05 * k)
            p = (x - off * math.sin(yaw), y + off * math.cos(yaw), 0.0)
            pts.append(compose(inverse(run.live.board_odom), p)[:2])
        g3.n.seen, g3.n.odom = pts, SimpleNamespace(latest=odom)

    for off, logged in ((0.02, False), (0.07, True)):
        camera(off)
        for _ in range(8):
            run.live.tf_t = run.rig.clock[0] + 0.1
            g3.n.seen_t = run.rig.clock[0] + 0.1
            tick(run.rig)
        assert any('from the map' in x for x in run.logs) == logged
    assert run.rig.link.status()['cam_vs_map_cm'] == pytest.approx(7.0, abs=0.5)
