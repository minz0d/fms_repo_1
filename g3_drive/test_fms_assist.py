"""AMCL assists: PYTHONPATH=.:runtime/basic_drive:maps python3 -m pytest -q
test_fms_assist.py (uses the stand-in controller of test_fms_link.py)."""

import math
from types import SimpleNamespace

import fms_assist
import pytest
from amode_drive.geometry import compose, inverse
from test_fms_link import rig, start, tick  # noqa: F401  (rig is a fixture)


@pytest.fixture
def car(rig):  # noqa: F811
    """S8 -> S2 running; the AMCL fix agrees with the run's frame."""
    start(rig, 'S8', 'S2')
    tick(rig)
    tick(rig)
    rig.link.corners = rig.link.gaps = []  # Tested in test_fms_link.py; run default.
    live = fms_assist.LivePose()
    live.board_odom, live.std_xy, live.std_yaw = rig.link.board, 0.01, 0.02
    logs = []
    rig.link.assist = fms_assist.Assist(rig.link, live, logs.append, True, True)

    def place(s, off=0.0, head=0.0, fresh=True):
        x, y, yaw = rig.link.run.path.at(s)
        x, y = x - off * math.sin(yaw), y + off * math.cos(yaw)
        odom = compose(inverse(live.board_odom), (x, y, yaw + head))
        rig.odom[0] = live.wheel = odom
        live.tf_t = rig.clock[0] + 0.1 if fresh else -math.inf
        rig.g3.d = s

    return SimpleNamespace(rig=rig, live=live, logs=logs, place=place)


def test_the_lane_offset_is_reported_and_logged_before_a_corner(car):
    car.place(0.45, off=0.021)
    tick(car.rig)
    assert car.rig.link.status()['lane_off_cm'] == pytest.approx(2.1, abs=0.2)
    assert any('corner 1 in 0.27 m' in line for line in car.logs)


def test_pure_pursuit_drives_only_while_the_camera_has_no_lane(car):
    car.place(0.9)
    assert tick(car.rig).state == 'G3'
    car.rig.g3.out_state = 'vision_wait'
    out = tick(car.rig)
    assert out.state == 'fms_rpp' and out.v > 0
    car.rig.g3.out_state = 'G3'  # The camera has the lane again.
    assert tick(car.rig).state == 'G3'
    assert any('rpp off' in line for line in car.logs)


def drive_blind(car, s, off, head, dt=0.05):
    """Integrate the commands from s; returns (worst offset, distance driven)."""
    car.place(s, off, head)
    car.rig.g3.out_state = 'vision_wait'
    path, frame = car.rig.link.run.path, car.live.board_odom
    worst = driven = 0.0
    for _ in range(400):
        out = tick(car.rig, dt)
        if out.state != 'fms_rpp':
            break
        x, y, yaw = car.rig.odom[0]
        step = out.v * dt
        odom = (
            x + step * math.cos(yaw + out.w * dt / 2),
            y + step * math.sin(yaw + out.w * dt / 2),
            yaw + out.w * dt,
        )
        car.rig.odom[0] = car.live.wheel = odom
        car.live.tf_t = car.rig.clock[0] + 0.1
        driven += step
        _, o = path.project(compose(frame, odom)[:2], s - 0.2, s + 1.0)
        worst = max(worst, abs(o)) if driven > 0.15 else worst
    return worst, driven


def test_through_a_blind_corner_it_follows_the_lane_centre(car):
    worst, driven = drive_blind(car, 0.75, off=0.02, head=math.radians(-6))
    assert worst < 0.015  # Settled within 15 cm, then within 1.5 cm of the curve.
    assert driven == pytest.approx(fms_assist.RPP_MAX_M, abs=0.02)  # Then G3 waits.


def test_no_pure_pursuit_without_a_settled_fix_or_far_off_the_path(car):
    car.rig.g3.out_state = 'vision_wait'
    car.live.std_xy = 0.08
    car.place(0.9)
    assert tick(car.rig).state == 'vision_wait'
    car.live.std_xy = 0.01
    car.place(0.9, off=0.12)
    assert tick(car.rig).state == 'vision_wait'
    car.place(0.9, fresh=False)
    assert tick(car.rig).state == 'vision_wait'


def test_no_pure_pursuit_toward_a_junction(rig):  # noqa: F811
    start(rig, 'S1', 'S3')
    tick(rig)
    tick(rig)
    live = fms_assist.LivePose()
    live.board_odom, live.std_xy, live.std_yaw = rig.link.board, 0.01, 0.02
    rig.link.assist = fms_assist.Assist(rig.link, live, print, True, False)
    s = 3.8  # 0.27 m before the junction.
    rig.odom[0] = live.wheel = compose(
        inverse(live.board_odom), rig.link.run.path.at(s)
    )
    live.tf_t, rig.g3.d, rig.g3.out_state = rig.clock[0] + 0.1, s, 'vision_wait'
    rig.link.corners = rig.link.gaps = []
    assert tick(rig).state == 'vision_wait'


def test_before_a_corner_a_car_off_centre_is_steered_back(car):
    car.place(0.50, off=0.04)
    out = tick(car.rig)
    assert out.state == 'fms_entry' and out.w < 0  # Off to the left: steer right.
    car.place(0.55, off=0.01)
    assert tick(car.rig).state == 'G3'  # Back within half the limit.
    car.place(0.20, off=0.04)
    assert tick(car.rig).state == 'G3'  # Not near a corner.


def test_the_start_waits_for_a_settled_fix(car, monkeypatch):
    monkeypatch.setattr(fms_assist, 'START_CHECK', True)
    car.place(0.0)
    car.live.std_xy = 0.09
    assert 'not fresh or settled' in car.rig.link.assist.start_refusal()
    car.live.std_xy = 0.01
    assert car.rig.link.assist.start_refusal() == ''


def test_a_car_held_at_a_signal_is_never_moved(car):
    car.place(0.50, off=0.04)  # Would be an entry correction.
    for state in ('signal_wait', 'signal_need_line', 'line'):
        car.rig.g3.out_state = state
        assert tick(car.rig).state == state
    car.rig.g3.out_state = 'G3'
    assert tick(car.rig).state == 'fms_entry'
