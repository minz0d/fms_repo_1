"""Odometry fusion core: PYTHONPATH=. python3 -m pytest -q test_odom_fusion.py"""

import math

import odom_fusion
from odom_fusion import Fusion

DT = 0.05


def drive(f, n, v, w_true, slip=1.0, gyro=1.0, bias=0.0, t0=0.0, pose=None):
    """n wheel messages; the wheel over-reports the turn by `slip`."""
    x, y, yaw = pose or (0.0, 0.0, 0.0)
    t = t0
    for _ in range(n):
        t += DT
        f.gyro(gyro * w_true + bias, t)
        yaw_w = yaw + slip * w_true * DT
        x += v * DT * math.cos(yaw + 0.5 * slip * w_true * DT)
        y += v * DT * math.sin(yaw + 0.5 * slip * w_true * DT)
        yaw = yaw_w
        f.wheel((x, y, yaw), t)
    return t, (x, y, yaw)


def test_without_a_gyro_the_wheel_pose_is_kept():
    f = Fusion()
    t, pose = drive(f, 1, 0.0, 0.0)
    f.gz = None
    x = y = yaw = 0.0
    for k in range(40):
        yaw += 0.4 * DT
        x += 0.06 * DT * math.cos(yaw)
        y += 0.06 * DT * math.sin(yaw)
        f.wheel((x, y, yaw), t + (k + 1) * DT)
    assert abs(f.pose[2] - yaw) < 1e-6
    assert math.dist(f.pose[:2], (x, y)) < 0.002


def test_a_wheel_that_overturns_in_a_bend_is_corrected_by_the_gyro():
    f = Fusion()
    t, pose = drive(f, 30, 0.0, 0.0, bias=0.01)  # At rest: the bias is learnt.
    t, pose = drive(f, 40, 0.06, 0.5, t0=t, pose=pose)  # First turns: sign.
    assert f.sign == 1
    start = f.pose[2]
    t, pose = drive(f, 60, 0.06, 0.5, slip=1.3, bias=0.01, t0=t, pose=pose)
    true_turn = 0.5 * 60 * DT  # 1.5 rad.
    fused = math.remainder(f.pose[2] - start, math.tau)
    assert abs(fused - true_turn) < math.radians(6)  # Wheel alone: 26 deg over.


def test_a_reversed_gyro_is_learnt_and_used():
    f = Fusion()
    drive(f, 40, 0.06, 0.5, gyro=-1.0)
    assert f.sign == -1
    assert f.gyro_rate(f.t) is not None and f.gyro_rate(f.t) > 0


def test_a_gyro_that_disagrees_is_not_used():
    f = Fusion()
    t = 0.0
    for k in range(60):
        t += DT
        f.gyro(0.5 if k % 2 else -0.5, t)
        f.wheel((0.003 * k, 0.0, 0.4 * k * DT), t)
    assert f.sign == 0 and f.gyro_rate(t) is None


def test_at_rest_the_heading_does_not_creep():
    f = Fusion()
    drive(f, 100, 0.0, 0.0, bias=0.03)
    assert f.pose[2] == 0.0
    assert abs(f.bias - 0.03) < 0.005


def test_realign_puts_the_pose_back_on_the_wheel_and_reports_the_difference():
    f = Fusion()
    t, pose = drive(f, 40, 0.06, 0.5)
    t, pose = drive(f, 60, 0.06, 0.5, slip=1.3, t0=t, pose=pose)
    t, pose = drive(f, 20, 0.0, 0.0, t0=t, pose=pose)
    assert f.at_rest(t)
    d, a = f.realign()
    assert abs(a) > math.radians(10)
    assert f.pose == pose
    assert 'idle' in odom_fusion.REALIGN_STATES
