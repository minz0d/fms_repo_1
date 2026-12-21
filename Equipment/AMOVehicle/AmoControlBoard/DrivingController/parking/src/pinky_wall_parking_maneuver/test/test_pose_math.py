"""src/pinky_wall_parking_maneuver/test/test_pose_math.py

pose_math 단위 시험 (scan_points, 자세 도구)

역할: 근거리 보정 (REAL_NEAR) 이 perception line_extraction 과 같게 들어가는지, 시뮬 실물 특성 (scan_model) 을
      되돌리는지 확인한다.
      relative = compose 의 역, pose_at = 메시지 시각의 odom (기록 보간, 방향은 +-pi 를 넘어도 이어짐,
      기록보다 오래된 시각이면 최신 값), stamp = header 시각 (초).
방법: LaserScan 대신 같은 필드를 가진 SimpleNamespace 를 씀.
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_pose_math.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from types import SimpleNamespace  # 가짜 LaserScan

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    pose_at,  # 시험 대상
    relative,  # 시험 대상
    scan_points,  # 시험 대상
    stamp,  # 시험 대상
)
from pinky_wall_parking_perception.line_extraction import (
    REAL_NEAR,  # 실물 근거리 보정표
    scan_to_points,  # 기준 구현
)
from pinky_wall_parking_sim.scan_model import (
    ScanModel,  # 특성 값
    apply,  # 시뮬 실물 특성
)

ONE_DEG = math.radians(1.0)  # 스캔 간격 기본값


def scan(ranges, angle_min=0.0, inc=ONE_DEG):
    return SimpleNamespace(
        ranges=list(ranges),
        angle_min=angle_min,
        angle_increment=inc,
        range_min=0.02,
        range_max=12.0,
    )


def test_near_off_is_unchanged():
    r = [0.055, 0.07, 0.2, float('inf')]
    pts = scan_points(scan(r), (0.0, 0.0, 0.0))
    assert len(pts) == 3 and math.isclose(pts[0][0], 0.055)


def test_near_matches_line_extraction():
    r = np.array([0.055, 0.065, 0.072, 0.088, 0.10, 0.3])
    msg = scan(r, inc=0.0)  # 모두 x 축 방향
    ours = scan_points(msg, (0.0, 0.0, 0.0), REAL_NEAR)
    ref = scan_to_points(r, 0.0, 0.0, 0.02, 12.0, near=REAL_NEAR)
    ref = ref[np.isfinite(ref[:, 0])]
    assert np.allclose(ours, ref)


def test_undoes_sim_real_c1():
    d = 0.30  # 앞 벽 x = 0.30
    a = np.radians(np.arange(-40, 41))
    m = ScanModel(sigma=0.0)  # 잡음만 끔
    r, amin = apply(
        d / np.cos(a), float(a[0]), math.radians(1.0), m, np.random.default_rng(0)
    )
    yaw = math.radians(m.yaw_offset_deg)  # 노드: tf yaw + offset
    pts = scan_points(
        scan(r, amin), compose((0.0, 0.0, 0.0), (0.0, 0.0, yaw)), REAL_NEAR
    )
    assert np.allclose(pts[:, 0], d, atol=1e-9)  # 보정하면 정답 벽


def test_relative_is_inverse_of_compose():
    a, b = (1.2, -0.3, math.radians(40)), (0.35, -0.17, math.radians(-5))
    assert np.allclose(relative(a, compose(a, b)), b) and np.allclose(
        compose(a, relative(a, b)), b
    )
    assert np.allclose(relative(a, a), (0.0, 0.0, 0.0))


def test_pose_at_message_time():
    hist = [
        (10.0 + 0.1 * i, 0.003 * i, 0.0, math.pi - 0.02 + 0.01 * i) for i in range(50)
    ]  # 0.03 m/s, 방향이 pi 를 넘음
    hist = [(t, x, y, math.remainder(yaw, 2 * math.pi)) for t, x, y, yaw in hist]
    x, y, yaw = pose_at(hist, 12.05, hist[-1][1:])  # 3 s 늦게 온 영상의 시각
    assert math.isclose(x, 0.03 * 2.05, abs_tol=1e-9) and y == 0.0
    assert math.isclose(
        math.remainder(yaw - (math.pi - 0.02 + 0.205), 2 * math.pi), 0.0, abs_tol=1e-9
    )
    assert pose_at(hist, 5.0, (9.0, 9.0, 9.0)) == (
        9.0,
        9.0,
        9.0,
    )  # 기록보다 오래됨 -> 최신 값
    assert pose_at(hist[:1], 10.0, (9.0, 9.0, 9.0)) == (
        9.0,
        9.0,
        9.0,
    )  # 기록 한 개 -> 최신 값
    assert np.allclose(pose_at(hist, 99.0, None)[:2], hist[-1][1:3])  # 기록 뒤 -> 끝 값


def test_stamp_seconds():
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=500000000))
    )
    assert stamp(msg) == 12.5
