"""src/pinky_wall_parking_maneuver/test/test_guard_swept.py - guard_swept 단위 시험

도는 동안 차체 자리

역할: 지도 길 앞 감시 (lot_guard) 에 더한 판정을 핑키 차체 값 (ObsParams) 으로 본다.
      - swept_hit: 최대 곡률 (R 0.15 m) 로 왼쪽으로 돌면 뒤 오른쪽 모서리가 옆으로 약 11 mm 나감 -> 그 자리의
        점 = 멈춤 (앞 상자만 보는 guard_hit 는 못 봄). 똑바로 갈 때와 서 있을 때는 같은 점에 안 멈춤.
        지금 차체 안 점 (자기 몸) 은 안 셈
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_guard_swept.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.guard_swept import swept_hit  # 시험 대상
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 크기
from pinky_wall_parking_maneuver.search_guard import guard_hit  # 앞 상자

OP = ObsParams()
GAP, WIDE = 0.03, OP.margin  # 앞 감시 거리, 앞 상자 옆 여유
POSE = (1.0, 2.0, 0.5)  # 아무 자세 (odom)
REAR_RIGHT = [(-0.03, -0.060), (-0.03, -0.061)]  # 로봇 좌표: 뒤 오른쪽 옆 5~6 mm


def world(pts, pose=POSE):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.array(
        [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in pts]
    )


def test_turn_sweeps_the_rear_corner_out():
    pts = world(REAR_RIGHT)
    assert guard_hit(pts, POSE, OP, 0, GAP, side_gap=WIDE) is None
    assert swept_hit(pts, POSE, OP, 0.06, 0.06 / 0.15, GAP)  # 왼쪽 최대 곡률
    assert swept_hit(pts, POSE, OP, 0.06, 0.0, GAP) is None  # 똑바로
    assert swept_hit(pts, POSE, OP, 0.0, 0.0, GAP) is None  # 서 있음


def test_own_body_points_do_not_count():
    pts = world([(0.0, -0.05), (0.01, -0.05)])  # 차체 안
    assert swept_hit(pts, POSE, OP, 0.06, 0.4, GAP) is None
