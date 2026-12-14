"""src/pinky_wall_parking_maneuver/test/test_obstacles.py - obstacles 단위 시험

역할: SAT / 원 / 점 충돌, 위치를 아는 세워 둔 차 상자의 여유를 확인한다.
      (12-13: 퍼크 원 맞춤 시험은 원통 인식을 없애면서 지움)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_obstacles.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도 계산

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from obstacle_helpers import parked_box  # 세워 둔 차 상자
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    ObsParams,  # 파라미터
    Obstacles,  # 장애물 묶음
    obb_circle_overlap,  # 상자-원
    obb_overlap,  # 상자-상자
    points_in_obb,  # 상자-점
    pose_collides,  # 자세 충돌
)

P = ObsParams()  # 기본 파라미터


def test_sat_boxes():
    a = Obb(0.0, 0.0, 0.0, 0.05, 0.05)  # 기준 상자
    edge = 0.05 + 0.05 * math.sqrt(2)  # 45 도 꼭짓점 접촉 거리
    assert obb_overlap(a, Obb(edge - 0.002, 0.0, math.pi / 4, 0.05, 0.05))
    assert not obb_overlap(a, Obb(edge + 0.002, 0.0, math.pi / 4, 0.05, 0.05))
    assert obb_overlap(a, Obb(0.099, 0.0, 0.0, 0.05, 0.05))
    assert not obb_overlap(a, Obb(0.101, 0.0, 0.0, 0.05, 0.05))
    assert not obb_overlap(a, Obb(0.09, 0.09, 0.3, 0.02, 0.02))


def test_circle_and_points():
    a = Obb(0.0, 0.0, 0.5, 0.05, 0.03)  # 회전 상자
    u = np.array([math.cos(0.5), math.sin(0.5)])  # 길이 축
    assert obb_circle_overlap(a, u * 0.069, 0.02)
    assert not obb_circle_overlap(a, u * 0.071, 0.02)
    assert points_in_obb(a, [u * 0.049])
    assert not points_in_obb(a, [u * 0.051, [0.0, 0.2]])
    assert not points_in_obb(a, np.zeros((0, 2)))


def test_parked_box_keeps_the_margin():
    hw = 0.055  # 핑키 반폭
    box = Obstacles(boxes=[parked_box((0.0, 0.0), 0.0, P)])  # 방향 앎
    assert not pose_collides((0.017, hw + 0.075, 0.0), box, P)  # 옆 75 mm
    assert pose_collides((0.017, hw + 0.06, 0.0), box, P)  # 여유 10 mm 안


def test_points_collide_with_margin():
    obs = Obstacles(points=np.array([[0.042 + 0.008, 0.0]]))  # 앞 끝 8 mm 앞
    assert pose_collides((0.0, 0.0, 0.0), obs, P)
    obs = Obstacles(points=np.array([[0.042 + 0.012, 0.0]]))  # 앞 끝 12 mm 앞
    assert not pose_collides((0.0, 0.0, 0.0), obs, P)
