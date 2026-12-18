"""src/pinky_wall_parking_maneuver/test/test_search_guard.py

탐색 중 부딪힘 막기 (search_guard) 시험

역할: 라이다 점이 차체 앞 / 칸 쪽 옆에 gap 안이면 멈춤 문장, 반대쪽 옆·먼 점·자기 몸 안 점·한 점 잡음은 안 멈춤.
      로봇이 돌아 있어도 로봇 좌표로 봄. 12-07 확인 시험 (A·C -> B) 처럼 칸 쪽으로 들어가며 이웃 핑키에 닿기 전 멈춤
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_search_guard.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 치수
from pinky_wall_parking_maneuver.search_guard import guard_hit  # 시험 대상

OP = ObsParams()  # 앞 끝 x 0.042, 반폭 0.055
POSE = (0.0, 0.0, 0.0)


def two(x, y):
    """Return two lidar points 2 mm apart around (x, y)."""
    return [(x, y), (x + 0.002, y)]


def test_front_close_stops():
    hit = guard_hit(two(0.042 + 0.02, 0.0), POSE, OP, 1)
    assert hit and 'front' in hit


def test_front_far_passes():
    assert guard_hit(two(0.042 + 0.05, 0.0), POSE, OP, 1) is None


def test_slot_side_close_stops():
    hit = guard_hit(two(0.0, -0.055 - 0.02), POSE, OP, 1)  # 칸 = 오른쪽 (y -)
    assert hit and 'slot side' in hit


def test_other_side_passes():
    assert guard_hit(two(0.0, 0.055 + 0.02), POSE, OP, 1) is None  # 차로 쪽 옆
    assert guard_hit(two(0.0, -0.055 - 0.02), POSE, OP, 0) is None  # side 0 = 옆 안 봄


def test_single_point_and_own_body_pass():
    assert guard_hit([(0.06, 0.0)], POSE, OP, 1) is None  # 한 점 = 잡음
    assert guard_hit(two(0.0, -0.03), POSE, OP, 1) is None  # 차체 안 (자기 몸)
    assert guard_hit([], POSE, OP, 1) is None


def test_rotated_robot():
    pose = (1.0, 2.0, math.radians(90))  # +y 로 진행, 오른쪽 = +x
    assert guard_hit(two(1.0 + 0.07, 2.0), pose, OP, 1)  # 오른쪽 옆 15 mm
    assert guard_hit([(1.0, 2.06), (1.0, 2.062)], pose, OP, 1)  # 앞 18~20 mm


def test_driving_into_neighbor_stops_before_contact():
    """Robot heads 10 deg into the slot side; the neighbor's near edge is 0.12 m ahead,
    0.08 m right.
    """
    edge = [
        (0.12 + 0.002 * k, -0.08) for k in range(30)
    ]  # 이웃 핑키 옆면 (라이다 높이)
    x, y, yaw, stop = 0.0, 0.0, math.radians(-10), None
    for _ in range(200):  # 30 mm/s, 스캔 0.1 s
        if guard_hit(edge, (x, y, yaw), OP, 1):
            stop = (x, y)
            break
        x, y = x + 0.003 * math.cos(yaw), y + 0.003 * math.sin(yaw)
    assert stop is not None
    c, s = math.cos(yaw), math.sin(yaw)
    gaps = []
    for px, py in edge:  # 멈춘 자리에서 차체 밖 거리
        lx = (px - stop[0]) * c + (py - stop[1]) * s
        ly = -(px - stop[0]) * s + (py - stop[1]) * c
        dx, dy = max(0.0, lx - 0.042, -0.076 - lx), max(0.0, abs(ly) - 0.055)
        gaps.append(math.hypot(dx, dy))
    assert min(gaps) > 0.0  # 닿기 전


def test_clearance():
    from pinky_wall_parking_maneuver.search_guard import clearance

    assert clearance([], POSE, OP, 1) == math.inf
    assert abs(clearance([(0.042 + 0.045, 0.01)], POSE, OP, 1) - 0.045) < 1e-9  # 앞
    assert (
        abs(clearance([(0.0, -0.055 - 0.039)], POSE, OP, 1) - 0.039) < 1e-9
    )  # 칸 쪽 옆
    assert (
        clearance([(0.0, 0.055 + 0.039)], POSE, OP, 1) == math.inf
    )  # 차로 쪽 옆은 안 봄
