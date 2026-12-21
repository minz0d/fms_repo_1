"""src/pinky_wall_parking_maneuver/test/test_lane_approach.py

선 보기 전 칸 쪽으로 다가가기 (LaneKeep approach) 시험

역할: 12-07 실물 실패 (B·C 이웃 -> A, 출발이 선에서 멀고 앞이 바깥으로 벌어짐 -> 출발 방향 유지로 멀어지며 칸 A 를 못 봄)
      를 막는 동작 확인. 로봇 = 단륜차 (dt 0.05 s, 오차 없음), 0.03 m/s, 출발 기준 좌표 (칸 = 오른쪽, side 1).
      - side 0 (기본) 이면 예전처럼 출발 방향 유지
      - 선을 보기 전에는 칸 쪽으로 approach_deg 기운 방향으로 모임, 옆 approach_max 에서 출발 방향으로
      - 차선을 보면 차선에서 offset 거리로 모임
      (12-13: 이웃 핑키 원통 줄 (set_row) 따라가기는 원통 인식을 없애면서 지움)
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_lane_approach.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 시험 대상

# 속도, 이득, 주기
V = 0.03
K_YAW = 1.5
DT = 0.05


def drive(keep, dist=0.9, pose=(0.0, 0.0, 0.0)):
    """Drive a unicycle with keep.turn for dist (m); return the final pose."""
    x, y, th = pose
    for _ in range(int(dist / V / DT)):
        w = keep.turn((x, y, th))
        x, y, th = x + V * DT * math.cos(th), y + V * DT * math.sin(th), th + w * DT
    return x, y, th


def test_default_holds_start_heading():
    assert LaneKeep(V, K_YAW).turn((0.0, 0.0, 0.0)) == 0.0


def test_tilts_toward_slot_without_row():
    keep = LaneKeep(V, K_YAW, side=1, approach_deg=10.0)
    assert keep.turn((0.0, 0.0, 0.0)) == pytest.approx(
        -K_YAW * math.radians(10.0)
    )  # 오른쪽 (칸 쪽) 으로
    assert math.degrees(drive(keep, 0.3)[2]) == pytest.approx(-10.0, abs=0.5)
    left = LaneKeep(V, K_YAW, side=-1, approach_deg=10.0)
    assert left.turn((0.0, 0.0, 0.0)) > 0.0  # 칸이 왼쪽이면 왼쪽으로


def test_lane_line_is_followed():
    keep = LaneKeep(V, K_YAW, side=1, approach_deg=10.0)
    keep.update([(0.0, -0.140, 0.2, 1.0)], (0.0, 0.0, 0.0))  # 차선 y -0.140
    x, y, th = drive(keep)
    assert y == pytest.approx(-(0.140 - keep.offset), abs=0.004)


def test_tilt_stops_at_side_limit():
    keep = LaneKeep(
        V, K_YAW, side=1, approach_deg=10.0, approach_max=0.15
    )  # 선이 안 보임
    x, y, th = drive(keep, dist=2.0)
    assert (
        -0.17 < y < -0.14 and abs(math.degrees(th)) < 1.0
    )  # 옆 0.15 m 에서 출발 방향으로
