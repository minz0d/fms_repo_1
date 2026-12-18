"""src/pinky_wall_parking_maneuver/test/test_lot_gentle.py - 가장 완만한 줄 옮김 길 단위 시험

역할: lot_gentle.gentle 이 최단 경로 (forward) 와 같은 목표에 전진만으로 닿으면서 더 큰 반경으로 꺾는지,
      똑바로 앞이면 같은 길, 못 닿는 목표면 None 인지 확인한다.
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_gentle.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 곡률
import pytest  # 목표별

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 시험 대상
from pinky_wall_parking_maneuver.lot_route import forward  # 최단 경로

CP = CarParams()
START = (1.0, 2.0, 0.5)  # 지도와 다른 출발 (odom)


def at(x, y, a):
    """Return the odom pose x ahead, y left, a turned from START."""
    c, s = np.cos(START[2]), np.sin(START[2])
    return START[0] + c * x - s * y, START[1] + s * x + c * y, START[2] + a


def curvature(gears):
    pts = np.vstack([g for g, _ in gears])
    return float(np.max(np.abs(np.diff(np.unwrap(pts[:, 2]))) / CP.step))


@pytest.mark.parametrize(
    'goal', [(0.37, 0.11, 0.0), (0.37, -0.11, 0.0), (0.5, 0.2, 0.0)]
)
def test_side_step_turns_wider_to_the_same_goal(goal):
    short, wide = forward(START, at(*goal), CP), gentle(START, at(*goal), CP)
    assert wide and all(d == 1 for _, d in wide)
    assert np.allclose(wide[-1][0][-1], short[-1][0][-1], atol=1e-6)  # 같은 끝
    assert curvature(wide) < 0.9 * curvature(short)
    assert curvature(wide) <= 1.0 / (CP.turn_radius * CP.plan_margin) + 1e-6


def test_straight_ahead_is_the_same_path():
    goal = at(0.3, 0.0, 0.0)
    assert len(gentle(START, goal, CP)) == len(forward(START, goal, CP)) == 1


def test_unreachable_goal_is_none():
    assert gentle(START, at(0.05, 0.2, 0.0), CP) is None  # 옆 0.2 m 를 0.05 m 안에
