"""src/pinky_wall_parking_maneuver/test/test_row_end.py

칸 탐색 줄 끝 판정 (row_end, LineMap.clear_ahead) 시험

역할: 선 지도 격자 (보인 횟수, 선으로 보인 횟수) 를 직접 칠해, 차선 쪽 선 (y -0.140, x 0.255 ~ 끝) 의 끝을 알아보는지 확인.
      - 선 끝 너머 바닥을 tol_l 이상 봤고 로봇이 s1 - far + 칸 반 길이를 지났으면 줄 끝 (문장)
      - 로봇이 아직 그 앞이면 / 끝 너머를 못 봤으면 (카메라가 아직 안 봄) / 선이 계속 보이면 아님 (None)
      - 선 끝 너머가 지도 밖이면 못 본 것 (아님)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_row_end.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 격자

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 칸 규격
from pinky_wall_parking_maneuver.row_end import row_end  # 시험 대상
from pinky_wall_parking_vision.line_map import LineMap  # 선 지도

FP, LANE_Y, X0 = FusionParams(), -0.140, 0.255  # 차선 쪽 선 y, 시작 x


def paint(line_end, seen_to):
    """Return a LineMap with floor seen 3 times up to x seen_to and the lane line drawn
    up to x line_end.
    """
    lm = LineMap()
    x0, _, y0, _ = lm.mp.bounds
    col = lambda x: int(round((x - x0) / lm.lp.res))  # noqa: E731
    row = lambda y: int(round((y - y0) / lm.lp.res))  # noqa: E731
    lm.seen[row(-0.30) : row(0.10), col(0.0) : col(seen_to)] = 3
    lm.hit[row(LANE_Y - 0.005) : row(LANE_Y + 0.005), col(X0) : col(line_end)] = (
        3  # 선 폭 10 mm
    )
    return lm


def run(line_end, seen_to, robot_x):
    lm = paint(line_end, seen_to)
    return row_end(lm.lines(), (robot_x, 0.0, 0.0), FP, lm), lm


def reach(lm, line_end):
    return line_end - lm.lp.far + FP.length / 2  # 이 위치부터 줄 끝


def test_end_seen_and_passed():
    lm = paint(0.945, 1.05)
    text, _ = run(0.945, 1.05, reach(lm, 0.945) + 0.01)
    assert text and text.startswith('row end') and '(0.94' in text


def test_not_yet_passed():
    lm = paint(0.945, 1.05)
    assert run(0.945, 1.05, reach(lm, 0.945) - 0.02)[0] is None


def test_floor_past_end_not_seen():
    lm = paint(0.945, 0.96)  # 끝 너머 15 mm 만 봄 (< tol_l)
    assert run(0.945, 0.96, reach(lm, 0.945) + 0.05)[0] is None


def test_line_continues():
    assert run(1.30, 1.30, 0.9)[0] is None  # 보인 끝까지 선 = 끝 아님


def test_clear_ahead_outside_map_is_not_seen():
    lm = paint(0.945, 1.05)
    x1 = lm.mp.bounds[1]
    assert not lm.clear_ahead(
        np.array([x1 - 0.01, LANE_Y]), np.array([1.0, 0.0]), FP.tol_l
    )
    assert lm.clear_ahead(np.array([0.95, LANE_Y]), np.array([1.0, 0.0]), FP.tol_l)
