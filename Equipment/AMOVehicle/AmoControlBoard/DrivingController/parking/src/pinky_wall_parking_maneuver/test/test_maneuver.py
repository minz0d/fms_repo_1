"""src/pinky_wall_parking_maneuver/test/test_maneuver.py - car_path 단위 시험

역할: 차량식 경로 추종 정확도, 차량 조건 (|w| <= |v| / R, 제자리 회전 없음) 을 확인
방법: 단륜차 모델 (x' = v cos, y' = v sin, yaw' = w) 을 dt 0.05 s 로 적분해 닫힌 고리로 돌린다.
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_maneuver.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도 계산

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 시험 틀

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 차량 파라미터
    PathFollower,  # 경로 추종
    plan,  # 경로 계획
    wrap,  # 각도 정리
)

# ==================================================================================
# 시험 설정
# ==================================================================================
CP = CarParams()
DT = 0.05  # 적분 주기 (s)
SLOT = (0.5, -0.45, math.pi / 2)  # 칸 입구 (바깥 = +y), 녹화 t_pass_lat500
GOAL = (SLOT[0], SLOT[1] + 0.29, SLOT[2])  # 정렬 자세 (입구에서 바깥 0.29 m)
POS_TOL = 5.0  # 도착 위치 허용 (mm)
YAW_TOL = 1.5  # 도착 방향 허용 (deg)


def run(step, pose, steps=4000):
    """닫힌 고리. step(pose, i) -> (v, w). 반환: 마지막 자세, |w| R / |v| 최댓값, 제자리 회전 여부."""
    x, y, th = pose
    worst, spin = 0.0, False
    for i in range(steps):
        out = step((x, y, th), i)
        if out is None:
            break
        v, w = out
        if abs(v) > 1e-9:
            worst = max(worst, abs(w) * CP.turn_radius / abs(v))
        elif abs(w) > 1e-9:
            spin = True
        x, y, th = x + v * math.cos(th) * DT, y + v * math.sin(th) * DT, th + w * DT
    return (x, y, th), worst, spin


def err(pose, goal):
    return (
        1000 * math.dist(pose[:2], goal[:2]),
        abs(math.degrees(wrap(pose[2] - goal[2]))),
    )


# ==================================================================================
# 차량식 경로 추종
# ==================================================================================
@pytest.mark.parametrize(
    'start',
    [
        (0.60, 0.0, 0.0),
        (0.50, 0.0, 0.0),
        (0.30, 0.0, 0.0),
        (0.60, 0.02, 0.1),
        (0.75, 0.0, 0.0),
    ],
)
def test_follow_to_stage(start):
    f = PathFollower(plan(start, GOAL, CP), CP)
    pose, worst, spin = run(lambda p, i: None if f.done else f.step(p), start)
    pos, yaw = err(pose, GOAL)
    assert f.done and pos < POS_TOL and yaw < YAW_TOL, (pos, yaw)
    assert worst <= 1.0 + 1e-6 and not spin  # 차량 조건


def test_plan_gears():
    gears = plan((0.65, 0.0, 0.0), GOAL, CP)
    assert gears[-1][1] == -1  # 마지막은 후진 (뒤가 칸으로)
    assert all(d in (1, -1) for _, d in gears)
