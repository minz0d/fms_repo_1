"""src/pinky_wall_parking_maneuver/test/test_short_gear.py

주행 경로 끝의 짧은 기어 추종 시험 (PathFollower 의 short)

역할: 긴 주차 경로 끝에 붙은 앞보기 거리 (30 mm) 보다 짧은 기어가 방향을 실제로 고치는지 확인한다.
방법: 12-04 시뮬 후진 진입과 같은 칸 (길이 0.230, 앞뒤 핑키) 과 출발 (0.06, -0.061, 0) 으로 plan_slot_parallel
      을 계획하고 단륜차 (dt 0.01 s, 명령 0.05 s 마다, 명령 지연 0 / 0.05 s) 로 추종
      - short 를 안 주면 모든 기어가 p (기존 그대로, T 주차 등 다른 주행), 주면 앞보기보다 짧은 기어만 short
      - 후진 진입: 짧은 기어도 pure pursuit 면 주행 끝 방향이 0.5 deg 넘게 남음 (12-04 시뮬 -1.2 deg 와 같은 쪽),
        짧은 기어를 ALIGN 과 같은 방향 추종 (yaw_len 0.02, 끝 1 mm) 으로 따르면 0.5 deg 안
      - 전진 진입: 나빠지지 않음 (0.5 deg 안)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_short_gear.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 경로 길이
import pytest  # 진입 방향별 시험

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 차량 파라미터
    PathFollower,  # 시험 대상
)
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 이웃 상자
    ObsParams,  # 차체 치수
)
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_area,  # 계획 범위
    plan_slot_parallel,  # 주차 계획
)

CP, OP = CarParams(), ObsParams()
FINE = replace(CP, goal_tol=0.001, yaw_len=0.02)  # 노드의 fine (ALIGN 과 같은 추종)
SLOT = Slot(0.6, -0.2, 0.0, 1)
START = (0.06, -0.061, 0.0)


def plan(entry_gear):
    sp = SlotParams(
        length=0.230,
        keep_lines=True,
        line_margin=0.004,
        tol_x=0.005,
        entry_gear=entry_gear,
    )
    # 앞뒤 이웃 = 핑키 크기 상자 (그때 경로 재현)
    hl = (OP.body_x[1] - OP.body_x[0]) / 2
    hw = OP.body_w
    nbs = [Obb(x, -0.2, 0.0, hl, hw) for x in (0.387, 0.847)]
    return plan_slot_parallel(START, SLOT, nbs, plan_area(START, SLOT, sp), CP, OP, sp)


def length(pts):
    return float(np.hypot(*np.diff(np.asarray(pts)[:, :2], axis=0).T).sum())


def drive(gears, short, lag):
    """Follow gears from START; return the end yaw in the slot (deg)."""
    follow = PathFollower(gears, CP, short)
    (x, y, th) = START
    late = [(0.0, 0.0)] * lag
    cmd = (0.0, 0.0)
    for i in range(100000):
        if i % 5 == 0:
            if follow.done:
                break
            late.append(follow.step((x, y, th)))
            cmd = late.pop(0)
        v, w = cmd
        x, y, th = (
            x + v * 0.01 * math.cos(th),
            y + v * 0.01 * math.sin(th),
            th + w * 0.01,
        )
    return math.degrees(SLOT.to_slot((x, y, th))[2])


@pytest.fixture(scope='module')
def plans():
    return {g: plan(g) for g in (-1, 1)}


def test_short_params_only_for_short_gears(plans):
    gears = plans[-1]
    assert any(
        length(p) < CP.lookahead for p, _ in gears
    )  # 끝에 짧은 기어가 있음 (12-04 시뮬)
    plain, fine = PathFollower(gears, CP), PathFollower(gears, CP, FINE)
    assert all(t.p == CP for t in plain.trackers)  # short 없음 = 기존 그대로
    for (pts, _), t in zip(gears, fine.trackers, strict=False):
        assert t.p == (FINE if length(pts) < CP.lookahead else CP)


@pytest.mark.parametrize('lag', [0, 1])
def test_reverse_entry_end_heading(plans, lag):
    assert abs(drive(plans[-1], None, lag)) > 0.5  # 기존: 짧은 기어 방향을 놓침
    assert abs(drive(plans[-1], FINE, lag)) < 0.5


@pytest.mark.parametrize('lag', [0, 1])
def test_forward_entry_not_worse(plans, lag):
    assert abs(drive(plans[1], FINE, lag)) < 0.5
