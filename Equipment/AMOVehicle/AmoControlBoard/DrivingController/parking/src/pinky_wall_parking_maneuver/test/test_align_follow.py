"""src/pinky_wall_parking_maneuver/test/test_align_follow.py

자세 맞춤 경로의 방향 추종 시험 (car_path 의 yaw_len)

역할: 칸 안 마무리 정렬 (plan_align, 12~19 mm 짜리 짧은 왕복) 을 추종했을 때 방향이 실제로 고쳐지는지 확인한다.
방법: 실물 1호기의 주행 끝 자세 (12-03: 앞뒤 +2.9 mm, 옆 +0.1 mm, 방향 +1.85 deg / +2.9, +0.2, +2.31 deg)
      에서 시작해 주차 노드처럼 정렬 계획 -> 추종 (끝 판정 1 mm) 을 최대 3 번 되풀이. 단륜차 모델 (dt 0.05 s, 오차 없음)
      - pure pursuit (yaw_len 0, 기본값): 앞보기 거리 (30 mm) 보다 짧은 경로라 회전을 거의 명령하지 않음 -> 3 번
        뒤에도 방향 1 deg 밖, 뒤로 10 mm 쯤 밀림 (실물 로그와 같은 모습: 1.53 / 1.33 / 1.50 deg, -2.5 / -6.9
        / -10.3 mm)
      - 방향 추종 (yaw_len 0.02): 한 번에 허용 범위 (방향 1 deg, 옆 4 mm) 안, 밀림 5 mm 안
      - 회전이 8 % 덜 나오고 명령이 0.1 s 늦어도 2 번 안에 범위 안
      - 속도가 서서히 붙는 로봇 (명령 0.1 s 늦음 + 1 차 지연 0.08 s, 실물 12-03 18:24 녹화에 맞춘 값) 도 한 번에 범위
        안. 방향 전환 지점을 지나쳐도 겹친 점에서 곡률이 0 이 되지 않아야 함 (실물: -1.72 -> +1.24 -> -1.82 deg 로 오감)
      - 차량 조건: 늘 |w| <= |v| / R, v = 0 이면 w = 0 (제자리 회전 없음)
      - 주행 끝 자세가 연석 선을 넘어 있어도 (시뮬 12-03: 방향 +4.12 deg, 뒤 모서리가 0.6 mm 넘음) 정렬 경로가 나오고,
        그 경로는 선을 더 넘지 않음. 이웃 차와 겹친 자세는 경로 없음 (slot_free.free_lines)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_align_follow.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 시작 자세별 시험

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 차량 파라미터
    PathFollower,  # 시험 대상
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 치수
from pinky_wall_parking_maneuver.slot_lines import side_overshoot  # 연석 선 넘은 깊이
from pinky_wall_parking_maneuver.slot_neighbors import neighbor_boxes  # 이웃 차 상자
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_align,  # 정렬 계획
)

CP, OP = CarParams(), ObsParams()
SLOT = Slot(0.0, 0.0, 0.0, 1)
SP = SlotParams(
    length=0.240, width=0.130, entry_gear=1, keep_lines=True
)  # 실물 칸 (탐색이 잰 크기)
OFF = (OP.body_x[0] + OP.body_x[1]) / 2  # 차체 중심 x (base 기준)
REAL = [(2.9, 0.1, 1.85), (2.9, 0.2, 2.31)]  # 실물 주행 끝 (앞뒤 mm, 옆 mm, 방향 deg)
SWING = [(2.3, 0.0, -1.72), (7.9, -0.2, 1.24)]  # 실물에서 오가던 자세 (12-03 18:24)


def align(start, yaw_len, gain=1.0, lag=0, tau=0.0):
    """Return (passes, (x mm, y mm, yaw deg) of the body center in the slot, worst |w| R
    / |v|, turned in place).
    """
    pose = SLOT.to_world(
        (start[0] / 1000 - OFF, start[1] / 1000, math.radians(start[2]))
    )
    worst, spun = 0.0, False
    for done in range(4):
        fix = plan_align(pose, SLOT, [], CP, OP, SP)
        if not fix or done == 3:
            break
        follow = PathFollower(fix, replace(CP, goal_tol=0.001, yaw_len=yaw_len))
        (x, y, th), late = pose, [(0.0, 0.0)] * lag  # 명령 지연 (주기 수)
        va, wa, a = 0.0, 0.0, 0.05 / (tau + 0.05)  # 실제 속도, 1 차 지연 계수
        for _ in range(4000):
            if follow.done:
                break
            late.append(follow.step((x, y, th)))
            v, w = late.pop(0)
            spun = spun or (v == 0.0 and w != 0.0)
            worst = max(worst, abs(w) * CP.turn_radius / abs(v)) if v else worst
            va, wa = (
                va + a * (v - va),
                wa + a * (w * gain - wa),
            )  # 회전이 덜 나오는 바퀴, 서서히 붙는 속도
            th += wa * 0.05
            x, y = x + va * math.cos(th) * 0.05, y + va * math.sin(th) * 0.05
        pose = (x, y, th)
    x, y, a = SLOT.to_slot(pose)
    return done, ((x + OFF) * 1000, y * 1000, math.degrees(a)), worst, spun


def test_pure_pursuit_is_the_default():
    assert CP.yaw_len == 0.0  # 다른 주행 (T 주차, 주차 주행) 은 그대로


@pytest.mark.parametrize('start', REAL)
def test_pure_pursuit_cannot_fix_the_heading(start):
    passes, (x, _, yaw), _, _ = align(start, 0.0)
    assert (
        passes == 3 and abs(yaw) > 1.0 and x < -9.0
    )  # 3 번 뒤에도 방향 그대로, 뒤로 밀림 (실물과 같음)


@pytest.mark.parametrize('start', REAL + [(-3.0, 0.5, -2.0)])
def test_heading_follow_aligns_in_one_pass(start):
    passes, (x, y, yaw), worst, spun = align(start, 0.02)
    assert (
        passes == 1 and abs(yaw) <= 1.0 and abs(y) <= 4.0 and abs(x - start[0]) <= 7.5
    )
    assert worst <= 1.0 + 1e-9 and not spun  # 차량 조건


@pytest.mark.parametrize('start', REAL)
def test_heading_follow_with_weak_turning_and_delay(start):
    passes, (x, y, yaw), worst, spun = align(start, 0.02, gain=0.92, lag=2)
    assert passes <= 2 and abs(yaw) <= 1.0 and abs(y) <= 4.0 and abs(x) <= 15.0
    assert worst <= 1.0 + 1e-9 and not spun


@pytest.mark.parametrize('start', REAL + SWING)
def test_heading_follow_with_slow_speed_response(start):
    passes, (_, y, yaw), worst, spun = align(start, 0.02, lag=2, tau=0.08)
    assert (
        passes == 1 and abs(yaw) <= 1.0 and abs(y) <= 4.0
    )  # 방향 전환 지점을 지나쳐도 한 번에
    assert worst <= 1.0 + 1e-9 and not spun


def over_line(start):
    """Return (gears or None, deepest curb-line overshoot on the path mm, at the start
    mm) for a 230 mm sim slot.
    """
    sp = SlotParams(
        length=0.230, width=0.119, keep_lines=True, tol_x=0.005, line_margin=0.004
    )
    occ = [
        (x + d, 0.0) for x in (-0.230, 0.230) for d in (0.0, 0.01)
    ]  # 앞뒤 이웃 칸에 물체 격자
    cars = neighbor_boxes(occ, SLOT, sp)[0]  # 앞뒤 찬 칸
    pose = SLOT.to_world(
        (start[0] / 1000 - OFF, start[1] / 1000, math.radians(start[2]))
    )
    fix = plan_align(pose, SLOT, cars, CP, OP, sp)
    deep = max(
        (side_overshoot(p, SLOT, sp, OP) for g, _ in fix or [] for p in g), default=0.0
    )
    return fix, deep * 1000, side_overshoot(pose, SLOT, sp, OP) * 1000


@pytest.mark.parametrize(
    'start', [(-1.2, 0.2, 4.12), (-1.2, 0.2, 5.0), (-1.2, -1.0, -4.5)]
)
def test_align_starts_from_a_pose_over_the_curb_line(start):
    fix, deep, at_start = over_line(start)
    assert (
        at_start > 0.2 and fix and deep <= at_start + 1e-3
    )  # 넘은 자세에서 시작, 더 넘지 않음
    assert abs(math.degrees(fix[-1][0][-1][2])) <= 1.0  # 끝 방향은 허용 범위


def test_no_align_from_a_pose_overlapping_a_neighbor_car():
    assert over_line((105.0, 0.0, 0.0))[0] is None  # 차와 겹침 = 경로 없음 (선만 물림)
