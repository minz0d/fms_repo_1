"""src/pinky_wall_parking_maneuver/test/test_plan_area.py

slot_parallel.plan_area 단위 시험 (판·주차장 크기 없이 계획 범위)

역할: 칸 밖 계획 범위가 찾은 칸과 출발 자세만으로 정해지는지 확인한다.
      - 범위가 칸 네 모서리와 출발 위치를 감쌈
      - odom 원점이 어디든 (실물 odom 은 누적, 1 호기 2026-12-01 출발점 x 0.822 m) 칸·출발과 함께 같은 만큼 옮겨짐
      - 칸이 크면 범위도 커짐 (칸 크기의 배수)
      - 실물 1 호기 탐색 결과 (칸 240 x 126 mm, 출발 기준 (368, -147) mm, 0.5 deg) 를 odom 0 / 0.822 m
        출발에서 모두 계획함 (이전: launch 의 판 범위가 odom 원점 기준이라 0.822 m 에서 outside not found)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_plan_area.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 칸 크기 바꾸기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량 파라미터
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 장애물 파라미터
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_area,  # 시험 대상
    plan_slot_parallel,  # 전체 경로
)

SP = replace(
    SlotParams(),
    length=0.240,
    width=0.126,
    style='multi',
    entry_gear=1,
    keep_lines=True,
)


def real_case(x0):
    """Return (start, slot) of the 2026-12-01 real search result with the start at odom
    x x0.
    """
    return (x0, 0.0, 0.0), Slot(x0 + 0.368, -0.147, math.radians(0.5), 1)


def inside(b, p):
    return b[0] <= p[0] <= b[1] and b[2] <= p[1] <= b[3]


def test_area_covers_slot_and_start():
    start, slot = real_case(0.0)
    b = plan_area(start, slot, SP)
    hl, hw = SP.length / 2, SP.width / 2
    corners = [slot.to_world((x, y, 0.0)) for x in (-hl, hl) for y in (-hw, hw)]
    assert all(inside(b, c) for c in corners) and inside(b, start)


def test_area_moves_with_odom_origin():
    b0, b1 = plan_area(*real_case(0.0), SP), plan_area(*real_case(0.822), SP)
    assert all(
        math.isclose(v1 - v0, d, abs_tol=1e-9)
        for v0, v1, d in zip(b0, b1, (0.822, 0.822, 0.0, 0.0), strict=False)
    )


def test_area_scales_with_slot_size():
    start, slot = real_case(0.0)
    small = plan_area(start, slot, replace(SP, length=0.170))
    big = plan_area(start, slot, replace(SP, length=0.340))
    assert big[1] - big[0] > small[1] - small[0] and big[3] > small[3]


def test_real_slot_plans_at_any_odom_origin():
    for x0 in (0.0, 0.822):
        start, slot, why = *real_case(x0), {}
        gears = plan_slot_parallel(
            start,
            slot,
            [],
            plan_area(start, slot, SP),
            CarParams(),
            ObsParams(),
            SP,
            why=why,
        )
        assert gears and why['reason'] == 'ok', (x0, why)
