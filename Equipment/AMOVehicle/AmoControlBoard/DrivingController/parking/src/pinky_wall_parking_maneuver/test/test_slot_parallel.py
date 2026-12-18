"""src/pinky_wall_parking_maneuver/test/test_slot_parallel.py - slot_parallel 단위 시험

역할: 170 x 120 mm 평행 칸 (이웃 = 칸 가운데) 에 실제 차량 방식 (45 deg 이하, 최대 조향 전진·후진) 으로 들어가는지,
      230 mm 칸에 영상 방식 (후진 S 자 + 짧은 전진, 기어 2 개) 으로 들어가는지, 마무리 정렬이 허용 범위로 돌아오는지
      (정렬 한 번 움직임 >= align_min) 확인한다.
방법: 전진 진입 / 후진 진입 둘 다, 이웃 상자 + 연석과 충돌 없음 (obstacles.pose_collides 로 따로 검사), 곡률 한도,
      칸 방향 각도 <= 45 deg, 진입 기어, 145 mm 칸 (이웃이 라인에 붙음) = None, 칸 회전 / 오른쪽 칸에도 같은 결과,
      PathFollower 로 단륜차 모델 (dt 0.05 s) 을 닫힌 고리로 돌려 끝 오차 / 접촉 없음.
      keep_lines: 이웃 칸 침범 깊이 계산, 230 칸 전진 진입이 칸 선을 넘지 않음 (기본 S 자 진입은 넘음).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_slot_parallel.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도 계산

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    ObsParams,  # 장애물 파라미터
    pose_collides,  # 자세 충돌
)
from pinky_wall_parking_maneuver.slot_parallel import (
    InSlot,  # 칸 안 경로
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_slot_parallel,  # 전체 경로
)
from slot_parallel_helpers import CAR, HL, HW, OP, check_inside, curb_gap, scene


def test_forward_entry_170():
    sp, slot = SlotParams(entry_gear=1), Slot(0.0, 0.0, 0.0, 1)  # 전진 진입
    nbs, obs = scene(slot, 0.170, sp)
    moves = InSlot(slot, nbs, OP, sp).park()
    assert moves is not None and len(moves) <= 18 and moves[0][1] == 1
    check_inside(moves, slot, obs, sp)


def test_reverse_entry_170():
    # 후진 진입 (실제 차와 같은 동작)
    sp = SlotParams(entry_gear=-1)
    slot = Slot(0.0, 0.0, 0.0, 1)
    nbs, obs = scene(slot, 0.170, sp)
    moves = InSlot(slot, nbs, OP, sp).park()
    assert moves is not None and moves[0][1] == -1
    assert (
        slot.to_slot(moves[0][0][0])[1] > slot.to_slot(moves[0][0][-1])[1]
    )  # 차선 -> 칸 안으로 후진
    check_inside(moves, slot, obs, sp)


def test_neighbors_at_lines_145_is_none():
    sp = SlotParams(length=0.145, entry_gear=1, timeout=10.0)
    slot = Slot(0.0, 0.0, 0.0, 1)
    lo, hi = -0.0725 - HL, 0.0725 + HL  # 라인에 붙은 이웃 중심
    nbs = [Obb(lo, 0.0, 0.0, HL, HW), Obb(hi, 0.0, 0.0, HL, HW)]  # 이웃
    assert InSlot(slot, nbs, OP, sp).park() is None


def test_rotated_and_right_side_slot_same_moves():
    sp = SlotParams(length=0.200, entry_gear=1)  # 빠른 경우 (200 칸)
    counts = []  # 움직임 수
    for slot in (
        Slot(0.0, 0.0, 0.0, 1),
        Slot(0.4, -0.2, math.radians(30), 1),
        Slot(0.4, -0.2, math.radians(30), -1),
    ):
        nbs, obs = scene(slot, 0.200, sp)
        moves = InSlot(slot, nbs, OP, sp).park()
        check_inside(moves, slot, obs, sp)
        counts.append(len(moves))
    assert counts[0] == counts[1] == counts[2]


def test_full_plan_from_lane():
    sp, slot = SlotParams(entry_gear=1), Slot(0.0, 0.0, 0.0, 1)  # 전진 진입, 170 칸
    nbs, obs = scene(slot, 0.170, sp)
    gears = plan_slot_parallel(
        (-0.45, 0.30, 0.0), slot, nbs, (-0.8, 0.8, -0.07, 0.6), CAR, OP, sp
    )
    assert gears is not None
    x, y, a = gears[-1][0][-1]  # 마지막 점
    assert math.hypot(x + (OP.body_x[0] + OP.body_x[1]) / 2, y) < 0.002 and abs(
        a
    ) < math.radians(0.5)
    assert not any(
        pose_collides(tuple(q), obs, ObsParams(margin=0.0)) for p, _ in gears for q in p
    )
    assert all(
        curb_gap(slot, sp, q) >= sp.curb_margin - 1e-6 for p, _ in gears for q in p
    )


def test_video_style_230_two_gears():
    for eg in (-1, 1):
        sp = SlotParams(length=0.230, style='video', entry_gear=eg)
        slot = Slot(0.0, 0.0, 0.0, 1)
        nbs, obs = scene(slot, 0.230, sp)
        moves = InSlot(slot, nbs, OP, sp).park()
        assert moves is not None and moves[0][1] == eg
        assert (
            1 + sum(a[1] != b[1] for a, b in zip(moves, moves[1:], strict=False)) <= 2
        )  # 기어 2 개 이하
        check_inside(moves, slot, obs, sp)


def test_video_style_170_is_none():
    sp = SlotParams(style='video', entry_gear=-1, timeout=10.0)
    slot = Slot(0.0, 0.0, 0.0, 1)
    assert InSlot(slot, scene(slot, 0.170, sp)[0], OP, sp).park() is None
