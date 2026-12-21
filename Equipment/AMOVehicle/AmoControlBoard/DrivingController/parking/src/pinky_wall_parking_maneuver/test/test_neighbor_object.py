"""src/pinky_wall_parking_maneuver/test/test_neighbor_object.py

칸 둘레 물체를 종류와 관계없이 같은 규칙으로 보는지 시험

역할: neighbor_boxes (규칙 하나: 찬 칸 = 사각형 전체, 그 밖의 격자 = 잰 그대로) 가 물체 종류를 가리지 않는지 확인한다.
방법: 230 x 130 칸 (실물 판), 라이다는 차선 쪽에서 보므로 물체의 차선 쪽 면만 격자로 줌 (10 mm)
      - 네모 물체 (종이 블럭), 둥근 물체 (텀블러 반지름 40 mm), 핑키 라이다 원통 (반지름 25 mm) 이 뒤 칸에 있으면
        모두 같은 결과: 찬 칸 사각형 1 개 (칸 방향, 선 중심), 메모 "occupied"
      - 격자 1 개 (잡음) 는 찬 칸이 아니고 그 격자만 장애물. 차선 위 (칸 띠 밖) 물체는 잰 격자 그대로 장애물
      - 선을 넘어 나온 부분, 우리 칸으로 들어온 부분은 찬 칸 사각형에 더해 잰 격자 그대로 장애물
      - 12-08 실물 입력 (종이 블럭 A·B, 칸 C 주차: 블럭 일부를 핑키로 보아 계획 실패) 으로 경로가 나옴
      - 앞뒤 칸이 찬 상태로 칸 안 경로를 짜면 경로의 차체가 찬 칸 사각형과 겹치지 않음 (전진·후진 진입)
      - 차로를 가로지른 벽 (12-09 실물 판 끝 벽) 이 있어도 칸에서 빠져나온 높이는 칸 폭에서만 나오고 경로가 나옴
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_neighbor_object.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 여러 물체

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량 파라미터
from pinky_wall_parking_maneuver.obstacles import (
    ObsParams,  # 장애물 파라미터
    Obstacles,  # 장애물 묶음
    pose_collides,  # 자세 충돌
)
from pinky_wall_parking_maneuver.slot_neighbors import neighbor_boxes  # 시험 대상
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
    plan_area,  # 칸 밖 계획 범위
    plan_inside,  # 칸 안 경로
    plan_slot_parallel,  # 칸 경로
)
from pinky_wall_parking_maneuver.slot_search import InSlot  # 칸 안 움직임

CAR, OP = CarParams(), ObsParams()  # 기본 파라미터
SP = SlotParams(
    length=0.230, width=0.130, keep_lines=True, line_margin=0.006
)  # 실물 판 칸
SLOT = Slot(0.775, -0.202, math.radians(3.0), 1)  # 조금 기운 칸


def block(cx, half=0.05, lane_y=0.05):
    """Return world cells (10 mm) the lidar sees of a square block centered at
    slot-frame x cx (lane face + inner end).

    The inner end is the face toward our slot (the one the lidar sees at an angle from
    the lane).
    """
    xs = [
        cx - half + 0.005 + 0.01 * k for k in range(int(2 * half / 0.01))
    ]  # 차선 쪽 면
    inner = cx + half if cx < 0 else cx - half  # 우리 칸 쪽 면
    pts = [(x, lane_y) for x in xs] + [(inner, lane_y - 0.01 * k) for k in range(1, 4)]
    return [SLOT.to_world((x, y, 0.0))[:2] for x, y in pts]


def ring(cx, r):
    """Return world cells of the lane-side half of a round object (radius r) centered at
    slot-frame x cx.
    """
    pts = {
        (
            round((cx + r * math.cos(math.radians(a))) / 0.01) * 0.01,
            round(r * math.sin(math.radians(a)) / 0.01) * 0.01,
        )
        for a in range(0, 181, 5)
    }
    return [SLOT.to_world((x, y, 0.0))[:2] for x, y in sorted(pts)]


@pytest.mark.parametrize(
    'occ',
    [block(-0.230), ring(-0.230, 0.040), ring(-0.230, 0.025)],
    ids=['paper block', 'tumbler', 'pinky lidar unit'],
)
def test_any_object_makes_the_slot_occupied(occ):
    boxes, notes = neighbor_boxes(occ, SLOT, SP)
    assert (
        len(boxes) == 1
        and 'occupied' in notes[0]
        and 'empty' in notes[1]
        and notes[2] == '0 loose cells'
    )
    x, y, _ = SLOT.to_slot((boxes[0].cx, boxes[0].cy, 0.0))
    assert (
        math.isclose(boxes[0].yaw, SLOT.yaw)
        and math.isclose(x, -SP.length, abs_tol=1e-9)
        and abs(y) < 1e-9
    )
    assert math.isclose(boxes[0].hl, SP.length / 2) and math.isclose(
        boxes[0].hw, SP.width / 2
    )  # 칸 사각형 전체


def test_noise_cell_and_lane_object_stay_as_measured():
    lone = [SLOT.to_world((0.25, 0.0, 0.0))[:2]]  # 격자 1 개 (잡음)
    lane = [
        SLOT.to_world((-0.23 + 0.01 * k, 0.09, 0.0))[:2] for k in range(5)
    ]  # 차선 위 (칸 띠 밖) 물체
    boxes, notes = neighbor_boxes(lone + lane, SLOT, SP)
    assert all('empty' in n for n in notes[:2]) and notes[2] == '6 loose cells'
    assert len(boxes) == 6 and all(
        math.isclose(b.hl, 0.005) for b in boxes
    )  # 잰 격자 그대로


def test_parts_outside_the_slot_stay_as_measured():
    over = [
        SLOT.to_world((-0.23 + 0.01 * k, SP.width / 2 + 0.02, 0.0))[:2]
        for k in range(4)
    ]  # 선을 20 mm 넘음
    poke = [
        SLOT.to_world((0.115 - 0.01, 0.04, 0.0))[:2]
    ]  # 앞 칸 물체가 우리 칸으로 들어옴
    boxes, notes = neighbor_boxes(block(-0.230) + over + block(0.230) + poke, SLOT, SP)
    assert (
        'occupied' in notes[0]
        and 'occupied' in notes[1]
        and notes[2] == '5 loose cells'
    )
    assert len(boxes) == 2 + 5


def test_real_paper_block_input_gets_a_path():
    """12-08 check3_AB_C_block_2 (blocks in A and B, slot C): part of block B was taken
    for a Pinky, planning failed.
    """
    slot = Slot(4.9991, -1.5009, -0.0402, 1)
    sp = SlotParams(
        length=0.23,
        width=0.1198,
        keep_lines=True,
        line_margin=0.006,
        style='multi',
        entry_gear=1,
    )
    face = [(4.706 + 0.01 * k, -1.4485) for k in range(11)] + [
        (4.705, -1.4582 - 0.01 * k) for k in range(9)
    ]  # 칸 B
    far = [(4.4964 + 0.01 * k, -1.4319) for k in range(8)] + [
        (4.5655, -1.464 - 0.01 * k) for k in range(8)
    ]  # 칸 A
    nbs, notes = neighbor_boxes(face + far, slot, sp)
    assert 'occupied' in notes[0] and len(nbs) == 2  # 칸 B, 칸 A 사각형
    start = (4.7411, -1.3498, -0.0515)
    assert plan_slot_parallel(start, slot, nbs, plan_area(start, slot, sp), CAR, OP, sp)


def test_path_keeps_off_the_occupied_slots():
    nbs, _ = neighbor_boxes(block(-0.230) + block(0.230), SLOT, SP)
    assert len(nbs) == 2
    obs = Obstacles(boxes=nbs)
    for gear in (1, -1):
        moves = plan_inside(
            SLOT, nbs, OP, SlotParams(**{**SP.__dict__, 'entry_gear': gear})
        )
        assert moves, gear

        assert not any(
            pose_collides(tuple(q), obs, ObsParams(margin=0.0))
            for p, _ in moves
            for q in p
        )


def test_wall_across_the_lane_keeps_the_exit_height():
    """12-09 AC_B_f_cam_1 (wall across the lane 0.40 m ahead): wall cells raised the
    exit height, planning failed.
    """
    wall = [
        SLOT.to_world((0.40 + dx, 0.07 + 0.01 * k, 0.0))[:2]
        for dx in (0.0, 0.01)
        for k in range(23)
    ]
    nbs, _ = neighbor_boxes(block(-0.230) + block(0.230) + wall, SLOT, SP)
    assert len(nbs) == 2 + len(wall)  # 찬 칸 2 + 벽 격자 그대로
    sp = SlotParams(**{**SP.__dict__, 'entry_gear': 1})
    assert math.isclose(
        InSlot(SLOT, nbs, OP, sp).top, sp.width / 2 + sp.margin
    )  # 벽과 무관 (차선 쪽 선 + 여유)
    start = SLOT.to_world((-0.19, 0.14, 0.0))  # 실물에서 멈춘 자리 (칸 기준)
    assert plan_slot_parallel(start, SLOT, nbs, plan_area(start, SLOT, sp), CAR, OP, sp)
