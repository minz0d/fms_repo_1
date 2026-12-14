"""src/pinky_wall_parking_maneuver/test/test_perp_park.py - 직각 주차 (3a) 지도·계획 단위 시험

역할: v28 지도의 직각 줄 (N, M, P) 칸 계산과, 시험 칸 9 개 (각 줄 1·3·7) 에 전방·후방 경로를 확인한다.
방법: 물체 격자 = 장면의 벽·기둥·분리대 상자와 나머지 직각 칸 핑키 차체의 둘레 점 (10 mm 간격, 라이다보다 많이 봄 =
      보수적). 출발 = 그 줄 차로에서 칸과 나란한 자리 (lot_perp.perp_start)
      - 지도: 칸 중심이 나눔 선 가운데, 깊이 180 · 폭 150, 기둥 틈 ('-') 은 칸 아님, 칸 방향 = 입구 -> 안쪽
      - 계획: 경로가 있고, 마지막 기어 = 진입 기어, 끝 = 칸 안 (칸 선에서 line_margin 안쪽), 경로 내내 장면·핑키에
        안 닿고 양옆 칸 침범 0, 뒤 선 넘침 0
      - 칸 선 계산: 옆으로 밀린 자세 = 침범 > 0 이고 칸 안 아님, 뒤로 밀린 자세 = 뒤 선 넘침 > 0
      - launch 인자 (lot_sim_args.perp_case): perp_park 노드, 진입 기어, 탐색 끔, 정답 칸, 차로 출발
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
    src/pinky_wall_parking_maneuver/test/test_perp_park.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점
import pytest  # 칸별 시험
import yaml  # 장면
from lot_drive_helpers import MAP  # 지도 경로

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 차량
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_perp import (  # 직각 칸
    perp_slot,
    perp_start,
    row_of,
)
from pinky_wall_parking_maneuver.lot_sim_args import jitter, perp_case  # launch 인자
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    ObsParams,  # 차체
    Obstacles,  # 장애물
    pose_collides,  # 충돌
    robot_obb,  # 차체 상자
)
from pinky_wall_parking_maneuver.perp_park import (
    inside,  # 칸 안
    intrusion,  # 양옆 칸 침범
    overshoot,  # 뒤 선 넘침
    perp_goal,  # 목표
    plan_perp,  # 시험 대상
)
from pinky_wall_parking_maneuver.slot_parallel import Slot, SlotParams  # 칸

NAMES = ['A', 'B', 'C'] + [f'{r}{i}' for r in 'PMN' for i in range(1, 8)]  # 장면 순서
TESTS = ['P1', 'P3', 'P7', 'M1', 'M3', 'M7', 'N1', 'N3', 'N7']  # 3a 시험 칸
OP = ObsParams()


def outline(box, step=0.01):
    """Return points every step along the outline of an Obb."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    pts = [(a, b) for a in np.arange(-box.hl, box.hl, step) for b in (-box.hw, box.hw)]
    pts += [(a, b) for b in np.arange(-box.hw, box.hw, step) for a in (-box.hl, box.hl)]
    return [(box.cx + c * a - s * b, box.cy + s * a + c * b) for a, b in pts]


def cells(lot, target):
    """Scene boxes and the other perpendicular Pinkys as outline points (world)."""
    sc = yaml.safe_load((MAP.parent / lot.scene).read_text())
    out = []
    for b in sc['boxes']:
        (x, y, _), (sx, sy, _) = b['center'], b['size']
        out += outline(Obb(x, y, 0.0, sx / 2, sy / 2))
    for name, p in zip(NAMES, sc['parked'], strict=True):
        if name[0] in 'PMN' and name != target:
            out += outline(robot_obb((p['x'], p['y'], math.radians(p['yaw_deg'])), OP))
    return out


def slot_of(lot, name, gear):
    x, y, yaw, depth, width = perp_slot(lot.perp[name[0]], name)
    sp = SlotParams(
        length=depth, width=width, keep_lines=True, line_margin=0.006, entry_gear=gear
    )
    return Slot(x, y, yaw, 1), sp


@pytest.fixture(scope='module')
def lot():
    return load_lot(MAP)


def test_perp_rows_match_the_scene(lot):
    sc = yaml.safe_load((MAP.parent / lot.scene).read_text())
    for name, p in zip(NAMES, sc['parked'], strict=True):
        if name[0] not in 'PMN':
            continue
        x, y, yaw, depth, width = perp_slot(lot.perp[name[0]], name)
        assert (depth, width) == pytest.approx((0.18, 0.15))
        assert x == pytest.approx(p['x'])  # 칸 가운데 = 세워 둔 핑키 x
        inward = math.copysign(1.0, math.sin(yaw))  # 칸 방향 (위 +1 / 아래 -1)
        mouth = y - inward * depth / 2  # 입구 = 차로 쪽
        lane = perp_start(lot.perp[name[0]], name)[1]
        assert abs(lane - mouth) < abs(lane - (y + inward * depth / 2))
    assert lot.perp['N'].slots.count('-') == 1  # 기둥 틈
    assert lot.perp['N'].slots[0] == 'N7'  # 위 차로는 -x 로 달림 (진행 순서)


@pytest.mark.parametrize('gear', [1, -1])
@pytest.mark.parametrize('name', TESTS)
def test_plan_into_the_test_slots(lot, name, gear):
    slot, sp = slot_of(lot, name, gear)
    pts = cells(lot, name)
    gears = plan_perp(
        perp_start(lot.perp[name[0]], name), slot, pts, CarParams(), OP, sp
    )
    assert gears and gears[-1][1] == gear  # 마지막 = 진입 기어 (끝 직진)
    path = [q for g, _ in gears for q in g]
    end = path[-1]
    assert inside(end, slot, sp, OP)
    goal = perp_goal(slot, OP, gear)
    assert math.hypot(end[0] - goal[0], end[1] - goal[1]) < 0.005
    obs = Obstacles(points=np.array(pts))
    assert not any(pose_collides(q, obs, OP) for q in path)
    assert max(intrusion(q, slot, sp, OP) for q in path) == 0.0
    assert max(overshoot(q, slot, sp, OP) for q in path) == 0.0


def test_line_measures(lot):
    slot, sp = slot_of(lot, 'P3', 1)
    goal = perp_goal(slot, OP, 1)
    assert inside(goal, slot, sp, OP) and intrusion(goal, slot, sp, OP) == 0.0
    side = slot.to_world((*slot.to_slot(goal)[:1], 0.05, 0.0))  # 옆으로 50 mm
    side = (side[0], side[1], goal[2])
    assert intrusion(side, slot, sp, OP) > 0.0 and not inside(side, slot, sp, OP)
    deep = slot.to_world((slot.to_slot(goal)[0] + 0.05, 0.0, 0.0))  # 안쪽으로 50 mm
    assert overshoot((deep[0], deep[1], goal[2]), slot, sp, OP) > 0.0


def test_sim_args_for_a_perp_case(lot):
    arg = {'row': 'M', 'slot': 'M3', 'park_type': 'rear', 'seed': '2'}
    args, text = perp_case(
        lot, {**arg, 'jitter_xy': '0.02', 'jitter_deg': '3'}, (0, 0, 0)
    )
    assert args['park_node'] == 'perp_park' and args['entry_gear'] == '-1'
    assert args['search'] == 'false' and args['slot_kind'] == 'perp'
    assert float(args['slot_x']) == pytest.approx(0.975) and 'M3' in text
    assert float(args['start_y']) == pytest.approx(0.37)  # 아래 차로 (출구 화살표 줄)
    dx, dy, da = jitter({**arg, 'jitter_xy': '0.02', 'jitter_deg': '3'})
    assert abs(dx) <= 0.02 and abs(dy) <= 0.02 and abs(da) <= 3.0
    with pytest.raises(ValueError):
        perp_case(lot, {**arg, 'park_type': 'parallel'}, (0, 0, 0))


def test_row_of_a_slot(lot):
    """lot_drive gets the slot name (row name N reads as a bool in ROS YAML)."""
    assert [row_of(lot.perp, s) for s in ('N7', 'M3', 'P1')] == ['N', 'M', 'P']
    for bad in ('-', 'A', 'Z9'):
        with pytest.raises(ValueError):
            row_of(lot.perp, bad)
