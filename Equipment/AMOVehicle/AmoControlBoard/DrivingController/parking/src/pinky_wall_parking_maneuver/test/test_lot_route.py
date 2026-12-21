"""src/pinky_wall_parking_maneuver/test/test_lot_route.py - 다 찬 줄 뒤 U 턴·출구 (2 단계) 단위 시험

역할: v28 지도에서 평행 칸이 다 차 탐색이 줄 끝 (END) 으로 멈춘 자리부터 U 턴 화살표 -> 출구 화살표 머리까지 가는지,
      앞 물체 감시 (block) 로 멈췄다 다시 가는지 확인한다.
방법: 로봇 = 단륜차 (lot_drive_helpers.run, 오차 없음). 줄 끝 자세 = 탐색이 멈출 만한 곳 여러 개 (x 0.45 ~ 0.9,
      평행 차로 y 1.24, 방향 ±3 deg)
      - 지도 길 순서: legs = U 턴 화살표 2 개 (다음 화살표 꼬리 쪽으로) + 출구
      - 전진만, |w| <= v / R, 끝 = 출구 화살표 머리에서 5 mm, 1 deg 안, EXITED
      - 차체 (ObsParams, 여유 포함) 가 장면 벽·기둥·분리대 상자와 세워 둔 핑키 A·B·C (실제 차체) 에 닿지 않고
        차선 쪽 선 (칸 줄 경계) 을 경로 점 간격 넘게 넘지 않음 (돌 때 뒤끝 쏠림 포함)
      - block(글) 동안 (0, 0) + guard_wait 기록, block(None) 뒤 다시 감 + guard_clear 기록
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_route.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 무작위 자세
import pytest  # 자세별 시험
import yaml  # 장면 파일
from lot_drive_helpers import MAP, ODOM0, run  # 지도, odom 원점, 단륜차 주행
from obstacle_helpers import parked_box  # 세워 둔 차 상자 (위치를 아는 시험 장면)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams, plan  # 회전 반경, 경로
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_route import exit_goal, forward, legs  # 길, 직진
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    ObsParams,  # 차체 크기
    Obstacles,  # 장애물 묶음
    pose_collides,  # 충돌
)

ROUTE = ('UTURN', 'TO_EXIT')  # 이 노드가 달리는 상태 (U 턴 뒤)


@pytest.fixture
def lot():
    return load_lot(MAP)


def scene_obstacles(lot, op):
    """Walls, pillars, divider (scene boxes) and the parked Pinkys in slots A, B, C
    (their real body, no margin: the route keeps the body out of the row instead).
    """
    sc = yaml.safe_load((MAP.parent / lot.scene).read_text())
    bare = ObsParams(margin=0.0)
    boxes = [
        Obb(b['center'][0], b['center'][1], 0.0, b['size'][0] / 2, b['size'][1] / 2)
        for b in sc['boxes']
    ]
    cars = [
        parked_box((c['x'], c['y']), math.radians(c['yaw_deg']), bare)
        for c in sc['parked'][:3]  # 0~2 = 칸 A·B·C (다 찬 줄)
    ]
    return Obstacles(boxes=boxes + cars)


def full_row(lot, end):
    """Start at the map start, then (search drove) stand at the row end pose end (map)
    and report END. Return (drive, odom).
    """
    d = LotDrive(lot, 'parallel', 0.49)
    d.begin(ODOM0, 0.0)
    d.state = 'PAR_SEARCH'  # 차선 바꿈·탐색 주행은 다른 시험 (test_lot_drive)
    odom = d.to_odom(end)
    d.on_search({'event': 'END', 'end': 'row end: no free slot'}, odom)
    return d, odom


def test_legs_follow_the_map_arrows(lot):
    route, out = legs(lot)
    assert len(route) == 2 and out is lot.out
    assert route[0][1].tolist() == lot.uturn[1][0].tolist()  # 다음 화살표 꼬리 쪽
    assert route[1][1].tolist() == lot.out[0].tolist()


@pytest.mark.parametrize('x', [0.45, 0.6, 0.75, 0.9])
@pytest.mark.parametrize('da', [-3.0, 0.0, 3.0])
def test_full_row_drives_to_the_exit(lot, x, da):
    end = (x, 1.24, math.pi + math.radians(da))
    d, odom = full_row(lot, end)
    assert d.state == 'UTURN'
    poses, cmds, _ = run(d, odom, lot.start, ROUTE, t=1.0)
    assert d.state == 'EXITED', [r['event'] for r in d.records]
    gx, gy, gyaw = exit_goal(lot.out)
    p = poses[-1]
    assert math.hypot(p[0] - gx, p[1] - gy) < 0.005
    assert abs(math.remainder(p[2] - gyaw, 2 * math.pi)) < math.radians(1.0)
    r = CarParams().turn_radius
    assert all(v >= 0.0 and abs(w) <= v / r + 1e-9 for v, w in cmds)  # 전진만
    op = ObsParams()
    obs = scene_obstacles(lot, op)
    assert not any(pose_collides(q, obs, op) for q in poses)
    lane = lot.rows['PAR'].lane[0][1]  # 차선 쪽 선 (칸 줄 경계)
    (rear, front), w = op.body_x, op.body_w
    top = max(
        q[1] + math.sin(q[2]) * bx + math.cos(q[2]) * by
        for q in poses
        for bx in (rear, front)
        for by in (-w, w)
    )  # U 턴에서 뒤끝이 바깥 (칸 쪽) 으로 쏠림
    assert top < lane + CarParams().step
    states = [r['state'] for r in d.records]
    assert states[-4:] == ['UTURN', 'UTURN', 'TO_EXIT', 'EXITED']


def test_guard_waits_and_resumes(lot):
    d, odom = full_row(lot, (0.6, 1.24, math.pi))
    d.step(odom, 1.0)
    d.block('guard: object 20 mm from the body front (3 lidar points), stop')
    assert d.step(odom, 1.05) == (0.0, 0.0) and d.records[-1]['event'] == 'guard_wait'
    d.block('guard: object 18 mm from the body front (4 lidar points), stop')
    assert d.records[-1]['event'] == 'guard_wait'  # 같은 기다림은 한 번만 기록
    d.block(None)
    v, _ = d.step(odom, 1.1)
    assert v > 0.0 and d.records[-1]['event'] == 'guard_clear'
    run(d, odom, d.lot.start, ROUTE, t=1.1)
    assert d.state == 'EXITED'


def test_guard_is_ignored_outside_map_drives(lot):
    d = LotDrive(lot, 'parallel', 0.49)
    d.block('guard: object ahead')  # IDLE: 기록 안 함
    assert d.records == []


def test_a_goal_straight_ahead_always_has_a_forward_path():
    rng = np.random.default_rng(0)  # odom 원점·방향은 회차마다 다름 = 잡음 부호도 다름
    for _ in range(400):
        x, y, a = rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-7, 7)
        d = rng.uniform(0.2, 1.5)
        goal = (x + d * math.cos(a), y + d * math.sin(a), a)
        gears = forward((x, y, a), goal, CarParams())
        assert gears is not None and len(gears) == 1, (x, y, a, d)
        assert np.hypot(*(gears[0][0][-1, :2] - goal[:2])) < 1e-9


def test_forward_paths_off_the_straight_line_are_the_planner_paths():
    for odom, goal in (
        ((0.1, 0.2, 2.0), (-0.3, 0.5, 3.0)),
        ((1.0, 1.1, -1.57), (1.3, 0.4, 0.0)),
    ):
        want = plan(odom, goal, CarParams(), final_dir=1)
        got = forward(odom, goal, CarParams())
        assert got is not None and len(got) == len(want)
        for (g, d), (w, e) in zip(got, want, strict=True):
            assert d == e and np.allclose(g[:, :2], w[:, :2], atol=1e-9)
