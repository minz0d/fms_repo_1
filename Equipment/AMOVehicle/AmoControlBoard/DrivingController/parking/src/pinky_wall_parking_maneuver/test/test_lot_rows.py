"""src/pinky_wall_parking_maneuver/test/test_lot_rows.py

줄 선택 룰 시험 (lot_rows: plan_rows, RowLook / LotDrive rows / lot_sim_rows)

역할: rows:=N,PAR,P 일 때 (1) 순서가 길과 안 맞으면 오류, (2) 출발 자리 라이다로 (놓은 자리가 흔들려도) N 줄 빈 칸·찬 칸을 가림.
      못 본 칸 (거리 밖) 과 옮겨진 뒤의 옛 스캔은 빈 칸으로 치지 않음, (3) N 에 빈 칸이 보이면 N 줄 탐색,
      아니면 평행 줄 -> 다 차면 U 턴 끝이 P 줄 탐색 선 위 -> P 줄 탐색 -> 없으면 출구, (4) 시뮬 launch 가
      정답 칸 종류에 맞춰 나머지 탐색·주차 노드를 더함
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_rows.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 가짜 스캔
import pytest  # 오류 확인
from lot_drive_helpers import MAP, ODOM0, asked, run  # 지도, odom 원점, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_look import RowLook  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_perp import perp_slot, search_line  # 칸, 탐색 선
from pinky_wall_parking_maneuver.lot_rows import plan_rows  # 시험 대상
from pinky_wall_parking_maneuver.lot_sim_rows import more_nodes, rows_case
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체, 원통 크기
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세

LOT = load_lot(MAP)
ROWS = ['N', 'PAR', 'P']
HEAD, FAR = 0.025, 3.0  # 주차된 핑키 라이다 머리 반지름, 안 맞은 빛이 닿는 먼 벽 (m)
STEP = 2 * math.pi / 360  # 빛 사이 각
RAYS = 360  # 시뮬 라이다 한 바퀴 빛 수 (mujoco_real_camera.yaml samples, 서 있으면 늘 같은 방향)


def scan(sensor, heads):
    """Return fake scan points (Nx2): 500 rays from sensor hit the head circles or a
    far wall.
    """
    out = []
    for a in np.linspace(-math.pi, math.pi, RAYS, endpoint=False):
        d, best = np.array([math.cos(a), math.sin(a)]), FAR
        for c in heads:
            f = sensor - c
            b, k = float(f @ d), float(f @ f) - HEAD**2
            if b * b - k >= 0 and 0 < -b - math.sqrt(b * b - k) < best:
                best = -b - math.sqrt(b * b - k)
        out.append(sensor + d * best)
    return np.array(out)


def look_at_start(free, shift=(0.0, 0.0, 0.0), scans=5):
    """Return (RowLook, to_odom, odom pose) after scans at the lot start; the N row is
    parked full except the names in free. shift = true start error (map).
    """
    row = LOT.perp['N']
    real = compose(LOT.start, shift)  # 실제 놓인 자리 (로봇은 지도 start 로 믿음)
    heads = [
        np.array(relative(real, (*perp_slot(row, s)[:2], 0.0))[:2])
        for s in row.slots
        if s != '-' and s not in free
    ]  # 로봇 기준 -> odom 은 ODOM0 를 곱함
    heads = [np.array(compose(ODOM0, (*h, 0.0))[:2]) for h in heads]
    look = RowLook(ObsParams())
    for _ in range(scans):
        look.update(scan(np.array(ODOM0[:2]), heads), ODOM0, ODOM0[:2], STEP)
    return look, lambda p: compose(ODOM0, relative(LOT.start, p)), ODOM0


def test_plan_splits_rows_by_lane_and_rejects_orders_that_cannot_be_driven():
    assert plan_rows(LOT, ROWS) == [['N', 'PAR'], ['P']]
    assert plan_rows(LOT, ['P']) == [[], ['P']]
    for bad in (['P', 'PAR'], ['PAR', 'N'], ['N', 'N'], ['X']):
        with pytest.raises(ValueError):
            plan_rows(LOT, bad)
    with pytest.raises(ValueError):  # U 턴 뒤 두 줄 = 달리며 보기 (center) 일 때만
        plan_rows(LOT, ['M', 'P'], moving=False)


def test_look_tells_free_from_parked_slots_at_the_start():
    for free in (['N1'], ['N2'], ['N3'], ['N1', 'N3'], []):
        look, to_odom, odom = look_at_start(free)
        assert sorted(look.free(LOT.perp['N'], to_odom, odom)) == free


def test_look_holds_with_the_start_shaken():
    """12-10 seeds 1, 2 and the worst corner: the believed far slots are off by up
    to about 75 mm in depth (12-11 N2_r_1: one point at the center fell in a shadow).
    """
    for mm, deg in (((-14.6, 13.9), 1.58), ((18.2, 17.9), -2.66), ((-20, 20), 3.0)):
        shift = (mm[0] / 1000, mm[1] / 1000, math.radians(deg))
        for free in (['N1'], ['N2'], ['N3'], []):
            look, to_odom, odom = look_at_start(free, shift)
            assert sorted(look.free(LOT.perp['N'], to_odom, odom)) == free


def test_unseen_slots_and_scans_from_another_place_are_not_free():
    look, to_odom, odom = look_at_start(['N2'])
    assert 'P1' not in look.free(LOT.perp['P'], to_odom, odom)  # 거리 밖 = 못 봄
    moved = compose(odom, (0.05, 0.0, 0.0))  # 스캔 뒤 5 cm 옮김
    assert look.free(LOT.perp['N'], to_odom, moved) == []
    look.update(scan(np.array(moved[:2]), []), moved, moved[:2], STEP)
    assert look.scans == 1  # 옮긴 자리에서 다시 모음


def test_free_slot_in_the_look_takes_the_perpendicular_row():
    d = LotDrive(LOT, 'front', 0.49, rows=ROWS)
    assert d.begin(ODOM0, 0.0, lambda name: ['N2'])
    assert (d.state, d.row, d.park_type) == ('PERP_SEARCH', 'N', 'front')
    assert d.calls == ['perp_search_N/start']
    pick = d.records[0]['decision']
    assert pick['choice'] == 'N' and pick['look'] == {'N': ['N2']}


def test_no_free_slot_goes_parallel_then_u_turn_onto_the_next_row():
    d = LotDrive(LOT, 'rear', 0.49, rows=ROWS)
    d.begin(ODOM0, 0.0, lambda name: [])
    assert (d.state, d.row, d.park_type) == ('ENTER', 'PAR', 'parallel')
    _, _, odom = run(d, ODOM0, d.start, ('ENTER',))
    assert d.calls == ['slot_search/start']
    d.on_search({'event': 'END', 'end': 'row end'}, odom)  # 평행 줄 다 참
    _, _, odom = run(d, odom, d.start, ('UTURN',), t_max=400.0)
    # U 턴 마지막 구간을 시작하며 P 줄 탐색을 켬 (도는 동안 첫 칸을 봄), 기준 = 탐색 선
    assert (d.state, d.row, d.park_type) == ('PERP_SEARCH', 'P', 'rear')
    assert d.calls[-1] == 'perp_search_P/start'
    line = search_line(LOT, LOT.perp['P'], d.offset)[1]
    node, frame = d.frames[-1]
    assert node == 'perp_search_P' and frame == pytest.approx(d.to_odom(d.join))
    assert d.join[1:] == pytest.approx(line[1:])  # 탐색 선 위, 선 방향
    first = min(float(q[0]) for q in LOT.perp['P'].divs[0])
    assert d.join[0] < first - d.offset  # 첫 칸 앞에서 선에 올라섬
    assert not d.joined(odom)  # 아직 도는 중: 입구 선 따라가기는 올라선 뒤
    _, _, odom = run(d, odom, d.start, ('PERP_SEARCH',), 0.0, 400.0, asked)
    assert d.calls[-1] == 'perp_search_P/stop'  # 길 끝: 탐색 노드에 알림
    assert d.state == 'PERP_SEARCH' and d.step(odom, 0.0) == (0.0, 0.0)  # 서서 기다림
    assert d.calls.count('perp_search_P/stop') == 1  # 한 번만 알림
    d.on_search({'event': 'END', 'end': 'stopped'}, odom, 'P')  # 탐색 노드: 빈 칸 없음
    assert d.state == 'EXITED'  # P 줄도 다 참 -> 출구


def test_rows_on_the_far_lane_only_start_with_the_u_turn():
    d = LotDrive(LOT, 'front', 0.49, rows=['P'])
    d.begin(ODOM0, 0.0)
    assert d.state == 'UTURN'


def test_perpendicular_rows_need_a_front_or_rear_park_type():
    with pytest.raises(ValueError):
        LotDrive(LOT, 'parallel', 0.49, rows=ROWS)


ARG = {
    'rows': 'N,PAR,P',
    'row': 'PAR',
    'park_type': 'front',
    'lead_max': '0.49',
    'entry_gear': '1',
    'pick': '1',
}


def test_sim_launch_adds_the_nodes_the_truth_kind_does_not_start():
    jit = (0.0, 0.0, 0.0)
    for slot, kind, added in (
        ('N2', 'perp', ['slot_search', 'slot_parallel']),
        ('B', None, ['perp_park']),
    ):
        arg = {**ARG, 'slot': slot}
        extra, _ = rows_case(LOT, arg, jit)
        assert extra.get('slot_kind') == kind
        assert float(extra['start_x']) == pytest.approx(LOT.start[0])  # 늘 입구 출발
        nodes = more_nodes(LOT, arg, extra, 0.0, False)
        names = [n for _, n, _, _ in nodes]
        assert names == ['perp_search_N', 'perp_search_P', *added]
        sides = {n: p['slot_side'] for _, n, _, p in nodes if 'slot_depth' in p}
        assert sides == {'perp_search_N': -1, 'perp_search_P': 1}  # 칸 쪽이 줄마다 다름


def test_without_rows_the_sim_launch_is_as_before():
    arg = {**ARG, 'rows': '', 'row': 'P', 'slot': 'P3'}
    nodes = more_nodes(LOT, arg, {'search': 'perp'}, 0.0, False)
    assert [(n, r) for _, n, r, _ in nodes] == [('perp_search', [])]
    assert more_nodes(LOT, arg, {'search': 'false'}, 0.0, False) == []
