"""src/pinky_wall_parking_maneuver/test/test_free_park.py - 엿보기로 찾은 줄 탐색·주차 잇기 시험 (2b)

역할: 화살표 한 바퀴 + 엿보기 (test_free_peek 의 가짜 카메라) 에 use_park 를 켜고, 칸에 물체 (라이다 점) 를
      두어 가짜 탐색·주차 노드와 함께 돌림. 가짜 직각 탐색 = 빈 칸 가운데가 카메라 앞 0.16~0.355 m 에 들면
      DONE, 멈추라면 END. 가짜 평행 탐색 = 빈 칸이 있으면 DONE, 없으면 END (노드가 몰고 가는 길은 흉내 안 냄).
      - 위 차로 N 에 빈 칸 하나 -> 그 칸 주차, N 이 다 차면 라이다로 건너뛰고 평행 줄 -> 평행 주차
      - 위 차로가 다 차면 화살표 넷으로 아래 차로 -> P 빈 칸 주차
      - 다 차면 지금처럼 출구 화살표 머리에서 EXITED (지도 길 안 씀)
      - 탐색이 못 찾은 줄의 후진 (N -> 평행 -> U 턴 화살표) 은 test_park_back (노드 주행 흉내)
      가짜 카메라 = 화살표도 사다리꼴 시야 (실물 카메라 계산, test_free_peek) 안에 다 들 때 보임
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_free_park.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import test_lot_free as free_lap  # 가짜 라이다 벽
from lot_drive_helpers import DT, ODOM0  # odom, 주기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_rows import row_full  # 다 찬 줄
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세
from test_free_peek import FAR, NEAR, WIDE, seen_parts  # 가짜 카메라
from test_lot_free import ALL, ARROWS, LOT, TOL, K, events  # 한 바퀴

PERP_X = (0.675, 0.825, 0.975, 1.125, 1.335, 1.485, 1.635)  # 칸 1~7 가운데 x
ROWS = {'N': 0.87, 'M': 0.69, 'P': 0.13}  # 직각 줄 칸 가운데 y
PAR = {'A': 0.96, 'B': 0.72, 'C': 0.48}  # 평행 칸 가운데 x (y 1.385)
LANES = {0: {'left': 'N', 'right': 'PAR'}, 2: {'left': 'M', 'right': 'P'}}
CAR = (0.07, 0.11)  # 직각 칸 안 물체 (줄 방향 폭, 깊이), 평행은 돌려 놓음


def slot_center(name):
    if name in PAR:
        return PAR[name], 1.385, 0.0
    return PERP_X[int(name[1]) - 1], ROWS[name[0]], math.pi / 2


def box(c, size):
    """Outline points of a box at c, size (along x, along y)."""
    a, b = size
    t = np.arange(0.0, 1.0, 0.01 / max(a, b))
    edges = [(x, 0.0) for x in t] + [(x, 1.0) for x in t]
    edges += [(0.0, y) for y in t] + [(1.0, y) for y in t]
    return np.array([(c[0] + (x - 0.5) * a, c[1] + (y - 0.5) * b) for x, y in edges])


def every(row):
    if row == 'PAR':
        return list(PAR)
    return [f'{row}{i}' for i in range(1, 8)]


def in_view(q):
    """Return True if q (robot frame) is in the fake camera trapezoid."""
    half = WIDE[0] + (WIDE[1] - WIDE[0]) * (q[0] - NEAR) / (FAR - NEAR)
    return NEAR < q[0] < FAR and abs(q[1]) < half


def camera(d, true, odom):
    """Fake camera: whole arrows and floor line parts in the view (test_free_peek)."""
    for name in ALL:
        rel = [relative(true, (*p, 0.0)) for p in ARROWS[name]]
        if all(in_view(q) for q in rel):
            d.see_arrow(*[compose(odom, q)[:2] for q in rel], odom)
    segs = [
        (compose(odom, (*a, 0.0))[:2], compose(odom, (*b, 0.0))[:2], real)
        for a, b, real in seen_parts(true)
    ]
    d.see_lines(segs, odom)


def park_lap(free, sure=None):
    """Drive the lap with objects in every slot but free; fake search and park nodes
    (the search confirms the free slots in sure, None = all). Return the drive.
    """
    taken = [s for r in ('N', 'M', 'P', 'PAR') for s in every(r) if s not in free]
    old = free_lap.WALLS
    free_lap.WALLS = np.vstack(
        [old] + [box(slot_center(s), CAR[::-1] if s in PAR else CAR) for s in taken]
    )
    try:
        return run(free if sure is None else sure)
    finally:
        free_lap.WALLS = old


def run(free):
    d = LotDrive(LOT, 'parallel', 0.49)
    d.use_free(K, TOL)
    d.use_peek(FAR, WIDE[1])
    d.use_park('front', (0.15, 0.18), (0.24, 0.13))
    odom, true, t = ODOM0, LOT.start, 0.0
    d.points = free_lap.lidar(true, odom)
    assert d.begin(ODOM0, 0.0)
    while t < 300.0 and d.state not in ('PARKED', 'EXITED', 'FAIL'):
        d.points = free_lap.lidar(true, odom)
        camera(d, true, odom)
        fake_nodes(d, true, odom, free)
        cmd = d.step(odom, t) if d.state not in ('PAR_PARK', 'PERP_PARK') else None
        v, w = cmd or (0.0, 0.0)
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        x, y, a = true
        k = free_lap.SCALE * v * DT
        a += (w + free_lap.BIAS * (v != 0)) * DT
        true = (x + k * math.cos(a), y + k * math.sin(a), a)
        t += DT
    return d


def fake_nodes(d, true, odom, free):
    """Fake perp_search_<side>, slot_search and the parking nodes."""
    row = LANES.get(d.fturns, {}).get(d.row)
    if d.state in ('PAR_PARK', 'PERP_PARK'):
        return d.on_park('DONE')
    if d.state == 'PAR_SEARCH':
        got = [s for s in every('PAR') if s in free]
        rec = {'event': 'DONE', 'goal': list(slot_center(got[0]))} if got else None
        return d.on_search(rec or {'event': 'END', 'end': 'row end'}, odom)
    if d.state != 'PERP_SEARCH':
        return None
    for s in (s for s in free if row and s.startswith(row) and s not in PAR):
        ahead = relative(true, slot_center(s))[0]
        if NEAR <= ahead <= FAR:
            rec = {'event': 'DONE', 'goal': list(slot_center(s)), 'slot': s}
            return d.on_search(rec, odom, d.row)
    stop = f'{d.search_node}/stop'
    if stop in d.calls:
        d.calls.remove(stop)
        d.on_search({'event': 'END', 'end': 'row end'}, odom, d.row)


def found(d):
    return [r['goal'] for r in events(d, 'slot_found')]


def test_a_free_slot_in_the_first_row_is_searched_and_parked():
    d = park_lap({'N3'})
    (row,) = events(d, 'park_row')
    assert (row['side'], row['kind']) == ('left', 'perp')
    assert d.state == 'PARKED' and found(d)[0][:2] == [0.975, 0.87]


def test_a_full_row_is_skipped_by_the_lidar_and_the_other_side_parks():
    d = park_lap({'B'})
    skips = events(d, 'park_skip')
    assert [(s['side'], s['kind']) for s in skips] == [('left', 'perp')]
    (row,) = events(d, 'park_row')
    assert (row['side'], row['kind']) == ('right', 'par')
    assert d.state == 'PARKED' and found(d)[0][0] == 0.72


def test_a_full_upper_lane_leads_by_the_arrows_to_the_lower_row():
    d = park_lap({'P5'})
    assert not events(d, 'free_map')
    assert [r['arrow'] for r in events(d, 'free_arrow')] == list(ALL[:3])
    assert d.state == 'PARKED' and found(d)[0][:2] == [1.335, 0.13]


def test_a_full_lot_exits_at_the_exit_arrow_head():
    d = park_lap(set())
    assert not events(d, 'park_row') and not events(d, 'free_map')
    assert d.state == 'EXITED' and d.records[-1]['reason'] == 'free: exit arrow head'


def test_the_full_check_needs_an_object_in_every_slot_width():
    p, u, robot = (0.0, 0.0), (1.0, 0.0), (0.0, 0.0)
    cars = np.array([(x, 0.25) for x in np.arange(0.0, 1.0, 0.1)])
    assert row_full(cars, p, u, robot, 1, 0.2, (0.15, 0.18), 1.0)
    gap = cars[np.abs(cars[:, 0] - 0.5) > 0.1]  # 0.4 ~ 0.6 비움
    assert not row_full(gap, p, u, robot, 1, 0.2, (0.15, 0.18), 1.0)
    assert not row_full(cars, p, u, robot, -1, 0.2, (0.15, 0.18), 1.0)  # 다른 쪽
    assert not row_full(None, p, u, robot, 1, 0.2, (0.15, 0.18), 1.0)
