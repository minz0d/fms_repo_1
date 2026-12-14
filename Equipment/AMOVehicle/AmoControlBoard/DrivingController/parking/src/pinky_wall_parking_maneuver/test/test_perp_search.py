"""src/pinky_wall_parking_maneuver/test/test_perp_search.py

직각 칸 찾기 3b 시험 (perp_find, lot_perp.search_line, lot_drive 의 PERP_SEARCH)

역할: 1. 탐색 출발 기준 선 (오른쪽 칸 줄: 나눔 선 x 0.50 / 0.65 / 0.80, 입구 y -0.175, 깊이 0.18) 에서
         칸 둘, 중심·입구·방향, 라이다 점이 든 칸 = 찬 칸, 차로 쪽·나란한 선·간격 다른 선은 안 씀
      2. 지도 v28 탐색 길: N = 입구에서 마지막 칸 지나 한 칸, M·P = U 턴 끝에서 출구 화살표 머리 (출구 차로)
      3. lot_drive: PERP_SEARCH 에서 지도 길을 탐색 속도로 달림, 확정 -> PERP_PARK -> PARKED,
         끝까지 없으면 N = U 턴 (PERP_FULL 뒤 UTURN), M = EXITED
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_perp_search.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 줄별 시험
from lot_drive_helpers import MAP, ODOM0, run  # 지도, odom 원점, 단륜차

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 허용 값
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_perp import (  # 직각 줄
    perp_slot,  # 칸 정답
    perp_start,  # 차로 선
    search_line,  # 시험 대상
)
from pinky_wall_parking_maneuver.perp_find import find_perp  # 시험 대상

FP, Q0, DEPTH, W = FusionParams(), 0.175, 0.18, 0.15


def across(x, q0=Q0, q1=Q0 + DEPTH, side=1):
    """Return a line (theta, d, s0, s1) across +x at x from q0 to q1 on the side."""
    th = math.pi / 2  # e = (0, 1), n = (-1, 0): 점 = (-d, s)
    ys = sorted((-side * q0, -side * q1))
    return th, -x, ys[0], ys[1]


@pytest.fixture(scope='module')
def lot():
    return load_lot(MAP)


def test_two_slots_between_three_dividers():
    lines = [
        across(0.5),
        across(0.65),
        across(0.8),
        (0.0, 0.0, 0.3, 1.0),
    ]  # + 나란한 선
    a, b = find_perp(lines, 1, W, DEPTH, FP)
    assert (a.cx, b.cx) == pytest.approx((0.575, 0.725))
    assert a.cy == pytest.approx(-(Q0 + DEPTH / 2)) and a.q0 == pytest.approx(Q0)
    assert math.degrees(a.yaw) == pytest.approx(-90.0) and a.free and b.free


def test_partly_seen_divider_keeps_the_entrance_and_left_side():
    lines = [across(0.5, q0=Q0 + 0.05), across(0.65)]  # 한 선은 입구 쪽 50 mm 못 봄
    (a,) = find_perp(lines, 1, W, DEPTH, FP)
    assert a.q0 == pytest.approx(Q0)
    (b,) = find_perp([across(0.5, side=-1), across(0.65, side=-1)], -1, W, DEPTH, FP)
    assert b.cy == pytest.approx(Q0 + DEPTH / 2) and math.degrees(b.yaw) == 90.0


def test_object_inside_makes_it_occupied_and_odd_lines_are_skipped():
    lines = [across(0.5), across(0.65)]
    (a,) = find_perp(lines, 1, W, DEPTH, FP, occ=[(0.57, -0.26)])
    assert not a.free
    assert find_perp([across(0.5), across(0.60)], 1, W, DEPTH, FP) == []  # 간격 다름
    assert (
        find_perp([across(0.5, side=-1), across(0.65, side=-1)], 1, W, DEPTH, FP) == []
    )


def test_search_lines_of_v28(lot):
    off = 0.07  # 입구에서 차로 쪽으로 (시험 값)
    for r, last, exits in (('N', 0.54, False), ('M', 1.7, True), ('P', 1.7, True)):
        row = lot.perp[r]
        s0, s1, ex = search_line(lot, row, off)
        x, y, yaw, depth, _ = perp_slot(row, row.slots[0])
        mouth = y - math.copysign(depth / 2, math.sin(yaw))  # 칸 입구 (차로 쪽)
        lane = perp_start(row, row.slots[0])[1]  # 차로 선
        assert s1[0] == pytest.approx(last) and ex == exits
        assert abs(s1[1] - mouth) == pytest.approx(off)  # 입구에서 off
        assert abs(s1[1] - lane) < abs(mouth - lane)  # 입구와 차로 선 사이
        assert s0[1] == pytest.approx(lane) and s0[2] == s1[2]
    assert search_line(lot, lot.perp['N'], off)[0] == pytest.approx(lot.start)


def test_perp_search_finds_then_parks(lot):
    d = LotDrive(lot, 'rear', 0.49, row='P', search=True)
    assert d.begin(ODOM0, 0.0) and d.state == 'PERP_SEARCH'
    assert d.calls == ['perp_search/start'] and d.follow.trackers  # 지도 길
    v, _ = d.step(ODOM0, 0.1)
    assert 0.0 < v <= d.cruise  # 탐색 속도
    d.on_search({'event': 'DONE', 'goal': {'start': [0.5, 0.0]}})
    assert d.state == 'PERP_PARK' and d.step(ODOM0, 0.2) is None  # 멈추고 주차 노드에
    d.on_park('DONE')
    assert d.state == 'PARKED'


@pytest.mark.parametrize('row, last', [('N', 'UTURN'), ('M', 'EXITED')])
def test_full_row_after_search(lot, row, last):
    d = LotDrive(lot, 'front', 0.49, row=row, search=True)
    d.begin(ODOM0, 0.0)
    poses, _, odom = run(
        d, ODOM0, d.start, ('PERP_SEARCH',), 0.0, 200.0, lambda d: d.asked
    )
    assert d.state == 'PERP_SEARCH' and d.calls[-1] == 'perp_search/stop'  # 길 끝
    d.on_search({'event': 'END', 'end': 'stopped'}, odom)  # 탐색 노드: 빈 칸 없음
    assert d.state == last
    end = d.line[1]
    assert math.hypot(poses[-1][0] - end[0], poses[-1][1] - end[1]) < 0.01
    assert any(
        r['event'] == ('row_full' if row == 'N' else 'exited') for r in d.records
    )
