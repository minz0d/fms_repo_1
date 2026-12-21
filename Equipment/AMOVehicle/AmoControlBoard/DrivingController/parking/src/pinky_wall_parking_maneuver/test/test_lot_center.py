"""src/pinky_wall_parking_maneuver/test/test_lot_center.py - 차로 가운데 주행·달리며 칸 보기 단위 시험

역할: 입구 밖 0.4 m 출발 (v28), 줄 선택 룰 N,PAR,P 로 차로 가운데를 달리며 줄을 고르는 순서 (lot_center) 와
      달리며 쌓는 라이다 보기 (lot_look) 를 확인한다. 로봇 = 단륜차 (오차 없는 odom)
      - 달리며 보기: 서서 보는 보기 (RowLook) 는 출발 자리에서 N 줄 먼 칸을 못 봄, 달리며 쌓으면 N 빈 칸·주차 칸과
        평행 칸을 맞게 봄 (가짜 스캔 = 칸마다 주차된 핑키 머리 원)
      - 빈 N5 = 닿음 -> N 줄 탐색 선에 N5 앞 선보다 먼저 올라섬. 빈 N7 = 출발 자리 (x 2.10) 에서 바로 판단하면
        닿고, 입구 화살표를 고친 자리 (x 2.0) 부터는 못 닿음 -> 지나감 기록, 다른 칸 다 참 -> 차로 끝에서
        U 턴. 직각 다 참 + 평행 모름 -> 마지막 줄 (평행) 로 차선 바꿈 (카메라가 판단)
      - 라이다 거리 끝 칸: 입구만 거리 안이고 칸 안 차가 거리 밖이면 free 가 아니라 unseen
      - 양쪽 다 빈 칸: 먼저 닿는 칸의 줄 (N4 앞 선 1.20 > A 앞 선 1.08 -> N, N2 0.90 < 1.08 -> 평행)
      - 판단 기록 (row_pick) 에 줄, 본 칸 상태, 지나친 칸
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_center.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 가짜 스캔
from lot_drive_helpers import LEAD, MAP, ODOM0, run  # 지도, odom, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_look import (  # 시험 대상
    LaneLook,
    RowLook,  # 서서 보기 (비교)
    slot_boxes,
)
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 크기
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발 (x 2.10)
ROWS = ('N', 'PAR', 'P')
HEAD, FAR, RAYS = (
    0.025,
    3.0,
    360,
)  # 주차 핑키 라이다 머리 반지름, 먼 벽, 빛 수 (test_lot_rows)


def scan(sensor, heads):
    """Return fake scan points (Nx2): RAYS rays hit the head circles or a far wall."""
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


def heads(free):
    """Return the map centers of the parked robots: every N and PAR slot but free."""
    return [
        np.array(b[:2])
        for name in ('N', 'PAR')
        for s, b in slot_boxes(LOT, name, math.pi)
        if s not in free
    ]


def to_odom(p):
    return compose(ODOM0, relative(LOT.start, p))


def look_along(look, free, xs):
    """Scan from the lane center at map x in xs (robot believed exactly there)."""
    parked = [np.array(to_odom((*h, 0.0))[:2]) for h in heads(free)]
    for x in xs:
        robot = to_odom((x, LOT.start[1], math.pi))
        for _ in range(3):  # 한 자리에서 min_hits 장
            look.update(scan(np.array(robot[:2]), parked), robot, robot[:2], 0.0)


def test_moving_look_sees_far_slots_a_standing_look_cannot():
    free = ['N5', 'N2']
    stand, move = RowLook(ObsParams()), LaneLook(ObsParams())
    look_along(stand, free, [2.1])
    robot = to_odom(LOT.start)
    assert 'N2' not in stand.free(LOT.perp['N'], to_odom, robot)  # 1.2 m 밖
    look_along(move, free, np.arange(2.1, 1.2, -0.05))
    n = move.states(LOT, 'N', to_odom, math.pi)
    assert n['N5'] == 'free' and n['N2'] == 'free'
    assert all(n[s] == 'taken' for s in ('N7', 'N6', 'N4', 'N3', 'N1'))
    assert set(move.states(LOT, 'PAR', to_odom, math.pi).values()) == {'taken'}


def test_slot_at_the_lidar_range_edge_is_unseen_not_free():
    look = LaneLook(ObsParams())
    look_along(look, [], [2.03])  # 다 주차: N2 차 (1.20 m) 는 거리 밖, 입구는 안
    n = look.states(LOT, 'N', to_odom, math.pi)
    assert n['N3'] == 'taken' and n['N2'] == 'unseen'
    assert not look.in_range(
        to_odom(slot_boxes(LOT, 'N', math.pi)[5][1][:3]), 0.18, 0.15
    )
    look_along(look, [], [1.85])  # 칸 전체가 거리 안 -> 차가 보임
    assert look.states(LOT, 'N', to_odom, math.pi)['N2'] == 'taken'


def center(states, lot=LOT):
    """Return a LotDrive (rows N,PAR,P, center on) whose look shows states
    {row: {slot: state}} (rows not given: all taken), begun at ODOM0.
    """
    d = LotDrive(lot, 'front', 0.49, rows=ROWS)

    def eye(name, yaw):
        base = {s: 'taken' for s, _ in slot_boxes(LOT, name, yaw)}
        return {**base, **states.get(name, {})}

    d.use_center(eye, 0.01, LEAD)
    assert d.begin(ODOM0, 0.0)
    assert d.state == 'ENTER' and d.lane == ['N', 'PAR']
    return d


def drive_lane(d):
    """Drive the lane center until a row is picked or the lane ended."""
    run(d, ODOM0, d.lot.start, ('ENTER',), until=lambda d: d.lane is None)


def pick(d):
    return next(r for r in d.records if r['event'] == 'row_pick')['decision']


def test_free_n5_is_reached_on_the_n_search_line_before_it():
    d = center({'N': {'N5': 'free'}})
    drive_lane(d)
    rec = pick(d)
    assert rec['choice'] == 'N' and d.state == 'PERP_SEARCH'
    assert rec['look']['N']['N5'] == 'free'
    assert d.join is not None and d.join[0] > 1.41  # N5 앞 선 (x 1.41) 보다 먼저
    assert d.calls == ['perp_search_N/start']


def test_free_n7_next_to_the_entrance_is_passed():
    d = center({'N': {'N7': 'free'}})  # 탐색 시작 (N7 앞 선 x 1.71 + LEAD) 에 못 닿음
    drive_lane(d)
    passed = [r for r in d.records if r['event'] == 'slot_passed']
    assert [(r['row'], r['slot']) for r in passed] == [('N', 'N7')]
    assert not any(r['event'] == 'row_pick' for r in d.records)


def test_free_n7_is_passed_and_the_lane_ends_in_the_uturn():
    fixed = load_lot(MAP, back=0.3)  # 판단 자리 = 입구 화살표를 고치는 곳 (WSL x 2.01)
    d = center({'N': {'N7': 'free'}}, fixed)
    drive_lane(d)
    passed = [r for r in d.records if r['event'] == 'slot_passed']
    assert [(r['row'], r['slot']) for r in passed] == [('N', 'N7')]
    assert not any(r['event'] == 'row_pick' for r in d.records)
    assert d.state == 'UTURN'  # 차로 끝: 지금과 같은 U 턴


def test_unseen_slot_is_left_to_the_camera_at_its_last_reach_point():
    d = center({'PAR': {'A': 'unseen', 'B': 'unseen', 'C': 'unseen'}})
    drive_lane(d)
    rec = pick(d)
    assert (
        rec['choice'] == 'PAR'
        and 'slot A unseen, camera decides at its last' in rec['rule']
    )
    at = next(r for r in d.records if r['event'] == 'row_pick')['pose'][0]
    assert (
        at < d.lot.start[0] - 0.3
    )  # 출발 직후가 아님 (예전: 마지막 줄을 바로 카메라로)
    o = d.to_odom((at, 1.135, math.pi))
    assert (
        d.reach('PAR', 'A', o)
        and d.reach('PAR', 'A', d.one_more(o, 3 * d.cell)) is None
    )
    assert d.state == 'ENTER' and d.records[-1]['event'] == 'enter'
    assert d.records[-1]['lead'] > 0  # 평행 탐색 시작 (첫 나눔 선 앞) 에 닿음


def test_both_rows_free_take_the_slot_reached_first():
    d = center({'N': {'N4': 'free'}, 'PAR': {'A': 'free'}})
    drive_lane(d)
    assert pick(d)['choice'] == 'N'  # N4 앞 선 1.20 이 A 앞 선 1.08 보다 먼저
    d = center({'N': {'N2': 'free'}, 'PAR': {'A': 'free'}})
    drive_lane(d)
    assert pick(d)['choice'] == 'PAR'  # N2 앞 선 0.90 은 A 뒤


def test_weak_return_in_a_slot_is_unseen_not_free():
    look = LaneLook(ObsParams())
    look_along(look, ['N2'], [1.85])  # N2 비어 보임
    assert look.states(LOT, 'N', to_odom, math.pi)['N2'] == 'free'
    robot = to_odom((1.85, LOT.start[1], math.pi))
    parked = [np.array(to_odom((*h, 0.0))[:2]) for h in heads([])]  # N2 에도 차
    for k, want in ((1, 'unseen'), (2, 'unseen'), (3, 'taken')):  # 스침 각: 1~2 장만
        look.update(scan(np.array(robot[:2]), parked), robot, robot[:2], 0.0)
        assert look.states(LOT, 'N', to_odom, math.pi)['N2'] == want, k
