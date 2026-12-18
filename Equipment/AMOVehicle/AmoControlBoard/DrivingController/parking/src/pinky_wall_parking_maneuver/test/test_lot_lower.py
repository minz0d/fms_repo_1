"""src/pinky_wall_parking_maneuver/test/test_lot_lower.py - U 턴 뒤 차로 고르기 단위 시험

역할: 입구 밖 0.4 m 출발 (v28), 줄 선택 룰 N,PAR,P,M + 차로 가운데 주행. 입구 차로가 다 차서 U 턴할 때 마지막
      U 턴 구간에서 라이다로 아래 차로 (P, M) 를 어떻게 달릴지 (lot_lower) 확인한다. 로봇 = 단륜차 (오차 없는 odom),
      라이다 보기 = 정해 준 칸 상태
      - P1 빈 칸 = 가운데에서는 못 닿음 -> P 탐색 선에 바로 올라섬 (지금의 U 턴 -> 탐색 선), 기록 lower
      - M2 빈 칸 = M 탐색 선에 바로 (M 도 x 0.495 에서 올라섬)
      - 앞 칸 넷이 참, P4 빈 칸 = 가운데 선 (출구 화살표 선) 으로 -> 올라선 뒤 P4 에 닿는 P 줄로
      - 다 참 = 가운데 선으로 출구 화살표 머리까지 -> EXITED
      - 줄 순서: 가운데 주행이 아니면 U 턴 뒤 줄은 하나만 (plan_rows moving=False)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_lower.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 오류 확인
from lot_drive_helpers import LEAD, MAP, ODOM0, run  # 지도, odom, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_look import slot_boxes  # 칸 이름
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_rows import plan_rows  # 줄 순서

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발 (x 2.10)
ROWS = ('N', 'PAR', 'P', 'M')


def lower(states):
    """Return a LotDrive driven through the full entry lane and the U-turn until it
    left the lane center choice (states {row: {slot: state}} of P / M, else taken).
    """
    d = LotDrive(LOT, 'front', 0.49, rows=ROWS)

    def eye(name, yaw):
        base = {s: 'taken' for s, _ in slot_boxes(LOT, name, yaw)}
        return {**base, **states.get(name, {})}

    d.use_center(eye, 0.01, LEAD)
    assert d.begin(ODOM0, 0.0)
    _, _, odom = run(d, ODOM0, LOT.start, ('ENTER', 'UTURN'), t_max=600.0)
    return d, odom


def picks(d):
    return [r['decision'] for r in d.records if r['event'] == 'row_pick']


def test_free_p1_is_joined_straight_from_the_uturn():
    d, _ = lower({'P': {'P1': 'free'}})
    rec = picks(d)[-1]
    assert rec['choice'] == 'P' and rec['rule'].startswith('lower: free slot P1')
    assert d.state == 'PERP_SEARCH' and d.calls[-1] == 'perp_search_P/start'
    assert d.join[0] < 0.60  # P1 앞 선 (x 0.60) 보다 먼저 탐색 선 위


def test_free_m2_is_joined_straight_on_the_m_row():
    d, _ = lower({'M': {'M2': 'free'}})
    rec = picks(d)[-1]
    assert rec['choice'] == 'M' and 'M2' in rec['rule']
    assert d.calls[-1] == 'perp_search_M/start' and d.join[0] < 0.75


def test_free_p5_behind_full_first_slots_goes_by_the_lane_center():
    d, odom = lower(
        {'P': {'P5': 'free'}}
    )  # P4 까지는 U 턴에서 바로 (탐색 시작 LEAD 앞)
    assert d.state == 'TO_EXIT' and d.lane == ['P', 'M']  # 가운데 선으로
    assert not picks(d)[1:]  # 아직 줄을 안 고름 (도는 중)
    run(d, odom, LOT.start, ('TO_EXIT',), t_max=600.0, until=lambda d: d.lane is None)
    rec = picks(d)[-1]
    assert (
        rec['choice'] == 'P'
        and rec['rule'] == 'center: slot P5 free at its last reach point'
    )
    at = next(r for r in d.records if r['event'] == 'row_pick')['pose']
    o = d.to_odom(at)  # 마지막 닿는 자리: 지금 닿고 몇 격자 뒤 못 닿음
    assert (
        d.reach('P', 'P5', o) and d.reach('P', 'P5', d.one_more(o, 3 * d.cell)) is None
    )
    assert d.state == 'PERP_SEARCH' and d.join[0] > 0.495


def test_full_exit_lane_drives_the_center_to_the_exit():
    d, odom = lower({})
    assert d.state == 'TO_EXIT' and d.lane_out
    run(d, odom, LOT.start, ('TO_EXIT',), t_max=900.0)
    assert d.state == 'EXITED'
    assert 'no reachable free slot' in d.records[-1]['reason']


def test_more_than_one_row_after_the_uturn_needs_the_lane_look():
    assert plan_rows(LOT, ROWS) == [['N', 'PAR'], ['P', 'M']]
    with pytest.raises(ValueError):
        plan_rows(LOT, ROWS, moving=False)
