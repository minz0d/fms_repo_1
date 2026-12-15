"""src/pinky_wall_parking_maneuver/test/test_slot_skip_drive.py - 계획 실패 뒤 주차장 주행 시험

역할: 주차 노드가 칸 앞에서 경로를 못 만들면 (상태 'FAIL no path (이유)') 주차장 주행 (LotDrive) 이 멈추지 않고
      같은 줄 탐색을 그 자리부터 다시 시작하는지 확인한다 (slot_skip.LotSkip).
      - 직각 (줄 규칙 3b): PERP_PARK -> PERP_SEARCH, 그 줄 탐색 노드 start, 판단 기록 after_plan_fail
      - 직각 줄 길 끝에서 실패: 남은 길 없음 = 줄 끝 -> U 턴 (판단 기록 남김)
      - 평행: PAR_PARK -> PAR_SEARCH, slot_search start
      - 그대로 FAIL: 정렬 실패·멈춤 (칸 안·들어가는 중일 수 있음), 3a (지도 정답 칸 하나뿐)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_slot_skip_drive.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 글별 시험
from lot_drive_helpers import MAP, ODOM0, asked, run  # 지도, odom 원점, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도

LOT = load_lot(MAP)
ROWS = ['N', 'PAR', 'P']
NO_WAY = 'FAIL no path (slot blocked)'


def perp_at_slot(t_max=20.0, until=None):
    """Search the N row (row rule) for t_max, confirm a slot; return (drive, odom)."""
    d = LotDrive(LOT, 'front', 0.49, rows=ROWS)
    d.begin(ODOM0, 0.0, lambda name: ['N1'])
    _, _, odom = run(d, ODOM0, d.start, ('PERP_SEARCH',), 0.0, t_max, until)
    d.on_search({'event': 'DONE'}, odom, 'N')
    d.step(odom, t_max)
    assert d.state == 'PERP_PARK'
    return d, odom


def test_perp_plan_failure_searches_the_row_again():
    d, odom = perp_at_slot()
    d.on_park(NO_WAY)
    assert d.state == 'PERP_SEARCH' and d.calls[-1] == 'perp_search_N/start'
    rec = d.records[-1]['decision']
    assert rec['name'] == 'after_plan_fail' and rec['choice'] == 'next_slot'
    assert NO_WAY in rec['rule']
    _, _, odom = run(d, odom, d.start, ('PERP_SEARCH',), 20.0, 400.0, asked)
    assert d.calls[-1] == 'perp_search_N/stop'  # 다시 달려 길 끝에서 다시 물음
    d.on_search({'event': 'END', 'end': 'stopped: row end on the map'}, odom, 'N')
    assert d.state == 'UTURN'  # 다른 빈 칸 없음: 예전처럼 U 턴


def test_perp_plan_failure_at_the_road_end_turns():
    d, _ = perp_at_slot(400.0, asked)  # 마지막 칸을 길 끝에서 확정
    d.on_park('FAIL no path (start blocked)')
    assert d.state == 'UTURN'
    full = next(r for r in d.records if r['event'] == 'row_full')
    again = next(r for r in d.records if r['event'] == 'search_again')
    assert full['reason'] == 'no way left on the row (search again)'
    assert again['decision']['choice'] == 'next_slot'


def test_parallel_plan_failure_searches_the_row_again():
    d = LotDrive(LOT, 'parallel', 0.49)
    d.begin(ODOM0, 0.0)
    run(d, ODOM0, LOT.start, ('ENTER',))
    d.on_search({'event': 'DONE', 'goal': {'odom': [0, 0, 0]}})
    assert d.state == 'PAR_PARK'
    d.on_park('FAIL no path')
    assert d.state == 'PAR_SEARCH' and d.calls[-1] == 'slot_search/start'
    assert d.records[-1]['decision']['name'] == 'after_plan_fail'
    d.on_search({'event': 'DONE', 'goal': {'odom': [0.2, 0, 0]}})
    assert d.state == 'PAR_PARK'  # 다음 칸 확정 -> 다시 주차


@pytest.mark.parametrize('text', ['FAIL align limit', 'STOP odom timeout', 'FAIL'])
def test_other_park_failures_still_stop(text):
    d, _ = perp_at_slot()
    d.on_park(text)
    assert d.state == 'FAIL' and text in d.records[-1]['reason']


def test_map_slot_without_search_still_stops():
    d = LotDrive(LOT, 'front', 0.49, row='N')  # 3a: 지도 정답 칸
    d.begin(ODOM0, 0.0)
    d.on_park(NO_WAY)
    assert d.state == 'FAIL' and NO_WAY in d.records[-1]['reason']
