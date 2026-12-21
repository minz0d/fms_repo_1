"""src/pinky_wall_parking_maneuver/test/test_lot_row_end.py - 직각 줄 끝에서 기다리기 시험

역할: 주차장 주행 (LotDrive) 은 직각 줄의 지도 길 끝에서 스스로 줄을 끝내지 않고, 탐색 노드에 알린 뒤 서서 그
      노드의 답 (DONE = 마지막 칸 확정, END = 빈 칸 없음) 을 기다린다. 줄 끝 판단은 탐색 노드 한 곳
      (confirm_run.Hold), 줄 끝 뒤 흐름은 after_row 한 곳. (test_lot_rows 에서 나눔: 200 줄 규칙)
실행: python3 -m pytest src/pinky_wall_parking_maneuver/test/test_lot_row_end.py
"""

# --- 시험 도우미 -------------------------------------------------------------------
from lot_drive_helpers import MAP, ODOM0, asked, run  # 지도, odom 원점, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도

LOT = load_lot(MAP)
ROWS = ['N', 'PAR', 'P']
END = {'event': 'END', 'end': 'stopped: row end on the map'}  # 탐색 노드: 빈 칸 없음


def at_road_end():
    """Drive the N row search to the end of its map road; return (drive, odom)."""
    d = LotDrive(LOT, 'front', 0.49, rows=ROWS)
    d.begin(ODOM0, 0.0, lambda name: ['N1'])
    _, _, odom = run(d, ODOM0, d.start, ('PERP_SEARCH',), 0.0, 400.0, asked)
    return d, odom


def test_the_road_end_tells_the_search_node_once_and_waits_standing():
    d, odom = at_road_end()
    assert d.state == 'PERP_SEARCH' and d.calls[-1] == 'perp_search_N/stop'
    for _ in range(50):  # 답이 올 때까지 서 있음
        assert d.step(odom, 0.0) == (0.0, 0.0)
    assert d.state == 'PERP_SEARCH' and d.calls.count('perp_search_N/stop') == 1


def test_a_confirm_at_the_road_end_parks_and_other_rows_are_ignored():
    d, odom = at_road_end()
    d.on_search({'event': 'DONE'}, odom, 'P')  # 다른 줄 노드의 기록
    d.on_search(END, odom, 'P')
    assert d.state == 'PERP_SEARCH'  # 내 줄 노드의 답만 기다림
    d.on_search({'event': 'DONE'}, odom, 'N')  # 마지막 칸을 마저 보고 확정
    assert d.state == 'PERP_PARK' and d.step(odom, 0.0) is None  # 주차 노드에 넘김


def test_a_full_row_ends_only_on_the_search_nodes_answer():
    d, odom = at_road_end()
    d.on_search(END, odom, 'N')
    assert d.state == 'UTURN' and d.records[-2]['event'] == 'row_full'  # 화살표 길로
    d.on_search({'event': 'DONE'}, odom, 'N')  # 줄이 끝난 뒤의 기록은 안 씀
    assert d.state == 'UTURN'


def test_the_next_row_search_asks_again_at_its_own_end():
    d = LotDrive(LOT, 'rear', 0.49, rows=ROWS)
    d.begin(ODOM0, 0.0, lambda name: [])  # 본 빈 칸 없음: 평행 줄부터
    _, _, odom = run(d, ODOM0, d.start, ('ENTER',))
    d.on_search({'event': 'END', 'end': 'row end'}, odom)  # 평행 줄 다 참
    _, _, odom = run(d, odom, d.start, ('UTURN',), t_max=400.0)
    assert d.state == 'PERP_SEARCH' and not d.asked  # P 줄 새 탐색
    _, _, odom = run(d, odom, d.start, ('PERP_SEARCH',), 0.0, 400.0, asked)
    assert d.calls[-1] == 'perp_search_P/stop'
    d.on_search(END, odom, 'P')
    assert d.state == 'EXITED'  # 출구 차로의 줄 끝 = 출구
