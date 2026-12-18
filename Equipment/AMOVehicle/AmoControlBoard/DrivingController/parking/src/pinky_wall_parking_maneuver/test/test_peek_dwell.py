"""src/pinky_wall_parking_maneuver/test/test_peek_dwell.py - 옮긴 자리에서 곧게 더 보기 단위 시험

역할: 좌우 엿보기 (lot_free_peek) 가 옮긴 쪽의 줄을 아직 확정하지 못했으면 그 옆 자리 그대로 곧게 더 가며
      보는지 (lot_peek_moves.peek_dwell), 그 사이 확정되면 바로 다음 움직임으로 가는지, 먼저 갈 쪽을 선에
      올라타는 동안 본 판단으로 고르는지 확인한다 (12-16 실물 arrowchk_peek_x2_4: M 줄 3 장).
      가짜 카메라 = test_free_peek 와 같은 장면 선 토막. 아래 왼쪽 M 나눔 선을
      - 한 번도 안 보여 주면: 아래 차로에서 오른쪽 먼저 (P 는 올라타는 동안 보임), 왼쪽 옮김 뒤 곧게 더
        보기 (옆 자리 그대로, 길이 = far 와 남은 길 - far 중 작은 것), 그래도 네 화살표로 EXITED
      - 곧게 더 보는 동안에만 보여 주면: 그 사이 확정되고, 곧게 더 보기 끝 전에 선으로 돌아오기 시작
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_peek_dwell.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import test_free_peek as peek  # 가짜 카메라 (장면 선 토막)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import compose  # 자세 곱
from test_lot_free import ALL, events, lap, show  # 한 바퀴 흉내

M_ROW = [n for n in peek.SCENE['lines'] if n['name'].startswith('M_div')]


def dwell_lap(monkeypatch, show_m):
    """Peek lap whose fake camera shows the M dividers only when show_m(d)."""
    rest = [
        (a, b)
        for a, b in peek.LINES
        if not any(np.allclose(a, m['p0']) and np.allclose(b, m['p1']) for m in M_ROW)
    ]
    m_lines = [(np.array(m['p0'], float), np.array(m['p1'], float)) for m in M_ROW]

    def cam(d, true, odom, t):
        if d.fpeek is None:
            d.use_peek(peek.FAR, peek.WIDE[1])
        monkeypatch.setattr(peek, 'LINES', rest + (m_lines if show_m(d) else []))
        show(d, true, odom, ALL)
        segs = [
            (compose(odom, (*a, 0.0))[:2], compose(odom, (*b, 0.0))[:2], real)
            for a, b, real in peek.seen_parts(true)
        ]
        d.see_lines(segs, odom)

    return lap(None, cam)[0]


def lower(d, name):
    return [r for r in events(d, name) if r['state'] == 'TO_EXIT']


def test_an_unconfirmed_side_is_watched_straight_on(monkeypatch):
    d = dwell_lap(monkeypatch, lambda d: False)
    assert lower(d, 'peek_order')[0]['first'] == 'right'
    assert [r['side'] for r in lower(d, 'free_row')] == ['right']
    move, dwell = lower(d, 'peek')[-1], lower(d, 'peek_dwell')[0]
    assert move['shift'] > 0 and abs(dwell['goal'][1] - move['goal'][1]) < 0.005
    assert abs(dwell['goal'][2] - move['goal'][2]) < 1e-6  # 곧게, 같은 옆 자리
    assert [r['arrow'] for r in events(d, 'free_arrow')] == list(ALL)
    assert d.state == 'EXITED' and not events(d, 'free_map')


def test_confirming_while_watching_moves_on_at_once(monkeypatch):
    d = dwell_lap(monkeypatch, lambda d: d.fdwell == 1)
    row = [r for r in lower(d, 'free_row') if r['side'] == 'left']
    assert row and row[0]['kind'] == 'perp'
    dwell, back = lower(d, 'peek_dwell')[0], lower(d, 'peek_back')[0]
    assert back['t'] == row[0]['t']  # 확정한 그 장에서 돌아오기 시작
    assert back['pose'][0] < dwell['goal'][0] - 0.01  # 곧게 더 보기 끝 전
    assert d.state == 'EXITED' and not events(d, 'free_map')
