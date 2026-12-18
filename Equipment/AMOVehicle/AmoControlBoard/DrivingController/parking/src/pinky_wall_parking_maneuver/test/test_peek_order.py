"""src/pinky_wall_parking_maneuver/test/test_peek_order.py - 엿보기가 양쪽을 먼저 옮겨 보는지 단위 시험

역할: 엿보기 첫 쪽이 틀렸을 때 (그쪽 줄이 안 보임) 그 쪽에 머물러 길을 다 쓰지 않고, 먼저 반대쪽으로
      건너가 그쪽 줄을 보는지 확인한다 (12-16 실물 final_P5_x2_1: 아래 차로 첫 쪽 M (7 칸 참,
      선 끝 안 보임) 에 far 만큼 머물러 남은 길 0.54 < 0.71 -> 빈 P5 쪽 못 봄, 사용자 승인
      "순서 바꾸기"). 가짜 카메라 = test_peek_dwell 과 같음 (장면 선 토막), 아래 차로에서
      - M 나눔 선은 안 보여 주고, P 나눔 선은 올라타는 동안 안 보여 줌 (실물: P1~P4 물체가 가림)
        -> 첫 쪽 왼쪽 (기본), 머무르기 전에 오른쪽으로 건너가 P 확정, 주차 없이 (park 꺼짐) 출구
      - 고치기 전에는 왼쪽에 far 만큼 머문 뒤 건너가지 못함 (오른쪽 줄 기록 없음)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_peek_order.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import test_free_peek as peek  # 가짜 카메라 (장면 선 토막)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import compose  # 자세 곱
from test_lot_free import ALL, events, lap, show  # 한 바퀴 흉내


def named(prefix):
    return [
        (np.array(n['p0'], float), np.array(n['p1'], float))
        for n in peek.SCENE['lines']
        if n['name'].startswith(prefix)
    ]


def same(a, b):
    return np.allclose(a[0], b[0]) and np.allclose(a[1], b[1])


def reserve_lap(monkeypatch):
    """Peek lap: no M dividers; the P dividers hidden while joining the lower lane."""
    m_row, p_row = named('M_div'), named('P_div')
    rest = [ln for ln in peek.LINES if not any(same(ln, m) for m in m_row + p_row)]

    def cam(d, true, odom, t):
        if d.fpeek is None:
            d.use_peek(peek.FAR, peek.WIDE[1])
        joining = d.fturns >= 2 and d.fpeeked is not d.fline
        monkeypatch.setattr(peek, 'LINES', rest + ([] if joining else p_row))
        show(d, true, odom, ALL)
        segs = [
            (compose(odom, (*a, 0.0))[:2], compose(odom, (*b, 0.0))[:2], real)
            for a, b, real in peek.seen_parts(true)
        ]
        d.see_lines(segs, odom)

    return lap(None, cam)[0]


def lower(d, name):
    return [r for r in events(d, name) if r['state'] == 'TO_EXIT']


def test_both_sides_are_moved_to_before_any_dwell(monkeypatch):
    d = reserve_lap(monkeypatch)
    order = lower(d, 'peek_order')[0]
    assert order['first'] == 'left' and not order['seen']  # 실물 꼴: 표시 0
    moves = lower(d, 'peek')
    assert [r['shift'] > 0 for r in moves[:2]] == [True, False]  # 왼쪽 -> 오른쪽
    dwells = lower(d, 'peek_dwell')
    assert all(r['t'] > moves[1]['t'] for r in dwells)  # 머무르기는 건너간 뒤
    rows = [(r['side'], r['kind']) for r in lower(d, 'free_row')]
    assert ('right', 'perp') in rows, rows  # 반대쪽 P 줄 확정
    assert [r['arrow'] for r in events(d, 'free_arrow')] == list(ALL)
    assert d.state == 'EXITED' and not events(d, 'free_map')
