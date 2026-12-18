"""src/pinky_wall_parking_maneuver/test/test_free_corner.py - 모서리로 꺾음 화살표 확정 단위 시험

역할: 머리가 화면 밖이어도 따라가는 선이 끝나는 모서리와 꺾인 선으로 꺾음 화살표를 모으는지 확인한다
      (12-16 실물 arrowchk_peek_x2_3: 세로 구간에서 5 cm 옆으로 달려 둘째 꺾음 화살표를 5 장만 봄).
      - 한 장의 판단 (free_corner.corner_mark): ㄱ 자 = 모서리와 꺾인 쪽, 따라가는 선의 끝이 화면에서 잘린
        끝이면 없음, T 자 (양쪽으로 나감)·십자 (따라가는 선이 이어짐) 는 없음, 꺾인 선이 모서리에서 떨어져
        있으면 없음
      - 한 바퀴: 가짜 카메라가 둘째 꺾음 화살표의 머리를 한 번도 안 보여 줘도 (장면 선 토막만) 네 화살표로
        EXITED, 지도 대비책 없음. 모서리 보기를 안 쓰면 (선 기록에 short 없음 = 예전 화살표 노드) 지도 길
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_free_corner.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import test_free_peek as peek  # 가짜 카메라 (장면 선 토막)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_corner import corner_mark  # 한 장 판단
from pinky_wall_parking_maneuver.pose_math import compose  # 자세 곱
from test_lot_free import ALL, events, lap, show  # 한 바퀴 흉내

GATE, SHORT = math.radians(45.0), 0.03  # 짝 각, 선 뽑기가 잡는 가장 짧은 선
P, U = (0.0, 0.0), (1.0, 0.0)  # 따라가는 선
BODY = ((0.1, 0.02), (0.3, 0.02), (False, True))  # 몸통 선 (5 cm 옆 어긋남은 상관없음)
SEEN = (
    'entry',
    'uturn_0',
    'exit',
)  # 머리까지 보여 주는 화살표 (uturn_1 은 머리 안 보임)
LINES = [  # 장면의 모든 선 (화살표 포함)
    (np.array(ln['p0'], float), np.array(ln['p1'], float)) for ln in peek.SCENE['lines']
]


def mark(*more, body=BODY):
    return corner_mark([body, *more], P, U, GATE, SHORT)


def test_a_line_end_with_one_line_leaving_is_a_turn_corner():
    x, v = mark(((0.305, 0.025), (0.3, 0.1), (True, False)))  # 머리 쪽은 화면 밖
    assert np.hypot(*(x - (0.3047, 0.02))) < 0.002 and v[1] > 0.99
    x, v = mark(((0.3, -0.09), (0.3, 0.02), (False, True)))  # 오른쪽으로 꺾임
    assert np.hypot(*(x - (0.3, 0.02))) < 1e-9 and v[1] < -0.99


def test_no_corner_where_the_line_is_cut_or_goes_on_or_both_sides_leave():
    turn = ((0.3, 0.02), (0.3, 0.1), (True, False))
    assert mark(turn, body=(BODY[0], BODY[1], (False, False))) is None  # 화면에서 잘림
    assert mark(((0.3, -0.08), (0.3, 0.1), (False, False))) is None  # T 자
    assert (
        mark(turn, ((0.3, 0.02), (0.3, -0.08), (True, False))) is None
    )  # T 자 (두 선)
    assert mark(turn, ((0.31, 0.02), (0.35, 0.02), (True, False))) is None  # 십자
    assert mark(((0.3, 0.06), (0.3, 0.12), (True, False))) is None  # 모서리에서 떨어짐
    assert mark() is None


def corner_lap(monkeypatch, short):
    monkeypatch.setattr(peek, 'LINES', LINES)

    def cam(d, true, odom, t):
        show(d, true, odom, SEEN)
        segs = [
            (compose(odom, (*a, 0.0))[:2], compose(odom, (*b, 0.0))[:2], real)
            for a, b, real in peek.seen_parts(true)
        ]
        d.see_floor(segs, odom, t, short)

    return lap(None, cam)[0]


def test_the_corner_confirms_a_turn_arrow_whose_head_is_never_seen(monkeypatch):
    d = corner_lap(monkeypatch, SHORT)
    arrows = events(d, 'free_arrow')
    assert [r['arrow'] for r in arrows] == list(ALL)
    assert [r['turn'] for r in arrows] == [False, True, True, False]
    assert d.state == 'EXITED' and not events(d, 'free_map')


def test_without_the_corner_rule_the_unseen_head_falls_back_to_the_map(monkeypatch):
    d = corner_lap(monkeypatch, None)
    assert [r['arrow'] for r in events(d, 'free_arrow')][:2] == ['entry', 'uturn_0']
    assert events(d, 'free_map')
