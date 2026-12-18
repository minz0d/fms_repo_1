"""src/pinky_wall_parking_maneuver/test/test_lot_arrow_fix.py - 입구 화살표로 자세 고치기 단위 시험

역할: 출발 뒤 입구 화살표를 보고 지도 자세를 고친 다음 줄로 가는 순서 (lot_arrow, lot_drive) 를 v28 지도,
      입구 밖 0.4 m 출발로 확인한다. 로봇 = 단륜차 (오차 없는 odom), 카메라 = 로봇 앞 SEE m 안에 화살표
      머리가 들어오면 참 자리의 화살표를 한 장씩 봄 (시험용 가짜 카메라)
      - 손으로 놓은 오차 (뒤 20 mm, 왼쪽 30 mm, 반시계 2 deg) 가 화살표 확정 뒤 1 mm, 0.1 deg 안으로 줄고
        평행 탐색 시작에 그만큼 가까이 섬. 고치기를 끄면 (기록만) 놓은 오차가 그대로 남음
      - 확정 전에는 곧게만 감 (w = 0), k 장이 모이기 전에는 고치지 않음, 흩어진 k 장 (tol 밖) 은 확정 아님
      - 화살표를 끝내 못 보면 꼬리 (원래 출발 자리) 에서 고치지 않고 출발 (기록 arrow None)
      - 줄 선택 룰 (rows): 출발 때 받은 look 은 고친 뒤 줄을 고를 때 쓰임
      - 꼬리에서 출발 (entry_back 0) 이면 기다리지 않고 바로 출발
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_arrow_fix.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import pytest  # 근삿값 비교
from lot_drive_helpers import DT, MAP, ODOM0  # 지도, odom 원점, 주기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_arrow import known_arrows, settled  # 시험 대상
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 상태 기계
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발
K, TOL, SEE = (
    6,
    0.005,
    0.35,
)  # 확정 장 수·허용 (탐색과 같음), 가짜 카메라가 보는 앞 거리
X, Y, YAW = LOT.start  # 방향 -x: 뒤 = +x, 왼쪽 = -y
OFF = (X + 0.02, Y - 0.03, YAW + math.radians(2.0))  # 손으로 놓은 오차


def run(d, real, see=True, look=None):
    """Drive d (begun at ODOM0, really placed at map pose real) through the entrance
    run, showing it the entry arrow once its head is within SEE ahead. Return (true
    map pose, commands) when the run ended (state left ENTER or the wait is over).
    """
    d.begin(ODOM0, 0.0, look)
    tail, head = known_arrows(LOT)['entry']
    odom, t, cmds = ODOM0, 0.0, []
    while d.wait is not None and t < 60.0:
        true = compose(real, relative(ODOM0, odom))
        ahead = relative(true, (*head, 0.0))[0]
        if see and 0.0 < ahead < SEE:
            pts = [compose(ODOM0, relative(real, (*p, 0.0)))[:2] for p in (tail, head)]
            d.see_arrow(*pts, odom)
        v, w = d.step(odom, t)
        cmds.append((v, w))
        x, y, a = odom
        odom, t = (
            (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT),
            t + DT,
        )
    return compose(real, relative(ODOM0, odom)), cmds, odom


def gap(d, true, odom):
    """Return (distance m, angle rad) between the believed and the true map pose."""
    p = d.to_map(odom)
    return math.hypot(p[0] - true[0], p[1] - true[1]), abs(
        math.remainder(p[2] - true[2], math.tau)
    )


def fixing(**kw):
    d = LotDrive(LOT, kw.pop('park_type', 'parallel'), 0.49, **kw)
    d.use_arrows(K, TOL)
    return d


def test_placement_error_is_fixed_before_the_lane_change():
    d = fixing()
    true, cmds, odom = run(d, OFF)
    dist, turn = gap(d, true, odom)
    assert dist < 0.001 and turn < math.radians(0.1)
    events = [r['event'] for r in d.records if r['event'] != 'arrow_seen']
    assert events == ['arrow_wait', 'arrow_fix', 'start', 'enter']
    fix = next(r for r in d.records if r['event'] == 'arrow_fix')
    assert fix['arrow'] == 'entry' and fix['err'][2] == pytest.approx(-2.0, abs=0.05)
    assert all(abs(w) < 1e-9 for _, w in cmds[:-1])  # 확정 전에는 곧게만
    assert d.state == 'ENTER' and d.wait is None  # 고친 자리에서 차선 바꿈 시작


def test_without_the_fix_the_placement_error_stays():
    d = LotDrive(LOT, 'parallel', 0.49)  # 기록만 (use_arrows 안 부름)
    true, _, odom = run(d, OFF)
    assert d.records[0]['event'] == 'start' and d.wait is None
    assert gap(d, true, odom)[0] == pytest.approx(math.hypot(0.02, 0.03), abs=1e-6)


def test_arrow_never_seen_departs_from_the_tail_unfixed():
    d = fixing()
    true, _, odom = run(d, OFF, see=False)
    fix = next(r for r in d.records if r['event'] == 'arrow_fix')
    assert fix['arrow'] is None and not d.fixed and d.state == 'ENTER'
    tail = known_arrows(LOT)['entry'][0]
    assert np.hypot(*(np.array(d.to_map(odom)[:2]) - tail)) < 0.005  # 믿는 자리 = 꼬리
    assert gap(d, true, odom)[0] > 0.02  # 놓은 오차 그대로


def test_fewer_than_k_frames_or_scattered_frames_do_not_confirm():
    hits = [(0.02, -0.03, 0.0)] * (K - 1)
    assert settled(hits, K, TOL) is None
    assert settled([*hits, (0.02, -0.03, 0.0)], K, TOL) == pytest.approx(hits[0])
    assert settled([*hits, (0.02, -0.03 + 3 * TOL, 0.0)], K, TOL) is None  # 튄 한 장
    assert (
        settled([(9.0, 9.0, 0.0), *hits, hits[0]], K, TOL) is not None
    )  # 옛 장은 밀려남


def test_row_rule_uses_the_start_look_after_the_fix():
    asked = []

    def look(name):  # 출발 때 본 줄: N 줄에 빈 칸 있음
        asked.append(name)
        return ['N4']

    d = fixing(park_type='front', rows=('N', 'PAR', 'P'))
    run(d, OFF, look=look)
    start = next(r for r in d.records if r['event'] == 'start')
    assert asked == ['N'] and start['decision']['choice'] == 'N'
    assert d.state == 'PERP_SEARCH' and d.fixed


def test_start_on_the_tail_does_not_wait():
    d = LotDrive(load_lot(MAP), 'parallel', 0.49)
    d.use_arrows(K, TOL)
    d.begin(ODOM0, 0.0)
    assert d.wait is None and d.records[0]['event'] == 'start' and d.state == 'ENTER'
