"""src/pinky_wall_parking_maneuver/test/test_lot_arrow_turn.py - 첫 U 턴 화살표로 자세 고치기 단위 시험

역할: 입구 밖 0.4 m 출발 (v28), 줄 선택 룰 N,PAR,P,M, 화살표 고치기 (use_arrows) 를 켜고 첫 꺾음 화살표
      (uturn_0) 로 꺾기 전에 지도 자세를 고치는 순서 (lot_arrow_turn) 를 확인한다. 로봇 = 단륜차, 참 움직임은
      odom 보다 2 % 더 가고 0.001 rad/s 더 돎 (odom 오차), 카메라 = 화살표 두 끝이 로봇 앞 0.16~0.355 m, 옆
      0.12 m 안이면 참 자리의 화살표를 한 장씩 봄 (시험용 가짜 카메라, see = 보여 줄 화살표 이름)
      - 차로 가운데 주행: 첫 꺾음 화살표가 보이면 차로 끝 전에 확정해 고침 -> U 턴 시작에서 믿는 자세와 참
        자세가 5 mm, 0.5 deg 안. 안 보이면 기록 arrow None 을 남기고 고치지 않은 채 그대로 U 턴 (출구까지)
      - 둘째 꺾음 (uturn_1)·출구 화살표: 출구 차로 가운데 주행에서 확정하면 고치고 남은 길을 다시 냄 -> 출구에서
        믿는 자세가 1 cm 안. 못 보면 기록 arrow None 을 남기고 지도 길 그대로 EXITED (사용자 12-15)
      - 줄 끝 (N 탐색 끝 x 0.54) 에서 아직 못 고쳤으면 곧게 더 가며 봄 (arrow_approach): 보이면 고치고 꺾음,
        안 보이면 첫 U 턴에 올라탈 수 있는 마지막 자리까지 가서 안 고친 채 꺾음
      - 고치기를 끄면 (기록만) 줄 끝에서 바로 꺾음 (예전과 같음)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_arrow_turn.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
from lot_drive_helpers import DT, LEAD, MAP, ODOM0  # 지도, odom, 주기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_arrow import known_arrows  # 지도 화살표
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_look import slot_boxes  # 칸 이름
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발 (x 2.10)
ROWS = ('N', 'PAR', 'P', 'M')
K, TOL = 6, 0.005  # 확정 장 수·허용 (탐색과 같음)
NEAR, FAR, SIDE = 0.16, 0.355, 0.12  # 가짜 카메라가 보는 앞 거리, 옆 거리
SCALE, BIAS = 1.02, 0.001  # 참 움직임 = odom 보다 2 % 더, 0.001 rad/s 더 돎
ALL = ('entry', 'uturn_0', 'uturn_1', 'exit')
ARROWS = known_arrows(LOT)


def taken(name, yaw):
    """Fake lidar look: every slot of row name taken."""
    return {s: 'taken' for s, _ in slot_boxes(LOT, name, yaw)}


def lot_drive(center=True, fix=True, rows=ROWS):
    """Return a LotDrive (rows, every slot taken in the lidar look) begun at ODOM0,
    arrow fixes on (fix) or record only.
    """
    d = LotDrive(LOT, 'front', 0.49, rows=rows)
    if center:
        d.use_center(taken, 0.01, LEAD)
    if fix:
        d.use_arrows(K, TOL)
    assert d.begin(ODOM0, 0.0)
    return d


def show(d, true, odom, see):
    """Fake camera: show d the arrows named in see that are in view of true."""
    for name in see:
        tail, head = ARROWS[name]
        rel = [relative(true, (*p, 0.0)) for p in (tail, head)]
        if all(NEAR < r[0] < FAR and abs(r[1]) < SIDE for r in rel):
            d.see_arrow(*[compose(odom, r)[:2] for r in rel], odom)


def go(d, see, states, state=None, odom=ODOM0, true=None, drift=True):
    """Drive d (true map pose true, odom odom) while its state is in states.
    Return (true, odom, belief error at the first tick in state: (m, rad)).
    """
    true = true or LOT.start
    scale, bias = (SCALE, BIAS) if drift else (1.0, 0.0)
    t, err = 0.0, None
    while d.state in states and t < 600.0:
        show(d, true, odom, see)
        v, w = d.step(odom, t)
        if d.state == state and err is None:
            p = d.to_map(odom)
            err = (
                math.hypot(p[0] - true[0], p[1] - true[1]),
                abs(math.remainder(p[2] - true[2], math.tau)),
            )
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        x, y, a = true
        k = scale * v * DT
        true = (
            x + k * math.cos(a),
            y + k * math.sin(a),
            a + (w + bias * (v != 0)) * DT,
        )
        t += DT
    return true, odom, err


def fixes(d):
    return [r for r in d.records if r['event'] == 'arrow_fix']


def test_first_uturn_arrow_fixes_the_pose_before_the_turn():
    d = lot_drive()
    _, _, err = go(d, ALL, ('ENTER', 'UTURN', 'TO_EXIT'), 'UTURN')
    names = [r['arrow'] for r in fixes(d)]
    assert names == ['entry', 'uturn_0', 'uturn_1', 'exit']
    fix = fixes(d)[1]
    assert fix['state'] == 'ENTER' and fix['pose'][0] > 0.45  # 차로 끝 (0.415) 전
    assert err[0] < 0.005 and err[1] < math.radians(0.5)
    assert d.state == 'EXITED'


def test_unseen_first_uturn_arrow_is_recorded_and_the_drift_stays():
    d = lot_drive()
    _, _, err = go(d, ('entry', 'exit'), ('ENTER', 'UTURN', 'TO_EXIT'), 'UTURN')
    passed = fixes(d)[1]
    assert passed['arrow'] is None and passed['rule'].startswith('uturn_0')
    assert err[0] > 0.01  # 입구에서 고친 뒤 쌓인 오차 그대로
    assert d.state == 'EXITED'


def test_lower_arrows_fix_the_pose_on_the_exit_lane():
    d = lot_drive()
    true, odom, _ = go(d, ALL, ('ENTER', 'UTURN', 'TO_EXIT'))
    later = {r['arrow']: r for r in fixes(d)[2:]}
    assert set(later) == {'uturn_1', 'exit'}
    assert later['uturn_1']['state'] == 'TO_EXIT' and later['uturn_1']['pose'][1] > 0.6
    assert later['exit']['state'] == 'TO_EXIT'
    p = d.to_map(odom)  # 출구에서 믿는 자세 = 참 자세 (못 보면 7 cm 넘게 밀림, 아래)
    assert math.hypot(p[0] - true[0], p[1] - true[1]) < 0.01
    assert d.state == 'EXITED'


def test_unseen_lower_arrows_are_recorded_and_the_map_way_goes_on():
    d = lot_drive()
    true, odom, _ = go(d, ('entry', 'uturn_0'), ('ENTER', 'UTURN', 'TO_EXIT'))
    rules = [r['rule'] for r in fixes(d)[2:]]
    assert [r['arrow'] for r in fixes(d)[2:]] == [None, None]
    assert rules[0].startswith('uturn_1') and rules[1].startswith('exit')
    p = d.to_map(odom)
    assert math.hypot(p[0] - true[0], p[1] - true[1]) > 0.05  # 고치지 않은 밀림
    assert d.state == 'EXITED'


def test_fix_off_records_only_and_turns_at_the_lane_end():
    d = lot_drive(fix=False)
    go(d, ALL, ('ENTER', 'UTURN', 'TO_EXIT'))
    assert all(r['event'] != 'arrow_approach' for r in d.records)
    assert not fixes(d)  # 본 기록 (arrow_seen) 만
    assert any(r['event'] == 'arrow_seen' for r in d.records)
    assert d.state == 'EXITED'


def row_end(see):
    """Drive the entry (no lane center) onto the N search line, then end the row at
    its search end (x 0.54, the robot placed there exactly); return d after the
    first U-turn leg started (or the drive left UTURN).
    """
    d = lot_drive(center=False, rows=('N',))
    true, odom, _ = go(d, ('entry',), ('ENTER',), drift=False)
    assert d.state == 'PERP_SEARCH'
    end = (0.54, d.line[0][1], math.pi)  # N 탐색 끝
    odom = d.to_odom(end)
    d.on_search({'event': 'END', 'end': 'row end'}, odom)
    go(d, see, ('UTURN',), odom=odom, true=end, drift=False)
    return d


def test_row_end_drives_on_to_see_the_first_uturn_arrow():
    d = row_end(('uturn_0',))
    events = [r['event'] for r in d.records]
    assert 'arrow_approach' in events
    fix = fixes(d)[1]
    assert fix['arrow'] == 'uturn_0' and fix['state'] == 'UTURN'
    assert events.index('arrow_approach') < events.index('uturn_leg')


def test_row_end_unseen_arrow_turns_at_the_last_joinable_pose():
    d = row_end(())
    approach = next(r for r in d.records if r['event'] == 'arrow_approach')
    assert approach['goal'][0] < 0.54  # 탐색 끝보다 더 감
    passed = fixes(d)[1]
    assert passed['arrow'] is None and passed['rule'].startswith('uturn_0')
    leg = next(r for r in d.records if r['event'] == 'uturn_leg')
    assert abs(leg['pose'][0] - approach['goal'][0]) < 0.01  # 그 자리에서 꺾음
