"""src/pinky_wall_parking_maneuver/test/test_free_near_join.py - 곧게 고칠 때 가까운 자리에 올라탐

역할: 화살표 한 바퀴 (use_free) 에서 입구 화살표를 조금 옆·조금 돌아간 채로 보았을 때 (12-16 실물
      peek_x2_5: 꼬리 (1.7306, 1.1457), 머리 (1.5965, 1.1434) = 옆 약 1 cm, 1 도), 곧게 고치는 길이
      계획기가 닿는 가장 가까운 선 자리로 가는지 확인한다. 한쪽으로만 꺾는 길 (꺾는 화살표용) 은 로봇
      진행선과 화살표 선이 만나는 먼 자리 (x 1.30) 로만 가서 위 차로 엿보기 자리가 모자랐다.
      - 올라타는 길 끝이 화살표 꼬리보다 뒤 (입구 쪽) 이고, 믿을 거리 (0.355 m) 보다 짧음
      - 그 뒤 한 바퀴가 화살표만으로 출구 머리까지 감 (지도 길 안 씀)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_free_near_join.py
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

# --- 시험 도움 ---------------------------------------------------------------------
from test_lot_free import ALL, ARROWS, FAR, NEAR, SIDE, events, lap

SEEN = dict(ARROWS, entry=((1.7306, 1.1457), (1.5965, 1.1434)))  # 실물에서 본 입구


def cam(d, true, odom, t):
    """Fake camera: the entry arrow as the real run saw it, the others true."""
    for name in ALL:
        rel = [relative(true, (*p, 0.0)) for p in SEEN[name]]
        if all(NEAR < r[0] < FAR and abs(r[1]) < SIDE for r in rel):
            d.see_arrow(*[compose(odom, r)[:2] for r in rel], odom)


def test_a_straight_fix_joins_the_arrow_line_at_the_nearest_point():
    d, _ = lap((), cam)
    (join,) = events(d, 'free_join')[:1]
    assert join['arrow'] == 'entry'
    assert join['goal'][0] > ARROWS['entry'][0][0]  # 꼬리보다 입구 쪽에서 올라탐
    assert join['length'] < FAR
    assert not events(d, 'free_map') and d.state == 'EXITED'
