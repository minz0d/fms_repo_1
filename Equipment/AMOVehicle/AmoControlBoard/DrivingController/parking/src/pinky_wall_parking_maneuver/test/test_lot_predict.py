"""src/pinky_wall_parking_maneuver/test/test_lot_predict.py - 늦은 odom 앞당기기 단위 시험

역할: lot_predict.CmdLog 가 odom 에 찍힌 시각부터 보낸 명령으로 지금 자리를 맞게 내는지 (곧게, 호, 명령
      바뀜, 시각 모름), 그리고 2 배 (0.08 m/s) 로 줄 옮김 S 자 (0.37 m 앞 0.11 m 옆) 를 0.3 s 늦은 odom 으로
      따라갈 때 앞당기면 끝 방향이 줄과 나란한지 (앞당기지 않으면 5 deg 넘게 넘침) 확인한다 (단륜차 모의).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_predict.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from collections import deque  # 늦은 odom
from dataclasses import replace  # 2 배 속도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근삿값

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams, PathFollower  # 추종
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 완만한 길
from pinky_wall_parking_maneuver.lot_predict import CmdLog  # 시험 대상
from pinky_wall_parking_maneuver.lot_route import forward  # 최단 길

DT = 0.05  # 노드 주기 (20 Hz)


def test_straight_then_arc_from_the_odom_time():
    log = CmdLog()
    log.sent(9.0, 0.5, 0.0)  # odom 전에 끝남 = 안 씀
    log.sent(10.0, 0.1, 0.0)
    log.sent(11.0, 0.1, 0.5)
    x, y, a = log.now_pose((0.0, 0.0, 0.0), 10.5, 12.0)
    r = 0.1 / 0.5  # 호 반지름
    assert x == pytest.approx(0.05 + r * math.sin(0.5))
    assert y == pytest.approx(r * (1 - math.cos(0.5)))
    assert a == pytest.approx(0.5)
    assert len(log.log) == 2  # 9.0 은 버림


def test_unknown_or_future_odom_time_is_left_as_is():
    log = CmdLog()
    log.sent(1.0, 0.1, 0.2)
    assert log.now_pose((1.0, 2.0, 3.0), None, 2.0) == (1.0, 2.0, 3.0)
    assert log.now_pose((1.0, 2.0, 3.0), 2.5, 2.0) == (1.0, 2.0, 3.0)


def follow(plan, lag, predict):
    """Follow plan's S path at 2x on a unicycle whose odom arrives lag s late; return
    the end yaw (deg).
    """
    cp = replace(CarParams(), v_max=0.08, v_slow=0.04)
    pf = PathFollower(plan((0.0, 0.0, 0.0), (0.37, -0.11, 0.0), cp), cp)
    pose, t, log = (0.0, 0.0, 0.0), 0.0, CmdLog()
    late = deque([(t, pose)] * round(lag / DT + 1))
    while not pf.done and t < 30.0:
        odom_t, odom = late[0]
        seen = log.now_pose(odom, odom_t, t) if predict else odom
        v, w = pf.step(seen)
        log.sent(t, v, w)
        x, y, a = pose
        pose = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        t += DT
        late.append((t, pose))
        late.popleft()
    return math.degrees(pose[2])


@pytest.mark.parametrize('lag', [0.25, 0.3, 0.35])
def test_late_odom_overshoots_unless_moved_on(lag):
    assert abs(follow(forward, lag, False)) > 5.0  # 지금 (12-15 실물 19 deg)
    assert abs(follow(gentle, lag, True)) < 1.0
