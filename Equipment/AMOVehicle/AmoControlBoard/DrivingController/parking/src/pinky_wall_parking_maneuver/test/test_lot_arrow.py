"""src/pinky_wall_parking_maneuver/test/test_lot_arrow.py - lot_arrow (본 바닥 화살표) 단위 시험

역할: 카메라가 본 화살표를 지도 화살표와 짝짓고 지도 자세 오차를 내는 계산을 v28 지도로 확인한다.
      - 지도 화살표 = 입구, U 턴 둘 (머리 달린 토막), 출구. 짝 범위 = 머리 간격 절반 (0.33 m), 방향 45 deg
      - 정확히 놓인 로봇이 본 화살표 = 오차 0
      - 로봇을 믿는 자리보다 뒤 20 mm, 왼쪽 30 mm, 반시계 2 deg 에 놓으면 (손으로 놓은 오차) 본 화살표는
        지도 화살표보다 앞 +, 오른쪽, 시계 방향으로 벗어나 보임 (로봇 오차와 크기 같고 부호 반대)
      - 지도에 없는 자리의 화살표 모양 (가짜), 방향이 직각인 것은 짝 없음 (arrow None) 으로 기록
      - 출발 전에는 기록하지 않음
      - 늦게 온 화살표 기록은 지금 주행 자세 (pose) 를 덮지 않고 본 때 자세를 at 으로 남김
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_arrow.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import pytest  # 근삿값 비교
from lot_drive_helpers import MAP, ODOM0  # 지도, odom 원점

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_arrow import (  # 시험 대상
    gates,
    known_arrows,
)
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 상태 기계
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발


def started(real=None):
    """Return (LotDrive begun at odom ODOM0, to_odom of true map points): the robot
    was really placed at map pose real (None = exactly the start).
    """
    d = LotDrive(LOT, 'parallel', 0.49)
    d.begin(ODOM0, 0.0)
    real = real or LOT.start

    def to_odom(p):  # 참 지도 점 -> odom (로봇이 실제로 보는 자리)
        return compose(ODOM0, relative(real, (*p, 0.0)))[:2]

    return d, to_odom


def test_map_arrows_and_gates():
    arrows = known_arrows(LOT)
    assert set(arrows) == {'entry', 'uturn_0', 'uturn_1', 'exit'}
    assert arrows['entry'][1] == pytest.approx([1.58, 1.135])  # 머리
    far, turn = gates(arrows)
    assert far == pytest.approx(0.33, abs=0.005)  # U 턴 나오기 ~ 들어가기 머리 0.666
    assert math.degrees(turn) == pytest.approx(45.0)


def test_exact_start_sees_no_error():
    d, to_odom = started()
    tail, head = known_arrows(LOT)['entry']
    rec = d.see_arrow(to_odom(tail), to_odom(head), ODOM0)
    assert rec['event'] == 'arrow_seen' and rec['arrow'] == 'entry'
    assert rec['err'] == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)


def test_placement_error_shows_with_the_opposite_sign():
    x, y, yaw = LOT.start  # 방향 -x: 뒤 = +x, 왼쪽 = -y
    real = (x + 0.02, y - 0.03, yaw + math.radians(2.0))
    d, to_odom = started(real)
    tail, head = known_arrows(LOT)['entry']
    rec = d.see_arrow(to_odom(tail), to_odom(head), ODOM0)
    ahead, left, turn = rec['err']
    lever = 0.52 * math.radians(2.0)  # 머리까지 0.52 m 를 2 deg 돌려 본 옆 어긋남
    assert rec['arrow'] == 'entry'
    assert ahead == pytest.approx(0.02, abs=0.002)  # 로봇이 뒤 = 화살표가 앞에 보임
    assert left == pytest.approx(-0.03 - lever, abs=0.002)  # 로봇이 왼쪽·반시계
    assert turn == pytest.approx(-2.0, abs=0.05)


@pytest.mark.parametrize(
    ('tail', 'head'),
    [
        ((1.2, 1.135), (1.08, 1.135)),  # 지도에 없는 자리 (입구 머리에서 0.5 m)
        ((1.58, 1.255), (1.58, 1.135)),  # 입구 머리 자리지만 방향이 직각
    ],
)
def test_arrow_that_fits_no_map_arrow_is_recorded_unmatched(tail, head):
    d, to_odom = started()
    rec = d.see_arrow(to_odom(tail), to_odom(head), ODOM0)
    assert rec['arrow'] is None and rec['err'] is None


def test_nothing_is_recorded_before_the_start():
    d = LotDrive(LOT, 'parallel', 0.49)
    assert d.see_arrow((0.0, 0.0), (0.1, 0.0), ODOM0) is None and not d.records


def test_seen_arrow_is_recorded_in_map_coordinates():
    d, to_odom = started()
    tail, head = known_arrows(LOT)['exit']
    rec = d.see_arrow(to_odom(tail), to_odom(head), ODOM0)
    assert rec['arrow'] == 'exit'
    assert np.allclose(rec['seen'], [tail, head], atol=1e-3)


def test_late_arrow_record_keeps_the_drive_pose():
    d, to_odom = started()
    now = d.to_odom((LOT.start[0] - 0.1, LOT.start[1], LOT.start[2]))
    d.step(now, 1.0)  # 지금 자세 = 0.1 m 간 자리
    pose = d.pose
    tail, head = known_arrows(LOT)['entry']
    rec = d.see_arrow(to_odom(tail), to_odom(head), ODOM0)  # 출발 때 찍은 영상 (늦게)
    assert d.pose == pose  # 늦은 기록이 지금 자세를 덮지 않음
    assert rec['at'] == pytest.approx(list(LOT.start), abs=1e-3)  # 본 때 자세
