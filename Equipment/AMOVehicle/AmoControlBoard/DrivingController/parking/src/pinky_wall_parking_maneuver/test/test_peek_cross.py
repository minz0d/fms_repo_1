"""src/pinky_wall_parking_maneuver/test/test_peek_cross.py - 반대쪽으로 건너는 엿보기 옮김

역할: 아래 차로에서 오른쪽으로 옮긴 뒤 왼쪽으로 건너는 둘째 옮김 (옆 2 x shift) 이 길을 찾는지 확인한다.
      12-16 실물 peek_x2_6: 지도 (0.8109, 0.3014), 방향 -0.05 도에서 한 far (0.3548 m) 앞 목표는 길이
      없어 (앞으로만 가는 최소 거리 0.363 m) M 줄을 놓쳤다.
      - 방향 -2 ~ +2 도 모두 옮김 길이 있고, 길이 없던 방향에서는 far 넘어 가까운 자리 (1.5 cm 안 더)
      - 길이 있던 방향 (+1 도) 은 예전과 같은 far 앞 목표
      - far 앞 목표 길에 물체가 있으면 더 앞 자리를 찾고, 그 옆 거리가 다 막히면 옮김 실패 -> 그쪽 곧게 더
        보기는 안 함 (목록에서 빠짐)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_peek_cross.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
from lot_drive_helpers import ODOM0  # odom 원점

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_peek_moves import DWELL, MOVE  # 목록 종류
from test_free_peek import FAR, WIDE  # 실물 카메라 값
from test_lot_free import LOT, events  # 지도, 기록

SHIFT = 0.0686  # 실물 엿보기 옆 옮김 (12-16 기록)


def lower_lane(yaw_deg):
    """Return a drive on the lower lane line at the right shift, heading yaw_deg."""
    d = LotDrive(LOT, 'parallel', 0.49)
    d.use_free(6, 0.005)
    d.use_peek(FAR, WIDE[1])
    assert d.begin(ODOM0, 0.0)
    p, a = d.to_odom((0.0, 0.37, 0.0)), d.to_odom((1.0, 0.37, 0.0))
    d.fline = (np.array(p[:2]), np.subtract(a[:2], p[:2]))
    d.fturns, d.points = 2, np.zeros((0, 2))
    return d, d.to_odom((0.8109, 0.37 - SHIFT, math.radians(yaw_deg)))


def test_the_crossing_move_always_finds_a_way():
    for yaw in (-2.0, -1.0, -0.05, 0.0, 1.0, 2.0):
        d, odom = lower_lane(yaw)
        assert d.peek_move(odom, SHIFT, 1), yaw
        (move,) = events(d, 'peek')
        ahead = move['goal'][0] - 0.8109
        assert abs(move['goal'][1] - (0.37 + SHIFT)) < 1e-3
        assert FAR - 1e-3 < ahead < FAR + 0.015, (yaw, ahead)
    assert abs(ahead - FAR) < 1e-3  # 길이 있던 방향은 예전 목표 그대로


def test_a_failed_move_drops_its_straight_look():
    d, odom = lower_lane(0.0)
    wall = [
        (x, 0.47) for x in np.arange(0.9, 1.7, 0.01)
    ]  # 왼쪽 옮김 자리를 다 막음 (지도)
    d.points = np.array([d.to_odom((*q, 0.0))[:2] for q in wall])
    d.fpeeked, d.frows, d.ffound, d.fstep = d.fline, {1: [], -1: []}, {}, 'peek'
    d.fmoves = [(SHIFT, 1, MOVE), (SHIFT, 1, DWELL), (0.0, 0, MOVE)]
    d.peek_step(odom)
    assert events(d, 'peek_way') and not events(d, 'peek_dwell')
