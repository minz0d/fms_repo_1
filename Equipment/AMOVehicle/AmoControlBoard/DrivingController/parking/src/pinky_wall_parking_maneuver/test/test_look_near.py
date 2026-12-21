"""src/pinky_wall_parking_maneuver/test/test_look_near.py - 다시 볼 때 본 입구 쪽으로 붙기 시험

역할: 12-17 사용자 14:30 카드 ("본 선이 가리키는 자리까지 붙는 설계") 확인. 실물 final_M6_x2_1: 아래
      차로 왼쪽 M 줄 입구는 엿보기 선에서 옆 0.21 m = 시야 밖. 비스듬히 옮겨 갈 때 3 장만 보이고, 후진해
      엿보기 선을 곧게 0.72 m 달려도 0 장 -> 출구. 가짜 카메라는 옆을 넉넉히 보므로, 아래 차로 왼쪽
      판단은 처음 SEEN 장 뒤로는 입구가 옆 NEAR 안에 있을 때만 나도록 흉내 (row_marks 바꿔치기).
      - 후진해 다시 볼 자리 = 본 입구 - offset (엿보기 선보다 멂) -> M 줄 확정 -> M6 주차
      - 고치기 전 (엿보기 선으로 후진) 에는 확정 못 하고 출구
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_look_near.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 시험 도구 ---------------------------------------------------------------------
import test_free_park as fpark  # 가짜 노드 한 바퀴
from test_lot_free import events  # 기록

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import lot_free_peek  # 시험 대상

LEFT, SEEN = 1, 3  # 실물 final_M6_x2_1: 비스듬히 볼 때 왼쪽 판단 3 장
NEAR = 0.10  # 입구가 옆으로 이 안일 때만 보임 (실물: 0.21 안 보임, P 0.097 보임)
WHY = 'peek: row not settled'


def far_row(monkeypatch):
    """Let the lower lane's left row be seen only from near it after SEEN marks."""
    real, cam, now = lot_free_peek.row_marks, fpark.camera, {'n': 0}

    def camera(d, true, odom):
        now['on'], now['at'] = d.state == 'TO_EXIT', np.asarray(odom[:2], float)
        now['gather'], now['join'] = (
            d.fstep in ('peek', 'leg', 'back'),
            d.fstep == 'join',
        )
        cam(d, true, odom)

    def fake(segs, p, u, *rest):
        marks = real(segs, p, u, *rest)
        if now['on'] and now['join']:
            marks.pop(-LEFT, None)  # 실물처럼 올라타는 동안 오른쪽 안 보임 = 왼쪽 먼저
        if now['on'] and LEFT in marks:
            now['n'] += now['gather']
            off = float(np.array([-u[1], u[0]]) @ (now['at'] - np.asarray(p, float)))
            if now['n'] > SEEN and marks[LEFT][1] - off > NEAR:
                del marks[LEFT]
        return marks

    monkeypatch.setattr(fpark, 'camera', camera)
    monkeypatch.setattr(lot_free_peek, 'row_marks', fake)


def test_the_look_back_goes_near_the_row_the_marks_point_to(monkeypatch):
    far_row(monkeypatch)
    d = fpark.park_lap({'M6'})
    backs = [r for r in events(d, 'park_back') if r['reason'] == WHY]
    assert [(r['state'], r['side']) for r in backs] == [('TO_EXIT', 'left')]
    assert backs[0]['shift'] > d.peek_shift() + d.free[1]  # 엿보기 선보다 멀리 붙음
    rows = [r for r in events(d, 'free_row') if r['state'] == 'TO_EXIT']
    (left,) = [r for r in rows if r['side'] == 'left']
    assert abs(backs[0]['shift'] - (left['entrance'] - d.offset)) < 0.02  # 탐색 선
    assert left['t'] > backs[0]['t']  # 붙어서 다시 본 뒤 확정
    assert d.state == 'PARKED'
    assert fpark.found(d)[0][:2] == list(fpark.slot_center('M6'))[:2]
