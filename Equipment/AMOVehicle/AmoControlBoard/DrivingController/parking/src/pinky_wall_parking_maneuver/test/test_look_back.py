"""src/pinky_wall_parking_maneuver/test/test_look_back.py - 못 정한 쪽을 후진해 다시 보기 시험

역할: 12-17 사용자 12:29 말 ("상단에서 해본 방식이라 하단에서도 적용") 확인. 실물 final_P5_x2_8: 아래
      차로 P1~P4 물체, 오른쪽에 붙어 달린 길이 짧아 P 줄 판단이 4 장 (확정 6 장) 뿐 -> 출구. 가짜 카메라는
      선을 넉넉히 보므로, 처음 지나갈 때 아래 차로 오른쪽 판단을 4 장까지만 내도록 흉내 (row_marks 바꿔치기).
      - 엿보기 끝에 오른쪽이 판단은 났는데 미확정 -> 그쪽 엿보기 선으로 후진, 다시 보며 확정 -> P5 주차
      - 선이 한 장도 안 보인 쪽은 후진하지 않음 (빈 주차장 한 바퀴는 그대로)
      - 12-17 실물 final_B_x2_5 (사용자 카드 13:41 "이 설계로 진행"): 위 차로 왼쪽 (N) 이 미확정인 채
        오른쪽 평행 줄이 확정 -> 평행 탐색 전에 왼쪽을 후진해 다시 봄 -> N 탐색 (N3 빔)
      - 그 줄이 라이다로 다 찼으면 다시 안 봄 (사용자 카드 15:01, 실물 final_M6_x2_2 의 P 줄):
        N 이 다 찬 B 배치는 후진 없이 평행 탐색 -> B 주차
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_look_back.py
"""

# --- 시험 도구 ---------------------------------------------------------------------
import test_free_park as fpark  # 가짜 노드 한 바퀴
from test_lot_free import events  # 기록

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import lot_free_peek  # 시험 대상

LEFT, RIGHT, SEEN = 1, -1, 4  # 실물 final_P5_x2_8: 오른쪽 판단 4 장
WHY = 'peek: row not settled'


def looks(d):
    return [
        (r['state'], r['side']) for r in events(d, 'park_back') if r['reason'] == WHY
    ]


def few_marks(monkeypatch, state='TO_EXIT', side=RIGHT):
    """Let the first pass of the lane (state) give only SEEN marks on side."""
    real, cam, now = lot_free_peek.row_marks, fpark.camera, {'n': 0}

    def camera(d, true, odom):
        now['first'] = d.state == state and not looks(d)
        now['gather'] = d.fstep in ('peek', 'leg')
        cam(d, true, odom)

    def fake(*args):
        marks = real(*args)
        if now['first'] and side in marks:
            now['n'] += now['gather']
            if now['n'] > SEEN:
                del marks[side]
        return marks

    monkeypatch.setattr(fpark, 'camera', camera)
    monkeypatch.setattr(lot_free_peek, 'row_marks', fake)


def test_a_side_seen_but_not_settled_is_looked_at_again(monkeypatch):
    few_marks(monkeypatch)
    d = fpark.park_lap({'P5'})
    assert looks(d) == [('TO_EXIT', 'right')]
    (back,) = [r for r in events(d, 'park_back') if r['reason'] == WHY]
    assert back['length'] > d.cp.step
    rows = [r for r in events(d, 'free_row') if r['state'] == 'TO_EXIT']
    assert [r['side'] for r in rows if r['t'] > back['t']] == [
        'right'
    ]  # 다시 보며 확정
    assert d.state == 'PARKED'
    assert fpark.found(d)[0][:2] == list(fpark.slot_center('P5'))[:2]


def test_a_side_with_no_line_seen_is_not_looked_at_again():
    d = fpark.park_lap({'N3'})
    assert looks(d) == [] and d.state == 'PARKED'


def judged(d):
    """Return [(side, record)] of the rows judged for a search, in time order."""
    kinds = ('park_row', 'park_skip')
    return [(r['side'], r['event']) for r in d.records if r['event'] in kinds]


def test_a_row_the_lidar_shows_full_is_not_looked_at_again(monkeypatch):
    few_marks(monkeypatch, 'ENTER', LEFT)
    d = fpark.park_lap({'B'})  # N 줄은 물체로 다 참
    skips = [(r['state'], r['side'], r['rule']) for r in events(d, 'look_skip')]
    assert looks(d) == [] and skips == [('ENTER', 'left', 'lidar: full')]
    assert judged(d)[0] == ('right', 'park_row') and d.state == 'PARKED'
    assert fpark.found(d)[0][:2] == list(fpark.slot_center('B'))[:2]


def test_the_row_settled_by_the_look_back_is_searched_first(monkeypatch):
    few_marks(monkeypatch, 'ENTER', LEFT)
    d = fpark.park_lap({'N3'})
    assert looks(d) == [('ENTER', 'left')]
    assert judged(d)[0] == ('left', 'park_row') and d.state == 'PARKED'
    assert fpark.found(d)[0][:2] == list(fpark.slot_center('N3'))[:2]
