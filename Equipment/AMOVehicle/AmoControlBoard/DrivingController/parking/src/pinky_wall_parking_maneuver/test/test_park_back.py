"""src/pinky_wall_parking_maneuver/test/test_park_back.py - 마지막 차로 줄 끝 후진 시험

역할: 12-17 사용자 카드 ("N 끝에서 후진", "남은 엿보기", "비스듬히 후진") 와 10:55 말 (평행 줄 끝도 후진해
      바닥 U 턴 화살표를 봄) 확인. 실물
      라이다는 먼 칸 물체가 앞 물체에 가려 줄이 다 찼는지 못 정할 수 있음 (12-16 final_B_x2_1) -> 시험은 그
      줄을 "다 참 아님" 으로 바꿔 흉내 (row_full 바꿔치기). 가짜 노드·한 바퀴는 test_free_park.
      - 아래 차로 첫 쪽 P 가 다 찼는데 탐색 -> 왼쪽 엿보기 자리로 비스듬히 후진 (후진 중 M 확정) -> M 주차
      - 빈 칸 없음: N 끝 후진, 평행 끝 후진 (화살표로 U 턴), 아래 차로 후진, EXITED (지도 길 0)
      - 위 차로 N 다 참 + B 빔: N 끝에서 후진해 평행 줄 확정 -> B 주차
      - 평행 줄도 다 참: 탐색 노드가 화살표를 지나 / 앞에서 멈춘 뒤 (흉내) 화살표 선으로 후진, 못 보면
        그 선을 따라 앞으로 -> U 턴 화살표로 꺾음 (지도 길 안 씀)
      - N 에 빈 칸 (N3): 후진 없이 그대로
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_park_back.py
"""

# --- 시험 도구 ---------------------------------------------------------------------
import pytest  # 경우 나누기
import test_free_park as fpark  # 가짜 노드 한 바퀴
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 가짜 평행 탐색 주행
from test_lot_free import events  # 기록

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver import lot_free_park  # 시험 대상

PAST, BEFORE = 0.14, 0.57  # 실물 평행 탐색 노드가 멈춘 x: final_B_x2_2, final_P5_x2_5

LEFT, RIGHT = 1, -1


def opened(monkeypatch, rows):
    """Make row_full say 'not full' for rows = {(state, side)} (real lidar case)."""
    real, judge, now = lot_free_park.row_full, lot_free_park.LotFreePark.park_side, {}

    def park_side(self, *args, **kw):
        now['state'] = self.state
        return judge(self, *args, **kw)

    def fake(pts, p, u, robot, side, *rest):
        if (now.get('state'), side) in rows:
            return False
        return real(pts, p, u, robot, side, *rest)

    monkeypatch.setattr(lot_free_park.LotFreePark, 'park_side', park_side)
    monkeypatch.setattr(lot_free_park, 'row_full', fake)


def backs(d):
    return [(r['state'], r.get('side')) for r in events(d, 'park_back')]


def parked(d, name):
    return (
        d.state == 'PARKED'
        and fpark.found(d)[0][:2] == list(fpark.slot_center(name))[:2]
    )


def test_the_lower_lane_backs_from_a_full_p_to_m(monkeypatch):
    opened(monkeypatch, {('TO_EXIT', RIGHT)})
    d = fpark.park_lap({'M5', 'M6', 'M7'})
    assert backs(d) == [('TO_EXIT', 'left')]
    (back,) = events(d, 'park_back')
    assert back['onto'] and 0.0 < back['length'] < 1.0  # 왼쪽 엿보기 자리로
    (row,) = [
        r
        for r in events(d, 'free_row')
        if r['state'] == 'TO_EXIT' and r['side'] == 'left'
    ]
    later = [r for r in events(d, 'peek') if r['t'] > back['t']]
    assert row['t'] > back['t'] and (not later or row['t'] < later[0]['t'])  # 후진 중
    assert d.state == 'PARKED' and fpark.found(d)[0][1] == fpark.ROWS['M']


def test_no_free_slot_checks_every_row_by_the_arrows_and_exits(monkeypatch):
    opened(monkeypatch, {('ENTER', LEFT), ('TO_EXIT', RIGHT), ('TO_EXIT', LEFT)})
    node_drives(monkeypatch)
    d = fpark.park_lap(set())
    assert backs(d) == [('ENTER', 'right'), ('ENTER', None), ('TO_EXIT', 'left')]
    assert d.state == 'EXITED' and not events(d, 'free_map')  # N, 평행, 화살표, P, M


def node_drives(monkeypatch, end=PAST):
    """Fake slot_search drives its line to x end before END (real node)."""
    step, nodes = LotDrive.step, fpark.fake_nodes

    def drive(self, odom, t):
        if self.state == 'PAR_SEARCH':
            return self.free_slow().v_max, 0.0
        return step(self, odom, t)

    def fake(d, true, odom, free):
        if d.state == 'PAR_SEARCH' and true[0] > end and not free & set(fpark.PAR):
            return None
        return nodes(d, true, odom, free)

    monkeypatch.setattr(LotDrive, 'step', drive)
    monkeypatch.setattr(fpark, 'fake_nodes', fake)


def test_the_upper_lane_backs_from_a_full_n_to_b(monkeypatch):
    opened(monkeypatch, {('ENTER', LEFT)})
    d = fpark.park_lap({'B'})
    assert backs(d) == [('ENTER', 'right')] and parked(d, 'B')


def blind_back(monkeypatch):
    """No arrow seen on the back (real final_P5_x2_5: tail out of the view)."""
    cam = fpark.camera

    def fake(d, true, odom):
        if d.fstep == 'turn_back':
            d.see_arrow = lambda *args: None
        cam(d, true, odom)
        d.__dict__.pop('see_arrow', None)

    monkeypatch.setattr(fpark, 'camera', fake)


@pytest.mark.parametrize('end, blind', [(PAST, False), (BEFORE, True)])
def test_a_full_parallel_row_backs_to_see_the_u_turn_arrow(monkeypatch, end, blind):
    opened(monkeypatch, {('ENTER', LEFT), ('ENTER', RIGHT)})
    node_drives(monkeypatch, end)
    if blind:
        blind_back(monkeypatch)
    d = fpark.park_lap({'P5'})
    ends = [r['t'] for r in events(d, 'park_row_end') if r['state'] == 'PAR_SEARCH']
    back = [r for r in events(d, 'park_back') if r['t'] >= ends[0]]
    turn = [r for r in events(d, 'free_arrow') if r['turn'] and r['t'] > ends[0]]
    assert back and back[0]['length'] > d.cp.step  # 노드가 몬 길만큼 후진
    assert turn and turn[0]['arrow'] == 'uturn_0' and not events(d, 'free_map')
    assert parked(d, 'P5')
    legs = [r for r in events(d, 'free_leg') if ends[0] < r['t'] <= turn[0]['t']]
    assert bool(legs) == blind  # 후진 중 못 보면 화살표 선 따라 앞으로


def test_a_free_slot_in_the_first_row_does_not_back():
    d = fpark.park_lap({'N3'})
    assert backs(d) == [] and parked(d, 'N3')
