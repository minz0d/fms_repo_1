"""src/pinky_wall_parking_maneuver/test/test_lot_drive.py - lot_drive (주차장 주행 순서) 단위 시험

역할: v28 지도에서 입구 출발 -> 평행 주차 차로 차선 바꿈 -> 탐색 -> 주차 순서와 판단 기록을 확인한다.
방법: 로봇 = 단륜차 (dt 0.05 s, 오차 없음), odom 원점은 지도와 다름 (실물처럼 누적된 odom 이어도 됨)
      - 차선 바꿈: 전진만, |w| <= v / R, 끝 자세가 탐색 시작 (lead 앞, 선에서 offset) 에서 5 mm, 1 deg 안,
        차체가 차선 쪽 선 (y 1.32) 을 넘지 않고, 입구 막이 (x 1.76 ~, y 0.62 ~ 0.96) 에 닿지 않음
      - 손으로 놓은 출발이 ±20 mm, ±3 deg 틀려도 (로봇은 모름) 탐색 시작 근처 (오차 + 5 mm) 에 감
      - lead: 입구가 가까우면 lead_max 보다 작게 (전진만으로 갈 수 있는 가장 큰 값), 멀면 lead_max
      - 탐색 DONE -> PAR_PARK -> 주차 DONE -> PARKED, 탐색 END (줄 끝·max_dist) -> PAR_FULL 기록
        뒤 UTURN (지도에 출구 길이 없으면 PAR_FULL 에서 멈춤), 탐색 FAIL (차선 놓침·앞 물체)·주차
        FAIL -> FAIL
      - 기록: 시작 기록에 판단 (줄 고르기), 상태마다 지도 자세
      - 직각 3a (front / rear, 줄 N·M·P): 바로 PERP_PARK (perp_park/start 호출) -> 주차 DONE ->
        PARKED, FAIL -> FAIL
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_drive.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 출발별 시험
from lot_drive_helpers import MAP, ODOM0, run  # 지도, odom 원점, 단륜차 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 회전 반경
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 반폭


def drive(d, true_start=None):
    """Run ENTER on a unicycle until the drive leaves ENTER; return (true map poses,
    commands).
    """
    d.begin(ODOM0, 0.0)
    poses, cmds, _ = run(d, ODOM0, true_start or d.lot.start, ('ENTER',))
    return poses, cmds


@pytest.fixture
def lot():
    return load_lot(MAP)


def test_lane_change_reaches_the_search_start(lot):
    d = LotDrive(lot, 'parallel', 0.49)
    poses, cmds = drive(d)
    goal = d.records[1]['goal']
    assert d.state == 'PAR_SEARCH' and d.calls == ['slot_search/start']
    assert math.hypot(poses[-1][0] - goal[0], poses[-1][1] - goal[1]) < 0.005
    assert abs(math.remainder(poses[-1][2] - goal[2], 2 * math.pi)) < math.radians(1.0)
    r = CarParams().turn_radius
    assert all(
        v >= 0.0 and abs(w) <= v / r + 1e-9 for v, w in cmds
    )  # 전진만, 차량 조건
    body = ObsParams().body_w
    assert max(p[1] for p in poses) + body < 1.32  # 차선 쪽 선 안 넘음
    rear = -ObsParams().body_x[0]  # 뒤끝 (진행 -x 라 +x 쪽)
    assert all(
        p[0] + rear < 1.76 or p[1] - body > 0.96 for p in poses
    )  # 입구 막이 (x 1.76~, y ~0.96) 안 닿음
    assert 0.0 < d.records[1]['lead'] < 0.49  # 입구가 가까워 줄임


@pytest.mark.parametrize(
    'dx, dy, da', [(0.02, 0.02, 3.0), (-0.02, -0.02, -3.0), (0.02, -0.02, 3.0)]
)
def test_misplaced_start_still_reaches_near_the_search_start(lot, dx, dy, da):
    d = LotDrive(lot, 'parallel', 0.49)
    real = (lot.start[0] + dx, lot.start[1] + dy, lot.start[2] + math.radians(da))
    poses, _ = drive(d, real)
    goal = d.records[1]['goal']
    err = math.hypot(poses[-1][0] - goal[0], poses[-1][1] - goal[1])
    reach = math.hypot(
        goal[0] - lot.start[0], goal[1] - lot.start[1]
    )  # 출발 -> 탐색 시작 거리
    assert d.state == 'PAR_SEARCH'
    assert (
        err < math.hypot(dx, dy) + reach * math.sin(math.radians(abs(da))) + 0.005
    )  # 출발 오차만큼만


def test_lead_is_lead_max_when_the_entrance_is_far(lot):
    lot.start = (lot.start[0] + 1.0, lot.start[1], lot.start[2])  # 1 m 더 멀리서 출발
    d = LotDrive(lot, 'parallel', 0.49)
    d.begin(ODOM0, 0.0)
    assert d.records[1]['lead'] == pytest.approx(0.49)


def test_sequence_and_records(lot):
    d = LotDrive(lot, 'parallel', 0.49)
    drive(d)
    assert d.records[0]['decision']['choice'] == 'PAR'
    d.on_search({'event': 'image'})  # 상태 아닌 기록은 무시
    assert d.state == 'PAR_SEARCH'
    d.on_search({'event': 'DONE', 'goal': {'odom': [0, 0, 0]}})
    assert d.state == 'PAR_PARK'
    d.on_park('DRIVE')
    assert d.state == 'PAR_PARK'
    d.on_park('DONE')
    assert d.state == 'PARKED' and [r['state'] for r in d.records][-1] == 'PARKED'
    assert not d.begin(ODOM0, 1.0)  # 주차 뒤 다시 시작 안 됨
    assert all(len(r['pose']) == 3 for r in d.records)


@pytest.mark.parametrize(
    'event, end, state',
    [
        ('END', 'row end: lane line ends at (0.1, 0.2), no free slot', 'UTURN'),
        ('END', 'max_dist 1.2 m: no slot confirmed', 'UTURN'),
        ('FAIL', 'lane lost: lane line not seen for 0.300 m', 'FAIL'),
        (
            'FAIL',
            'guard: object 20 mm from the body front (5 lidar points), stop',
            'FAIL',
        ),
    ],
)
def test_search_end_events(lot, event, end, state):
    d = LotDrive(lot, 'parallel', 0.49)
    drive(d)
    d.on_search({'event': event, 'end': end}, d.to_odom((0.6, 1.24, math.pi)))
    assert d.state == state
    if event == 'END':  # 다 찬 줄 판단 기록
        full = next(r for r in d.records if r['event'] == 'row_full')
        assert full['state'] == 'PAR_FULL' and full['decision']['choice'] == 'uturn'


def test_full_row_without_exit_route_stops(lot):
    lot.uturn, lot.out = [], None  # U 턴·출구 화살표 없는 지도
    d = LotDrive(lot, 'parallel', 0.49)
    drive(d)
    d.on_search({'event': 'END', 'end': 'row end'}, d.to_odom((0.6, 1.24, math.pi)))
    assert d.state == 'PAR_FULL' and d.records[-1]['decision']['choice'] == 'stop'


def test_park_failure_and_unknown_type(lot):
    d = LotDrive(lot, 'parallel', 0.49)
    drive(d)
    d.on_search({'event': 'DONE'})
    d.on_park('STOP scan point inside the body')
    assert d.state == 'FAIL'
    with pytest.raises(ValueError):
        LotDrive(lot, 'side', 0.49)  # 없는 주차 종류
    with pytest.raises(ValueError):
        LotDrive(lot, 'front', 0.49)  # 직각은 직각 줄 (N / M / P) 이어야 함


@pytest.mark.parametrize('park_type', ['front', 'rear'])
def test_perp_3a_parks_at_the_map_slot(lot, park_type):
    d = LotDrive(lot, park_type, 0.49, row='P')
    assert d.begin(ODOM0, 0.0) and d.state == 'PERP_PARK'
    assert (
        d.calls == ['perp_park/start'] and d.step(ODOM0, 0.1) is None
    )  # 주차 노드가 달림
    assert d.records[0]['decision']['choice'] == 'P'
    d.on_park('PLAN')
    assert d.state == 'PERP_PARK'
    d.on_park('DONE')
    assert d.state == 'PARKED'
    f = LotDrive(lot, park_type, 0.49, row='N')
    f.begin(ODOM0, 0.0)
    f.on_park('FAIL align limit')
    assert f.state == 'FAIL' and 'align limit' in f.records[-1]['reason']
