"""src/pinky_wall_parking_maneuver/test/test_lot_seen.py

탐색이 끝난 자리에서 본 선으로 지도 자세 다시 맞추기 시험 (lot_seen.on_line, LotDrive.anchor)

역할: 출발을 흔든 자리 (12-11 빠른 확인 seed 1: -14.6 / +13.9 mm, +1.58 deg 등) 에서 평행 줄이 다 차
      U 턴 -> P 줄로 감. 로봇은 지도 출발에 있다고 믿음. 차선 쪽 선을 안 알려 주면 U 턴 뒤 실제 위치가
      믿는 위치보다 P 줄 쪽으로 15 mm 넘게 밀리고 (그때 첫 기둥 앞에서 감시 정지), 알려 주면 탐색 선 위로 옴
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_seen.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 비교
import pytest  # 시험 틀
from lot_drive_helpers import DT, MAP, ODOM0, run  # 주기, 지도, odom 원점, 주행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_seen import on_line  # 선 하나로 자세
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세

SHAKES = [  # 출발 흔들림 (x, y m, 방향 deg; 지도 좌표): seed 1, 2, 한도 양쪽
    (-0.0146, 0.0139, 1.58),
    (0.0182, 0.0179, -2.66),
    (0.02, -0.02, 3.0),
    (-0.02, 0.02, -3.0),
]
LANE_Y, END_X = 1.32, 0.47  # 평행 줄 차선 쪽 선 y, 탐색이 끝난 x (장면 v28)
SEARCH = (0.9, 1.25, math.pi + 0.02)  # 탐색 노드 좌표 원점 (지도 자세, 아무 값)


def to_end(shake, see):
    """Return (drive, odom, true map pose, real start) at the end of the parallel
    search (row full): the robot kept the lane, so it truly is at the keep offset from
    the lane line. see: the search records carried the lane-side line.
    """
    lot = load_lot(MAP)
    d = LotDrive(lot, 'front', 0.49, rows=['N', 'PAR', 'P'])
    s = lot.start
    real = (s[0] + shake[0], s[1] + shake[1], s[2] + math.radians(shake[2]))
    d.begin(ODOM0, 0.0, lambda name: [])  # N 줄에 빈 칸 안 보임 -> 평행 줄
    true = (END_X, LANE_Y - d.offset, math.pi)
    odom = compose(ODOM0, relative(real, true))
    d.state = 'PAR_SEARCH'
    if see:  # 영상 기록: 탐색 좌표의 차선 쪽 선 양 끝, 로봇 자세
        lane = [list(relative(SEARCH, (x, LANE_Y, 0.0))[:2]) for x in (1.08, 0.36)]
        d.on_search(
            {'event': 'image', 'lane': lane, 'pose': list(relative(SEARCH, true))}, odom
        )
    d.on_search({'event': 'END', 'end': 'row end'}, odom)
    return d, odom, true, real


def test_on_line_gives_side_and_heading_keeps_along():
    known = (np.array([1.0, 2.0]), np.array([0.0, 1.0]))  # 선: x = 1, +y 방향
    frame = (0.4, -0.3, 0.9)  # 본 좌표의 원점 (known 좌표)
    true = (1.05, 2.6, math.radians(80.0))  # 선 오른쪽 50 mm, 10 deg 틀어짐
    p, q = (np.array(relative(frame, (*v, 0.0))[:2]) for v in ((1.0, 2.0), (1.0, 3.0)))
    seen = (p, (p - q) / np.linalg.norm(p - q))  # 방향은 거꾸로 줘도 됨
    got = on_line(seen, known, relative(frame, true), (1.2, 2.9, 1.3))
    assert got == pytest.approx((1.05, 2.9, math.radians(80.0)), abs=1e-9)


@pytest.mark.parametrize('shake', SHAKES)
def test_anchor_puts_the_map_pose_on_the_seen_lane(shake):
    d, odom, true, _ = to_end(shake, see=True)
    x, y, yaw = d.to_map(odom)
    assert abs(y - true[1]) < 1e-6  # 옆 위치 = 선에서 잰 값
    assert abs(math.remainder(yaw - true[2], math.tau)) < 1e-6
    rec = next(r for r in d.records if r['event'] == 'anchor')
    assert abs(rec['before'][1] - true[1]) > 0.015  # 고치기 전 15 mm 넘게 어긋남
    assert abs(x - rec['before'][0]) < 0.002  # 앞뒤는 odom 값 (선 방향만 조금 돎)


def test_many_noisy_frames_fit_one_lane():
    """Each frame sees 0.2 m of the lane with ends off by up to 3 mm: one frame alone
    could be 1.7 deg off, all frames of the search together stay within 0.2 deg.
    """
    lot, rng = load_lot(MAP), np.random.default_rng(0)
    d = LotDrive(lot, 'front', 0.49, rows=['N', 'PAR', 'P'])
    d.begin(ODOM0, 0.0, lambda name: [])
    d.state = 'PAR_SEARCH'
    for x in np.arange(1.0, END_X, -0.01):  # 로봇 x (실제 = 믿는 자세, 흔들림 없음)
        true = (x, LANE_Y - d.offset, math.pi)
        ends = [(x - 0.1 + rng.uniform(-3e-3, 3e-3), LANE_Y + rng.uniform(-3e-3, 3e-3))]
        ends += [(x - 0.3, LANE_Y + rng.uniform(-3e-3, 3e-3))]
        lane = [list(relative(SEARCH, (*p, 0.0))[:2]) for p in ends]
        rec = {'event': 'image', 'lane': lane, 'pose': list(relative(SEARCH, true))}
        d.on_search(rec, d.to_odom(true))
    odom = d.to_odom(true)
    d.on_search({'event': 'END', 'end': 'row end'}, odom)
    x, y, yaw = d.to_map(odom)
    assert abs(y - true[1]) < 0.001
    assert abs(math.degrees(math.remainder(yaw - true[2], math.tau))) < 0.2


def test_no_lane_seen_keeps_the_odom_pose():
    d, odom, true, _ = to_end(SHAKES[0], see=False)
    assert not [r for r in d.records if r['event'] == 'anchor']
    assert abs(d.to_map(odom)[1] - true[1]) > 0.015


@pytest.mark.parametrize('see, off', [(False, 0.015), (True, 0.0)])
def test_p_search_line_after_the_uturn(see, off):
    """Seed 1: true distance below the P search line where the U-turn joins it."""
    d, odom, _, real = to_end(SHAKES[0], see)
    _, _, odom = run(d, odom, real, ('UTURN',), t_max=300.0)
    assert d.state == 'PERP_SEARCH' and d.row == 'P'  # 마지막 구간 = 탐색 시작
    t = 0.0
    while not d.joined(odom) and t < 300.0:
        v, w = d.step(odom, t)
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        t += DT
    low = d.line[1][1] - compose(real, relative(ODOM0, odom))[1]
    assert low > off if off else abs(low) < 0.002


def test_perp_row_end_anchors_on_the_entrance_line():
    lot = load_lot(MAP)
    d = LotDrive(lot, 'front', 0.49, rows=['N', 'PAR', 'P'])
    s = lot.start
    real = (s[0] - 0.0146, s[1] + 0.0139, s[2] + math.radians(1.58))
    d.begin(ODOM0, 0.0, lambda name: ['N2'])  # N2 가 비어 보임 -> N 줄 탐색
    assert d.state == 'PERP_SEARCH' and d.row == 'N'
    mouth = d.line[1][1] - d.offset  # N 줄 입구 y (탐색 선에서 칸 쪽)
    true = (0.7, mouth + d.offset + 0.004, math.pi + 0.01)  # 실제: 선에서 4 mm
    odom = compose(ODOM0, relative(real, true))
    ent = compose(ODOM0, relative(real, (true[0], mouth, math.pi)))
    d.on_search({'event': 'image', 'entrance': list(ent)}, odom)
    d.after_row('search end', odom)
    x, y, yaw = d.to_map(odom)
    assert abs(y - true[1]) < 1e-6
    assert abs(math.remainder(yaw - true[2], math.tau)) < 1e-6
