"""src/pinky_wall_parking_maneuver/test/test_perp_keep.py

3b 탐색 주행을 본 칸 입구 선으로 바로잡기 시험 (LotDrive.keep_entrance / keep_step)

역할: 출발을 흔든 자리 (12-10 P7_f_2, seed 2: +18 / +18 mm, -2.66 deg) 에서 P 줄 탐색. 로봇은 지도 출발에
      있다고 믿음. odom 만으로 가면 기둥 (x 1.23) 옆에서 칸 쪽으로 약 23 mm 밀리고, 입구 선 (y 0.22) 을
      알려 주면 기둥 옆에서 입구와의 거리가 차선 유지 거리 (offset) 로 돌아오고 줄 끝에서 끝남 (EXITED)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_perp_keep.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교
from lot_drive_helpers import DT, MAP, ODOM0  # 지도, odom 원점, 주기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세

MOUTH, PILLAR_X = 0.22, 1.23  # P 줄 칸 입구 y, 칸 사이 기둥 x (장면 v28)


def drive(see):
    """Run the P search from the shaken start; return (true y beside the pillar, end
    state). see: give the entrance line once the robot is past the first dividers.
    """
    d = LotDrive(load_lot(MAP), 'front', 0.49, row='P', search=True)
    real = compose(d.start, (0.0182, 0.0179, math.radians(-2.66)))  # 실제 놓인 자리
    d.begin(ODOM0, 0.0)
    odom, t, beside = ODOM0, 0.0, None
    while not d.asked and t < 200.0:  # 길 끝 (탐색 노드에 알림) 까지
        true = compose(real, relative(ODOM0, odom))  # 지도 좌표 실제 자세
        if see and true[0] > 0.6 and round(t / DT) % 4 == 0:  # 영상 0.2 s 마다
            ent = compose(ODOM0, relative(real, (true[0], MOUTH, 0.0)))  # odom 좌표
            d.on_search({'event': 'image', 'entrance': list(ent)}, odom)
        if beside is None and true[0] >= PILLAR_X - 0.1:
            beside = true[1]
        v, w = d.step(odom, t)
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        t += DT
    return beside, d


def test_odom_alone_drifts_toward_the_slots():
    beside, d = drive(see=False)
    assert beside - MOUTH < d.offset - 0.015  # 칸 쪽으로 15 mm 넘게 밀림


def test_entrance_line_brings_the_drive_back():
    beside, d = drive(see=True)
    assert abs((beside - MOUTH) - d.offset) < 0.005  # 입구에서 차선 유지 거리
    assert d.calls[-1] == 'perp_search/stop'  # 길 끝까지 감 (답을 기다림)
    d.on_search({'event': 'END', 'end': 'stopped'})
    assert d.state == 'EXITED'  # 줄 끝 (출구 차로) 에서 끝남


def test_entrance_seen_from_the_start_does_not_steer_before_the_search_line():
    """12-14 main N2: an entrance line from far divider stubs (direction off) came
    0.5 s after the start; the drive must first take the map road onto the search line.
    """
    d = LotDrive(load_lot(MAP), 'front', 0.49, row='N', search=True)
    d.begin(ODOM0, 0.0)
    mouth = d.line[1][1] - d.offset  # N 줄 칸 입구 y (탐색 선에서 칸 쪽)
    odom, t = ODOM0, 0.0
    assert not d.joined(odom)  # 출발 선 = 탐색 선에서 약 96 mm 밖
    while not d.joined(odom) and t < 60.0:
        x = d.to_map(odom)[0]
        far = (x - 0.4, mouth, math.pi + math.radians(-8.0))  # 0.4 m 앞, 방향 틀림
        d.on_search({'event': 'image', 'entrance': list(d.to_odom(far))}, odom)
        v, w = d.step(odom, t)
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        t += DT
    x, y, yaw = d.to_map(odom)
    assert abs(y - d.line[1][1]) < 0.002  # 탐색 선에 붙음 (지도 길)
    assert abs(math.remainder(yaw - math.pi, math.tau)) < math.radians(1.0)
    assert d.join[1:] == pytest.approx(d.line[1][1:])  # 닿는 점 = 탐색 선 위, 선 방향
