"""src/pinky_wall_parking_maneuver/test/test_lot_free.py - 지도 없이 화살표만 보고 한 바퀴 단위 시험

역할: 입구 밖 0.4 m 출발 (v28), 화살표 한 바퀴 (use_free) 를 켜고 길이 본 화살표로 정해지는지 확인한다.
      로봇 = 단륜차, 참 움직임은 odom 보다 2 % 더 가고 0.001 rad/s 더 돎 (odom 오차). 가짜 카메라 = 화살표
      두 끝이 로봇 앞 0.16~0.355 m, 옆 0.12 m 안이면 참 자리의 화살표를 한 장씩 봄. 가짜 라이다 = 장면 벽·기둥
      둘레 점 (참 자리 -> odom).
      - 네 화살표를 다 보면: 곧게 / 꺾음 / 꺾음 / 곧게 순서로 확정하고 출구 머리에서 EXITED, 지도 길 안 씀,
        끝 참 자리가 출구 머리 1 cm 안
      - 둘째 꺾음 화살표를 못 보면: 지도 안전 한도에서 대비책 (free_map, 꺾음 1 번 뒤) -> 지도 길의 출구
        곧은 구간에서 출구 화살표를 확정해 화살표로 돌아옴 (free_back) -> 출구 머리에서 EXITED
      - 꺾는 중 (올라타기) 본 화살표는 모으지 않음
      - 꺾는 길 검사: 출발 때 차체 안 점 (자기 몸) 은 빼고, 길 위 물체는 막음
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_lot_free.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import yaml  # 장면
from lot_drive_helpers import DT, MAP, ODOM0  # 지도, odom, 주기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import body_hits  # 꺾는 길 검사
from pinky_wall_parking_maneuver.lot_arrow import known_arrows  # 지도 화살표
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 시험 대상
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

LOT = load_lot(MAP, back=0.4)  # 입구 밖 0.4 m 출발 (x 2.10)
K, TOL = 6, 0.005  # 확정 장 수·허용 (탐색과 같음)
NEAR, FAR, SIDE = 0.16, 0.355, 0.12  # 가짜 카메라가 보는 앞 거리, 옆 거리
SCALE, BIAS = 1.02, 0.001  # 참 움직임 = odom 보다 2 % 더, 0.001 rad/s 더 돎
ALL = ('entry', 'uturn_0', 'uturn_1', 'exit')
ARROWS = known_arrows(LOT)


def walls():
    """Return the outline points (Nx2, map) of the scene boxes (walls, pillars)."""
    scene = yaml.safe_load((MAP.parent / LOT.scene).read_text())
    out = []
    for b in scene['boxes']:
        (cx, cy, _), (sx, sy, _) = b['center'], b['size']
        for t in np.arange(0.0, 1.0, 0.01 / max(sx, sy)):
            for x, y in ((t, 0), (t, 1), (0, t), (1, t)):
                out.append((cx + (x - 0.5) * sx, cy + (y - 0.5) * sy))
    return np.array(out)


WALLS = walls()


def lidar(true, odom):
    """Fake lidar: the wall points seen from true, in odom."""
    a = odom[2] - true[2]
    c, s = math.cos(a), math.sin(a)
    d = WALLS - true[:2]
    o = np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]]
    return o + odom[:2]


def show(d, true, odom, see):
    """Fake camera: show d the arrows named in see that are in view of true."""
    for name in see:
        rel = [relative(true, (*p, 0.0)) for p in ARROWS[name]]
        if all(NEAR < r[0] < FAR and abs(r[1]) < SIDE for r in rel):
            d.see_arrow(*[compose(odom, r)[:2] for r in rel], odom)


def lap(see, cam=None):
    """Drive a free lap showing the arrows in see (or by cam(d, true, odom, t)).
    Return (drive, true end pose).
    """
    d = LotDrive(LOT, 'parallel', 0.49)
    d.use_free(K, TOL)
    odom, true, t = ODOM0, LOT.start, 0.0
    d.points = lidar(true, odom)
    assert d.begin(ODOM0, 0.0)
    while d.state in ('ENTER', 'UTURN', 'TO_EXIT') and t < 300.0:
        d.points = lidar(true, odom)
        show(d, true, odom, see) if cam is None else cam(d, true, odom, t)
        v, w = d.step(odom, t)
        x, y, a = odom
        odom = (x + v * DT * math.cos(a), y + v * DT * math.sin(a), a + w * DT)
        x, y, a = true
        k = SCALE * v * DT
        true = (
            x + k * math.cos(a),
            y + k * math.sin(a),
            a + (w + BIAS * (v != 0)) * DT,
        )
        t += DT
    return d, true


def events(d, name):
    return [r for r in d.records if r['event'] == name]


def test_the_arrows_alone_lead_the_lap_to_the_exit_head():
    d, true = lap(ALL)
    arrows = events(d, 'free_arrow')
    assert [r['arrow'] for r in arrows] == list(ALL)
    assert [r['turn'] for r in arrows] == [False, True, True, False]
    assert not events(d, 'free_map')
    assert d.state == 'EXITED' and d.records[-1]['reason'] == 'free: exit arrow head'
    head = ARROWS['exit'][1]
    assert math.hypot(true[0] - head[0], true[1] - head[1]) < 0.01


def test_an_unseen_turn_arrow_falls_back_to_the_map_way():
    d, _ = lap(('entry', 'uturn_0', 'exit'))
    (fall,) = events(d, 'free_map')
    assert fall['turns'] == 1 and fall['rule'] == 'map way'
    (back,) = events(d, 'free_back')  # 지도 길의 출구 곧은 구간에서 출구 화살표 확정
    assert back['turns'] == 2 and events(d, 'free_arrow')[-1]['arrow'] == 'exit'
    assert d.state == 'EXITED' and d.records[-1]['reason'] == 'free: exit arrow head'


def test_arrows_seen_while_turning_are_not_gathered():
    d = LotDrive(LOT, 'parallel', 0.49)
    d.use_free(K, TOL)
    assert d.begin(ODOM0, 0.0)
    d.fstep = 'join'
    for _ in range(K + 2):
        d.see_arrow((0.0, 0.0), (0.1, 0.0), ODOM0)
    assert d.fhits == [] and not events(d, 'free_arrow')


def test_the_turn_check_skips_the_robot_itself_but_sees_an_object():
    gears = [(np.array([(0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (0.10, 0.0, 0.0)]), 1)]
    op = ObsParams()
    assert not body_hits(gears, np.array([(0.0, 0.03)]), op)  # 처음부터 차체 안
    assert body_hits(gears, np.array([(0.14, 0.0)]), op)  # 길 위 물체
