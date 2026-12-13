"""src/pinky_wall_parking_maneuver/test/test_occupancy.py

칸 점유 판단 단위 시험 (occupancy.LidarView, slot_fusion.fuse 의 occ)

역할: 칸 안에 라이다에 보이는 물체가 있으면 (모양과 관계없이) 그 칸을 후보에서 빼는지 확인.
방법: test_slot_fusion 의 장면 (230 x 120 칸 3 개, 가운데 빈 칸) 을 그대로 씀
      - LidarView: 같은 격자에 min_hits 장 이상 맞아야 물체, max_range 밖 점은 버림
      - 가운데 칸에 평평한 물체 (원통 아님) 가 있으면 가운데 칸은 후보가 아님. 이유 occupied
      - 이웃이 무엇이든 (평평한 면, 핑키 크기 칸) 카메라 칸에 물체가 없으면 cam+lidar
      - 이웃 물체가 나눔 선 바로 옆 (칸 밖 5 mm) 까지 와 있어도 빈 칸은 그대로
      - 카메라 나눔 선을 20 mm 옮기면 칸도 그만큼 (위치 = 카메라, 라이다 = 빈 칸 확인), occ 없으면 cam only
      - 가운데 칸이 차 있고 다음 칸 선이 보이면 다음 빈 칸을 고름
      - occluders: 물체 격자 중 로봇 앞쪽 것만 로봇 기준 상자 (격자 크기, 높이 1 m) 로 돌려줌 (카메라 가림용)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_occupancy.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.occupancy import LidarView  # 시험 대상
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 시험 대상
from slot_fusion_helpers import (
    CARS,  # 이웃 차 자리 (같은 폴더)
    CURB,  # 연석 선 (같은 폴더)
    EMPTY,  # 빈 칸 중심 (같은 폴더)
    FP,  # 장면의 칸 규격 (같은 폴더)
    LANE,  # 차선 쪽 선 (같은 폴더)
    ROT,  # 지도 회전 (같은 폴더)
    cells,  # 차 자리 -> 라이다 물체 칸 (같은 폴더)
    div,  # 나눔 선 (같은 폴더)
    seg,  # 선 만들기 (같은 폴더)
    to_map,  # 장면 -> 지도 (같은 폴더)
)


def face(x0, x1, y):
    """Return map points of a flat object face from (x0, y) to (x1, y) in the scene (5
    mm apart).
    """
    return np.array([to_map((x, y)) for x in np.arange(x0, x1 + 1e-9, 0.005)])


def run(lines, cars, occ, diag=None):
    """Fuse with the lidar cells of cars (scene) and the extra object points occ."""
    occ = np.vstack([np.reshape(cells(cars), (-1, 2)), np.reshape(occ, (-1, 2))])
    return fuse(lines, to_map((0.3, 0.0)) + (ROT,), FP, diag=diag, occ=occ)


def dist(f, scene_xy):
    x, y = to_map(scene_xy)
    return math.hypot(f.cx - x, f.cy - y)


def test_lidar_view_counts_scans_and_range():
    view = LidarView(min_hits=3, max_range=1.2)
    wall = np.array([[0.503, -0.203], [0.513, -0.203], [0.523, -0.203]])
    far = np.array([[2.0, 0.0], [2.005, 0.0]])
    for k in range(3):
        assert len(view.occupied()) == 0  # 2 장까지는 물체 아님
        view.update(
            np.vstack([wall, far, [[0.3 + k, 0.9]]]), (0.0, 0.0)
        )  # 마지막 점은 장마다 다른 곳
    occ = view.occupied()
    assert (
        len(occ) == 3
        and np.all(np.abs(occ[:, 1] + 0.205) < 1e-9)
        and occ[:, 0].max() < 0.6
    )


def test_object_in_slot_is_occupied():
    lines, diag = [LANE, CURB, div(0.485), div(0.715)], {}
    assert (
        run(lines, CARS, face(0.55, 0.65, -0.17), diag) == []
        and diag['reason'] == 'occupied'
    )
    assert (
        dist(run(lines, CARS, np.zeros((0, 2)))[0], EMPTY) < 0.001
    )  # 물체 없으면 빈 칸


def test_any_shape_in_slot_is_occupied_without_knowing_what_it_is():
    """Round objects (tumbler 40 mm, Pinky lidar unit 25 mm radius) fill the slot by
    their cells alone (no car list).
    """
    lines = [LANE, CURB, div(0.485), div(0.715)]
    for r in (0.040, 0.025):
        ring = np.array(
            [
                to_map((0.60 + r * math.cos(a), -0.17 + r * math.sin(a)))
                for a in np.linspace(0, 3.14, 19)
            ]
        )
        assert all(dist(f, EMPTY) > 0.1 for f in run(lines, [], ring)), (
            r
        )  # 가운데 칸은 후보가 아님
        assert any(
            dist(f, EMPTY) < 0.001 for f in run(lines, [], np.zeros((0, 2)))
        )  # 물체가 없으면 후보


def test_non_pinky_neighbors():
    occ = np.vstack(
        [face(0.30, 0.48, -0.17), face(0.72, 0.90, -0.17)]
    )  # 이웃 칸의 물체, 나눔 선 5 mm 앞까지
    f = run([LANE, CURB, div(0.485), div(0.715)], [], occ)[0]
    assert dist(f, EMPTY) < 0.001 and f.src['check'] == 'cam+lidar'
    f = run([LANE, CURB, div(0.715)], [], occ)[0]  # 먼 나눔 선만 보여도
    assert dist(f, EMPTY) < 0.001 and (f.src['near'], f.src['far'], f.src['check']) == (
        'std',
        'cam',
        'cam+lidar',
    )


def test_camera_sets_position():
    lines = [LANE, CURB, div(0.735)]  # 라이다 빈 공간 중심과 20 mm 차이
    f = run(lines, CARS, np.zeros((0, 2)))[0]
    assert f.src['check'] == 'cam+lidar' and abs(dist(f, EMPTY) - 0.020) < 1e-6
    bare = fuse(lines, to_map((0.3, 0.0)) + (ROT,), FP)[0]  # 라이다 확인 없음
    assert bare.src['check'] == 'cam only'


def test_next_slot_when_first_is_occupied():
    lane = seg((0.255, -0.14), (1.175, -0.14))
    curb = seg((0.255, -0.26), (1.175, -0.26))
    lines = [lane, curb, div(0.485), div(0.715), div(0.945), div(1.175)]  # 칸 4 개
    f = run(lines, [(0.370, -0.200)], face(0.55, 0.65, -0.17))[
        0
    ]  # 둘째 칸에 물체, 셋째·넷째 빈 칸
    assert dist(f, (0.830, -0.200)) < 0.001 and f.src['check'] == 'cam+lidar'


def test_occluders_are_cells_ahead_in_the_robot_frame():
    # 로봇: +y 를 봄
    view = LidarView()
    pose = (0.2, 0.1, math.radians(90.0))
    pts = np.array(
        [[0.205, 0.505], [0.405, 0.105], [0.205, -0.295]]
    )  # 앞 0.4 m, 오른쪽 0.2 m, 뒤 0.4 m
    for _ in range(3):
        view.update(pts, pose[:2])
    boxes = sorted(view.occluders(pose))
    assert len(boxes) == 2  # 뒤쪽 격자는 뺌 (카메라에 안 보임)
    assert np.allclose(
        [b[:2] for b in boxes], [(0.005, -0.205), (0.405, -0.005)], atol=1e-9
    )
    assert all(
        b[2:] == (-pose[2], 0.005, 0.005, 1.0) for b in boxes
    )  # 지도 축 격자, 높이 모름 = 1 m
