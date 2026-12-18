"""src/pinky_wall_parking_vision/test/test_arrow_find.py - arrow_find 단위 시험

역할: 바닥 화살표 찾기를 주차장 v28 장면의 선 (흰 10 mm, 검은 판) 을 그린 합성 영상으로 확인한다.
방법: 장면 파일 (sim config scene_lot_v28.yaml) 의 모든 선을 시뮬 카메라 모델로 3 x 3 초표본 그림.
      - 화살표 4 개 (입구, U 턴 들어가기, U 턴 나오기, 출구) 를 그 앞 차로 가운데에서 보면 꼬리·머리를 5 mm 안으로 찾음
      - 옆으로 벗어나거나 (탐색 선) 비스듬히 봐도 (5 deg) 같은 화살표를 찾음
      - 믿을 거리 (far) 밖의 화살표는 내지 않음
      - 영상 한 장 입력 (ArrowEye, 시뮬 카메라) 도 같은 화살표를 로봇 기준 좌표로 냄
      - 라이다가 본 물체 상자 (boxes) 가 화살표 자리에 있으면 안 냄 (물체 위 흰색 = 화살표 아님)
      - 칸 선이 보이는 자리 (평행·직각 줄 탐색 선 위 여러 곳) 에서 먼 곳까지 봐도 가짜 화살표가 안 나옴
        (T·L 만남은 머리 아님; 멀리 보인 진짜 화살표는 15 mm 안)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_vision/test/test_arrow_find.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 장면 파일 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import pytest  # 경우 나열
import yaml  # 장면 파일

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.arrow_find import (  # 시험 대상
    ArrowEye,
    find_arrows,
)
from pinky_wall_parking_vision.line_extract import detect  # 선 마스크·직선
from pinky_wall_parking_vision.line_slot import Camera, LineParams  # 카메라, 격자

CAM, LP, SS = Camera(), LineParams(), 3  # 시뮬 카메라, 격자, 초표본 배수
SCENE = yaml.safe_load(
    (
        Path(__file__).parents[2] / 'pinky_wall_parking_sim/config/scene_lot_v28.yaml'
    ).read_text()
)
LINES = {ln['name']: (ln['p0'], ln['p1'], ln['width']) for ln in SCENE['lines']}
FAR = 0.355  # 믿을 거리 (m, 실물 카메라 파일의 sure 와 같은 크기)
WHITE, BLACK = 235.0, 20.0  # 선, 판 밝기
WEST, SOUTH, EAST = math.pi, -math.pi / 2, 0.0  # 로봇 방향 (지도)


def render(pose):
    """Return a synthetic RGB image of the scene lines seen from map pose."""
    v, u = np.mgrid[0 : 480 * SS, 0 : 640 * SS]
    g, ok = CAM.ground((u.ravel() + 0.5) / SS - 0.5, (v.ravel() + 0.5) / SS - 0.5)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wx, wy = pose[0] + c * g[:, 0] - s * g[:, 1], pose[1] + s * g[:, 0] + c * g[:, 1]
    hit = np.zeros(len(g), bool)  # 선 위 부분 픽셀
    for (ax, ay), (bx, by), width in LINES.values():
        n = math.hypot(bx - ax, by - ay)
        ex, ey = (bx - ax) / n, (by - ay) / n
        t, d = (wx - ax) * ex + (wy - ay) * ey, -(wx - ax) * ey + (wy - ay) * ex
        hit |= (t >= -width / 2) & (t <= n + width / 2) & (np.abs(d) <= width / 2)
    gray = np.where(hit & ok, WHITE, BLACK).reshape(480, SS, 640, SS).mean(axis=(1, 3))
    return np.repeat(gray[:, :, None], 3, axis=2).astype(np.uint8)


def arrows(pose, far=FAR):
    """Return the arrows seen from map pose as [(tail, head)] in map coordinates."""
    _, lines, top = detect(render(pose), CAM, LP)
    c, s = math.cos(pose[2]), math.sin(pose[2])

    def world(p):
        return pose[0] + c * p[0] - s * p[1], pose[1] + s * p[0] + c * p[1]

    return [(world(a.tail), world(a.head)) for a in find_arrows(top, lines, LP, far)]


# 화살표 선 이름, 그 화살표가 믿을 거리 안에 보이는 자리 (차로 가운데)
ON_LINE = [
    ('arrow_entry', (1.90, 1.135, WEST)),  # 입구 40 cm 뒤 출발 길 위
    ('arrow_uturn_in_b', (0.56, 1.135, WEST)),
    ('arrow_uturn_out_b', (0.24, 0.70, SOUTH)),
    ('arrow_exit', (1.36, 0.37, EAST)),
]


@pytest.mark.parametrize(('name', 'pose'), ON_LINE)
def test_finds_each_arrow_from_its_lane(name, pose):
    found = arrows(pose)
    assert len(found) == 1
    (tail, head), (p0, p1, _) = found[0], LINES[name]
    assert math.dist(tail, p0) < 0.005 and math.dist(head, p1) < 0.005


@pytest.mark.parametrize(
    ('name', 'pose'),
    [
        ('arrow_entry', (1.90, 1.16, WEST + math.radians(5))),  # 옆 25 mm, 5 deg
        ('arrow_uturn_in_b', (0.56, 1.039, WEST)),  # N 줄 탐색 선
        ('arrow_uturn_out_b', (0.25, 0.72, SOUTH - math.radians(5))),
        ('arrow_exit', (1.38, 0.299, EAST)),  # P 줄 탐색 선
    ],
)
def test_finds_arrow_off_the_line(name, pose):
    found = arrows(pose)
    assert len(found) == 1
    (tail, head), (p0, p1, _) = found[0], LINES[name]
    assert math.dist(tail, p0) < 0.006 and math.dist(head, p1) < 0.006


def test_far_arrow_is_not_returned():
    pose = (1.95, 1.135, WEST)  # 화살표 머리가 0.37 m 앞
    assert arrows(pose) == [] and len(arrows(pose, far=0.40)) == 1


@pytest.mark.parametrize(
    'pose',
    [(x, 1.241, WEST) for x in (1.3, 1.2, 1.0, 0.8)]  # 평행 줄 탐색 선
    + [(x, 1.039, WEST) for x in (1.6, 1.4, 1.2, 1.0, 0.8)]  # N 줄
    + [(x, 0.299, EAST) for x in (0.5, 0.7, 0.9, 1.1)]  # P 줄
    + [(x, 0.521, EAST) for x in (0.5, 0.7, 0.9, 1.1)],  # M 줄
)
def test_slot_lines_are_not_arrows(pose):
    real = [LINES[name][:2] for name, _ in ON_LINE]
    for tail, head in arrows(pose, far=LP.far):  # 먼 곳까지 봐도 진짜 화살표만
        assert any(
            math.dist(tail, p0) < 0.015 and math.dist(head, p1) < 0.015
            for p0, p1 in real
        )


def test_eye_sees_the_arrow_in_the_robot_frame():
    eye = ArrowEye('', 0.005)  # 시뮬 카메라, 탐색 확정과 같은 오차 기준
    (found,) = eye.see(render((1.90, 1.135, WEST)))  # 입구 화살표 꼬리 0.2 m 뒤
    assert found.tail == pytest.approx((0.20, 0.0), abs=0.005)
    assert found.head == pytest.approx((0.32, 0.0), abs=0.005)


def test_eye_hides_arrows_on_objects():
    eye, rgb = ArrowEye('', 0.005), render((1.90, 1.135, WEST))
    on_it = [(0.26, 0.0, 0.0, 0.08, 0.04, 0.10)]  # 화살표 위에 놓인 물체 (로봇 기준)
    beside = [(0.26, 0.15, 0.0, 0.05, 0.03, 0.10)]  # 옆 15 cm 의 물체
    assert eye.see(rgb, on_it) == [] and len(eye.see(rgb, beside)) == 1
