"""src/pinky_wall_parking_vision/test/test_border_streaks.py

화면 좌우 끝을 따라 생긴 가짜 선 버리기 시험

역할: line_extract.drop_border_streaks (영상 좌우 끝 띠 안에만 있고 화면 테두리 방향과 나란한 조각 버림) 를 확인한다.
      - 실물 1호기 영상 (2026-12-07 AC_B_f 2 회차 bag, 출발 직후 r3_edge_a / r3_edge_b, 칸 쪽으로 25 deg
        돈 r3_edge_turn):
        끄면 (edge_px 0) 화면 오른쪽 끝을 따라 바닥에서 비스듬한 가짜 선이 잡히고, 켜면 (기본) 하나도 없음
      - 실물 영상에서 진짜 선은 그대로: 화면 오른쪽 끝으로 들어오는 칸 A 입구 선 (r3_lane_edge, 차선 쪽 -0.1325),
        돌아서 본 입구 선 (r3_edge_turn, 23 deg) 은 켜도 같은 선. 기준 값 = 테이프 가운데 (line_fit, 12-09:
        그 전 기준 -0.136 / 3.4 deg 는 테이프 두 가장자리 -0.127, -0.136 을 선 2 개로 잡던 때의 한쪽 가장자리)
      - 합성 영상: 무늬 없는 판에 화면 끝 밝은 둔덕 (밝기 20, 끝에서 20 px 안쪽이 가장 밝음, 조명 경사 있음 / 없음),
        좌우 양쪽: 끄면 테두리와 나란한 선, 켜면 없음
      - 합성 영상: 칸 선 (검은 판 + 흰 선 / 흰 판 + 파란 선) 을 칸 쪽 -20 ~ +10 deg, 옆 -40 / 0 / +30 mm, 앞
        0.0 ~ 0.3 m 자세로 보고, 화면 끝 둔덕까지 더해도 끈 경우에 찾은 차선 쪽 선 (-0.14) 과 연석 선 (-0.26) 을 켜도 1
        mm, 0.5 deg 안으로 찾음
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_vision/test/test_border_streaks.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 읽기
import numpy as np  # 배열
import pytest  # 시험 틀
from pinky_wall_parking_vision.border_streaks import border_dirs  # 화면 테두리 방향

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import load_camera  # 1호기 카메라
from pinky_wall_parking_vision.line_extract import (
    ExtractParams,  # edge_px
    detect,  # 시험 대상
)
from pinky_wall_parking_vision.line_slot import LineParams  # 검출 파라미터
from test_line_slot import (
    CAM,  # 합성 카메라 (같은 폴더)
    render,  # 합성 영상 (같은 폴더)
)

HERE = os.path.dirname(__file__)
OLD_FILE = os.path.join(
    HERE, 'data', 'camera_pinky1_2026-11-30.yaml'
)  # 기준을 잡은 때의 보정값
REAL_CAM = load_camera(OLD_FILE)
REAL_LP = replace(
    LineParams(), far=REAL_CAM.depth_range(0.005, LineParams().near, LineParams().far)
)  # 탐색 노드와 같음
OFF = ExtractParams(edge_px=0)  # 버리기 끔 (이전 동작)
WHITE, BLACK, BLUE = np.full(3, 235.0), np.full(3, 60.0), np.array([26.0, 77.0, 204.0])


def real(name):
    """Return the RGB image of test/data/<name>.jpg (1호기 실물 영상, 압축 그대로)."""
    return cv2.cvtColor(
        cv2.imread(os.path.join(HERE, 'data', name + '.jpg')), cv2.COLOR_BGR2RGB
    )


def along_border(lines, cam, lp, deg=10.0, px=64):
    """Return the lines within deg of an image border direction whose both ends are
    within px of that border.
    """
    dirs, out = border_dirs(cam, lp), []
    for th, d, s0, s1 in lines:
        e = np.array([math.cos(th), math.sin(th)])
        n = np.array([-math.sin(th), math.cos(th)])
        u = cam.pixel(np.array([e * s0 + n * d, e * s1 + n * d]))[0][
            :, 0
        ]  # 양 끝 픽셀 열
        for b, near in zip(
            dirs, (u < px, u > cam.size[0] - 1 - px), strict=False
        ):  # 왼쪽, 오른쪽 테두리
            if near.all() and abs(math.remainder(th - b, math.pi)) < math.radians(deg):
                out.append((th, d, s0, s1))
    return out


def signed(lines):
    """Return (deg in [0, 180), lateral offset) of lines, with the offset sign of the
    0-deg direction.
    """
    return [
        (math.degrees(th) % 180.0, d if th < math.pi / 2 else -d)
        for th, d, _, _ in lines
    ]


def ridge(rgb, amp=20.0, side=1, peak=20, glare=0.0, seed=1):
    """Return rgb with a bright ridge along one image border (side 1 = right, -1 = left)
    plus floor noise.
    """
    u = np.arange(rgb.shape[1], dtype=float)
    d = (rgb.shape[1] - 1 - u) if side > 0 else u  # 테두리에서 거리 (px)
    prof = np.clip(1 - np.abs(d - peak) / peak, 0, 1) * amp * (
        d < 2 * peak
    ) + glare * np.clip(1 - d / 200, 0, 1)
    noise = np.random.default_rng(seed).normal(0.0, 1.5, rgb.shape[:2])
    return np.clip(rgb + (prof[None, :] + noise)[..., None], 0, 255).astype(np.uint8)


@pytest.mark.parametrize('name', ['r3_edge_a', 'r3_edge_b', 'r3_edge_turn'])
def test_real_border_streak_dropped(name):
    rgb = real(name)
    assert along_border(
        detect(rgb, cam=REAL_CAM, lp=REAL_LP, xp=OFF)[1], REAL_CAM, REAL_LP
    )  # 끄면 가짜 선
    assert not along_border(
        detect(rgb, cam=REAL_CAM, lp=REAL_LP)[1], REAL_CAM, REAL_LP
    )  # 켜면 없음


@pytest.mark.parametrize(
    'name, deg, offset',
    [('r3_lane_edge', 2.5, -0.1325), ('r3_edge_turn', 23.5, -0.103)],
)
def test_real_lines_kept(name, deg, offset):
    rgb = real(name)
    before, after = (
        signed(detect(rgb, cam=REAL_CAM, lp=REAL_LP, xp=xp)[1])
        for xp in (OFF, ExtractParams())
    )
    assert any(
        abs(a - deg) < 0.5 and abs(o - offset) < 0.002 for a, o in before
    )  # 끈 경우 진짜 선 (기준)
    assert any(
        abs(a - deg) < 0.5 and abs(o - offset) < 0.002 for a, o in after
    )  # 켜도 같은 선


@pytest.mark.parametrize('side', [1, -1])
@pytest.mark.parametrize('glare', [0.0, 15.0])
def test_synthetic_ridge_dropped(side, glare):
    floor = np.full((480, 640, 3), 60.0)  # 무늬 없는 검은 판
    rgb = ridge(floor, side=side, glare=glare)
    assert along_border(
        detect(rgb, xp=OFF)[1], CAM, LineParams()
    )  # 끄면 테두리 따라 선
    assert detect(rgb)[1] == []  # 켜면 없음


POSES = [
    (x, y, math.radians(a))
    for x in (0.0, 0.15, 0.3)
    for y in (-0.04, 0.0, 0.03)
    for a in (-20, -10, 0, 10)
]


def best_error(lines, pose, want):
    """Return the smallest lateral error (m) of a line within 1 deg of the world line y
    = want, or None.
    """
    # 로봇 기준 방향, 선까지 거리
    deg = math.degrees(-pose[2]) % 180.0
    dist = abs(want - pose[1])
    errs = [
        abs(abs(o) - dist)
        for a, o in signed(lines)
        if abs(math.remainder(a - deg, 180.0)) < 1.0
    ]
    return min(errs, default=None)


@pytest.mark.parametrize('line, floor', [(WHITE, BLACK), (BLUE, WHITE)])
def test_slot_lines_kept_over_poses(line, floor):
    kept = 0
    for i, pose in enumerate(POSES):
        rgb = render(pose, line=line, floor=floor)
        if i % 2:  # 절반은 화면 끝 둔덕도 더함
            rgb = ridge(rgb.astype(float), side=1 if i % 4 == 1 else -1, seed=i)
        before, after = detect(rgb, xp=OFF)[1], detect(rgb)[1]
        for want in (-0.14, -0.26):  # 차선 쪽 선, 연석 선 (world)
            e0 = best_error(before, pose, want)
            if e0 is None or e0 > 0.006:  # 끈 경우도 못 본 선은 건너뜀
                continue
            e1 = best_error(after, pose, want)  # 켜도 찾고, 오차가 늘지 않음
            assert e1 is not None and e1 <= max(e0 + 0.001, 0.003), (pose, want, e0, e1)
            kept += 1
    assert kept >= len(POSES)  # 자세 대부분에서 선이 보임
