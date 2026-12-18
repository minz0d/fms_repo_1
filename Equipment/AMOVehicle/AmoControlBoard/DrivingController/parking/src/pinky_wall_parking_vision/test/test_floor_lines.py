"""src/pinky_wall_parking_vision/test/test_floor_lines.py - 엿보기용 바닥 선 자르기·진짜 끝 단위 시험

역할: floor_lines 가 실물 카메라 파일 (config/camera_pinky1.yaml, 믿을 거리 ArrowEye.far) 로
      - 믿을 거리 너머로 뻗은 선을 버리지 않고 far 에서 자르는지 (12-16 실물: 평행 줄 차로 선이 늘 버려짐),
        자른 끝은 진짜 끝이 아님
      - 화면 안에서 끝나는 나눔 선 끝 = 진짜 끝, 화면 옆 가장자리에서 잘린 끝 = 아님
      - 물체에 가려진 끝 = 아님, 두 끝 모두 너머면 버림
      을 확인한다.
실행: python3 -m pytest src/pinky_wall_parking_vision/test/test_floor_lines.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 파일 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 가림 마스크

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.arrow_find import ArrowEye  # 실물 카메라·믿을 거리
from pinky_wall_parking_vision.floor_lines import floor_lines, seen_floor  # 시험 대상

CAM_FILE = Path(__file__).resolve().parents[1] / 'config' / 'camera_pinky1.yaml'
EYE = ArrowEye(str(CAM_FILE), 0.005)


def line(a, b):
    """Return the fit_lines form (theta, d, s0, s1) of the segment a-b."""
    th = math.atan2(b[1] - a[1], b[0] - a[0])
    e, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    d = n[0] * a[0] + n[1] * a[1]
    s = sorted(e[0] * p[0] + e[1] * p[1] for p in (a, b))
    return th, d, s[0], s[1]


def ends_of(a, b, occ=None):
    return floor_lines([line(a, b)], EYE.cam, EYE.lp, EYE.far, occ)


def test_a_long_parallel_line_is_cut_at_far_not_dropped():
    ((a, b, real),) = ends_of((0.2, 0.05), (0.6, 0.05))
    assert abs(max(a[0], b[0]) - EYE.far) < 1e-9 and abs(min(a[0], b[0]) - 0.2) < 1e-9
    near = 0 if a[0] < b[0] else 1
    assert real[near] and not real[1 - near]  # 가까운 끝 = 진짜, 자른 끝 = 아님


def test_a_divider_end_inside_the_view_is_true_and_a_side_cut_is_not():
    ((_, _, real),) = ends_of((0.28, 0.02), (0.28, 0.5))  # 화면 옆으로 나감
    assert real[0] and not real[1]


def test_a_hidden_end_is_not_true_and_far_lines_are_dropped():
    occ = np.full((EYE.cam.size[1], EYE.cam.size[0]), 255, np.uint8)  # 모두 가림
    ((_, _, real),) = ends_of((0.25, 0.02), (0.3, 0.02), occ)
    assert real == (False, False)
    assert not ends_of((0.4, 0.0), (0.45, 0.0))
    assert seen_floor(EYE.cam, EYE.lp, EYE.far, None, 0.25, 0.0)
