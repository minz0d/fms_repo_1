"""src/pinky_wall_parking_vision/test/test_camera_model.py - camera_model 단위 시험

역할: 카메라 모델 (시뮬 기본값, 실물 보정 파일) 의 픽셀 <-> 바닥 변환과 왜곡 펴기를 확인한다.
방법: - 기본값은 옮기기 전 line_slot.Camera 와 같은 값 (초점 거리, 주점, 위치)
      - 보정 파일 (config/camera_pinky1.yaml) 을 읽으면 숙임·옆 기울기·높이가 파일 값과 같음
        (옆 기울기는 runs/cam_extrinsic.py 와 같은 정의: 카메라 오른쪽 위로 +)
      - 바닥 점 -> 픽셀 -> 바닥 점 왕복이 같음
      - 원본 영상 (왜곡 있음) 에 cv2.projectPoints 로 찍은 점을 undistortPoints (P) 로 편 위치 =
        Camera.pixel
      - 왜곡 펴기: 원본 영상의 한 점 무늬가 편 영상에서 Camera.pixel 위치로 옮겨짐, 왜곡 없으면 그대로
      - 영상 한 줄의 바닥 깊이: 멀수록 커짐 (시뮬 0.3 m 약 1.9 mm, 0.7 m 약 11 mm). depth_range(5 mm) 는 그
        깊이가 5 mm 가 되는 거리 (시뮬 약 0.48 m), 범위 끝에서는 near / far
      - sure_range: 잰 오차 표에서 오차 <= tol 인 가장 먼 거리 (두 점 사이 보간), 표가 없으면 far
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_vision/test/test_camera_model.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from pathlib import Path  # 보정 파일 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 투영, 왜곡
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import (
    Camera,  # 시험 대상
    CamParams,  # 카메라 값 묶음
    load_camera,  # 보정 파일 읽기
)

FILE = (
    Path(__file__).resolve().parents[1] / 'config' / 'camera_pinky1.yaml'
)  # 1호기 보정 파일
PTS = np.array(
    [[0.15, 0.0], [0.3, -0.1], [0.6, 0.2], [0.45, -0.25]]
)  # 바닥 점 (base, m)


def raw_camera(cam):
    """Return K, D and the base <- optical pose (rvec, tvec of base in the optical
    frame) from the file.
    """
    import yaml

    c = yaml.safe_load(FILE.read_text())
    k = np.array(c['camera_matrix']['data'], float).reshape(3, 3)
    d = np.array(c['distortion_coefficients']['data'], float)
    rvec, _ = cv2.Rodrigues(cam.rot.T)  # optical <- base
    return k, d, rvec, -cam.rot.T @ cam.pos


def test_default_matches_previous_model():
    cam = Camera()
    assert math.isclose(cam.f, 320 / math.tan(0.934 / 2)) and cam.f == cam.fy
    assert cam.c == (320, 240) and cam.rectify is not None
    t = math.radians(8.0)  # 옮기기 전 위치 계산
    want = (
        0.020 + 0.015 * math.cos(t) - 0.0121 * math.sin(t),
        0.0,
        0.0775 - 0.015 * math.sin(t) - 0.0121 * math.cos(t),
    )
    assert np.allclose(cam.pos, want)
    img = np.random.default_rng(0).integers(0, 255, (480, 640, 3), np.uint8)
    assert cam.rectify(img) is img  # 왜곡 없음 = 그대로


def test_file_pose_values():
    cam = load_camera(str(FILE))
    up, xc, yc, zc = np.array([0, 0, 1.0]), cam.rot[:, 0], cam.rot[:, 1], cam.rot[:, 2]
    assert math.isclose(cam.pos[2], 0.0636)  # 높이
    assert math.isclose(math.degrees(math.asin(-zc @ up)), 10.3, abs_tol=1e-9)  # 숙임
    assert math.isclose(
        math.degrees(math.atan2(xc @ up, -(yc @ up))), -1.74, abs_tol=1e-9
    )  # 옆 기울기
    assert math.isclose(cam.f, 576.15662) and math.isclose(
        cam.c[1], 257.11161 + 0.5
    )  # P 내부 값


def test_file_round_trip():
    cam = load_camera(str(FILE))
    px, ok = cam.pixel(PTS)
    back, ok2 = cam.ground(px[:, 0], px[:, 1])
    assert ok.all() and ok2.all() and np.allclose(back, PTS, atol=1e-9)


def test_pixel_matches_opencv_rectified():
    cam = load_camera(str(FILE))
    k, d, rvec, tvec = raw_camera(cam)
    pts3 = np.column_stack([PTS, np.zeros(len(PTS))])
    raw, _ = cv2.projectPoints(pts3, rvec, tvec, k, d)  # 원본 영상 위치 (왜곡 있음)
    p = np.array([[576.15662, 0, 326.72519], [0, 577.09418, 257.11161], [0, 0, 1]])
    rect = cv2.undistortPoints(raw, k, d, P=p).reshape(-1, 2)  # 편 영상 위치
    assert np.allclose(rect, cam.pixel(PTS)[0], atol=0.05)


def test_rectify_moves_dot_to_pixel():
    cam = load_camera(str(FILE))
    k, d, rvec, tvec = raw_camera(cam)
    pt = np.array([[0.20, 0.08, 0.0]])  # 화면 왼쪽 아래 가장자리 바닥 점 (왜곡 약 2 px)
    raw = cv2.projectPoints(pt, rvec, tvec, k, d)[0].reshape(2)
    img = np.zeros((480, 640), np.uint8)
    cv2.circle(
        img, (int(round(raw[0])), int(round(raw[1]))), 3, 255, -1
    )  # 원본 영상의 점 무늬
    v, u = np.nonzero(cam.rectify(img) > 127)
    want = cam.pixel(pt[:, :2])[0][0]
    assert (
        math.hypot(u.mean() - want[0], v.mean() - want[1]) < 1.0
    )  # 편 영상에서 같은 자리 (px)


def test_row_depth_and_range():
    cam = Camera()
    d = [cam.row_depth(x) for x in (0.2, 0.3, 0.5, 0.7)]
    assert (
        all(a < b for a, b in zip(d, d[1:], strict=False))
        and 0.0015 < d[1] < 0.0025
        and 0.010 < d[3] < 0.012
    )
    r = cam.depth_range(0.005, 0.10, 0.70)
    assert 0.45 < r < 0.50 and abs(cam.row_depth(r) - 0.005) < 1e-5
    assert (
        cam.depth_range(1.0, 0.10, 0.70) == 0.70
        and cam.depth_range(1e-6, 0.10, 0.70) == 0.10
    )


def test_sure_range_from_measured_error_table():
    cam = Camera(
        CamParams(err=((0.30, 0.002), (0.34, 0.004), (0.38, 0.008)))
    )  # 앞 거리 m, 잰 오차 m
    assert (
        abs(cam.sure_range(0.005, 0.10, 0.45) - 0.35) < 1e-9
    )  # 4 mm 와 8 mm 사이 보간
    assert cam.sure_range(0.010, 0.10, 0.45) == 0.45  # 표 전체가 tol 안 = far
    assert (
        cam.sure_range(0.001, 0.10, 0.45) == 0.10
    )  # 가장 가까운 값부터 넘음 = 믿을 거리 없음
    assert cam.sure_range(0.005, 0.10, 0.32) == 0.32  # far 보다 멀리는 안 감
    assert Camera().sure_range(0.005, 0.10, 0.45) == 0.45  # 표 없음 (시뮬) = far 그대로
    real = load_camera(str(FILE))  # 실물 파일의 표: 줄 깊이 기준보다 가까움
    assert (
        0.10 < real.sure_range(0.005, 0.10, 0.70) < real.depth_range(0.005, 0.10, 0.70)
    )
