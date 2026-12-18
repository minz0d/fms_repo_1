"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/camera_model.py

앞 카메라 모델 (픽셀 <-> 바닥) + 로봇별 보정 파일

역할: 핑키 앞 카메라의 내부 값·장착 자세로 영상 픽셀과 바닥 점 (base_footprint, z = 0) 을 서로 바꾼다. ROS 미사용.
방법: (바닥 역투영 IPM 의 표준 구성: 핀홀 모델 + 장착 자세, 왜곡은 먼저 펴서 핀홀로 다룸)
      - 기본값 (CamParams()) = 시뮬 카메라: 화각 hfov 에서 초점 거리, 주점 = 화면 가운데, URDF 장착 위치, 숙임
        tilt_deg
      - 실물: camera_calibration 결과 (ost.yaml 형식: camera_matrix K, distortion_coefficients
        D, projection_matrix P)
        + 바닥 판 solvePnP 로 잰 외부 값 (tilt_deg 아래로 +, roll_deg 카메라 오른쪽 위로 +, cam_z 바닥 위 높이
        m)
        rectify: initUndistortRectifyMap + remap 으로 왜곡을 편 영상 (image_proc rectify 와 같은
                 처리),
        편 영상의 내부 값 = P. 왜곡이 없으면 rectify 는 영상을 그대로 돌려줌
      - 재지 않은 값 (카메라 앞뒤 x, 좌우 y, 좌우 방향 yaw) 은 URDF 값 그대로
      - depth_error (실물 파일, 없어도 됨): 앞 거리별로 잰 선 위치 오차 [[앞 거리 m, 오차 m], ...] (가까운 거리부터).
        sure_range 가 이 표에서 오차가 tol 이하인 가장 먼 거리를 냄. 표가 없으면 (시뮬) 영상 한 줄 깊이 기준
        (depth_range) 그대로.
        재는 도구: tools/check/cam_depth_error.py (주행 녹화의 가로 선을 가까이서 본 자리와 비교)
실행: 라이브러리 (line_slot, line_extract, line_map 에서 호출). 로봇별 파일: config/camera_pinky1.yaml
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import dataclass  # 파라미터 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 왜곡 펴기
import numpy as np  # 배열
import yaml  # 보정 파일 읽기


@dataclass
class CamParams:
    width: int = 640  # 영상 폭 (px)
    height: int = 480  # 영상 높이 (px)
    hfov: float = 0.934  # 수평 화각 (rad, 53.5 deg, k 없을 때)
    tilt_deg: float = 8.0  # 아래로 기울기 (deg)
    mount: tuple = (0.020, 0.0, 0.0775)  # base_footprint -> 마운트 (m)
    link: tuple = (0.015, 0.0, -0.0121)  # 마운트 -> 카메라 (마운트 좌표)
    roll_deg: float = 0.0  # 옆 기울기 (deg, 카메라 오른쪽 위로 +)
    cam_z: float = None  # 카메라 바닥 위 높이 (m, None = URDF)
    k: tuple = None  # 내부 행렬 3 x 3 (행 순서, None = hfov)
    dist: tuple = None  # 왜곡 계수 (plumb_bob, None = 없음)
    p: tuple = None  # 편 영상 투영 3 x 4 (None = k)
    err: tuple = None  # 앞 거리별 선 위치 오차 ((m, m), ...)


class Camera:
    """Pinhole camera on the Pinky (optical: x right, y down, z forward) for pixel <->
    ground.
    """

    def __init__(self, p=None):
        p = p or CamParams()
        self.size = (p.width, p.height)  # 영상 크기 (px)
        self.err = p.err  # 잰 선 위치 오차 표 (없으면 None)
        if p.k is None:  # 시뮬: 화각, 화면 가운데
            self.f = self.fy = (p.width / 2) / math.tan(
                p.hfov / 2
            )  # 초점 거리 (px, 정사각 픽셀)
            self.c = (p.width / 2, p.height / 2)  # 주점 (픽셀 중심 + 0.5 기준)
        else:  # 실물: 편 영상 내부 값 P
            m = np.array(p.p if p.p is not None else p.k, float).reshape(3, -1)
            self.f, self.fy = m[0, 0], m[1, 1]  # 초점 거리 x, y (px)
            self.c = (m[0, 2] + 0.5, m[1, 2] + 0.5)  # 주점 (OpenCV 픽셀 좌표 + 0.5)
        self.maps = None  # 왜곡 펴기 맵
        if p.dist is not None and np.any(np.asarray(p.dist) != 0):
            k = np.array(p.k, float).reshape(3, 3)
            new = np.array(p.p if p.p is not None else p.k, float).reshape(3, -1)[:, :3]
            self.maps = cv2.initUndistortRectifyMap(
                k, np.asarray(p.dist, float), None, new, self.size, cv2.CV_16SC2
            )
        # roll + = 오른쪽 위로
        t = math.radians(p.tilt_deg)
        r = math.radians(-p.roll_deg)
        ry = np.array(
            [[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]]
        )
        rz = np.array(
            [[math.cos(r), -math.sin(r), 0], [math.sin(r), math.cos(r), 0], [0, 0, 1]]
        )
        self.pos = np.array(p.mount) + ry @ np.array(p.link)  # 카메라 위치 (base)
        if p.cam_z is not None:
            self.pos[2] = p.cam_z  # 잰 높이
        self.rot = (
            ry @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float) @ rz
        )  # base <- optical

    def rectify(self, img):
        """Return the image with lens distortion removed (the same image when there is
        no distortion).
        """
        if self.maps is None:
            return img
        return cv2.remap(img, self.maps[0], self.maps[1], cv2.INTER_LINEAR)

    def ground(self, u, v):
        """Return ground points (N, 2) and a validity mask for pixel centers (u, v)
        (index coords).
        """
        rays = np.stack(
            [
                (np.asarray(u) + 0.5 - self.c[0]) / self.f,
                (np.asarray(v) + 0.5 - self.c[1]) / self.fy,
                np.ones(np.shape(u)),
            ]
        )
        rb = self.rot @ rays  # 광선 (base)
        ok = rb[2] < -1e-6  # 아래로 향하는 광선
        s = np.where(ok, -self.pos[2] / np.where(ok, rb[2], -1.0), 0.0)  # 바닥까지 배수
        return (self.pos[:2, None] + rb[:2] * s).T, ok

    def pixel(self, pts):
        """Return pixel coords (N, 2, index) and an in-front mask for ground (N, 2) or
        3D (N, 3) points.
        """
        pts = np.asarray(pts, dtype=float)
        if pts.shape[1] == 2:
            pts = np.column_stack([pts, np.zeros(len(pts))])  # 바닥 점 (z = 0)
        pb = pts - self.pos  # 카메라 -> 점 (base)
        po = pb @ self.rot  # optical 좌표
        ok = po[:, 2] > 1e-6
        z = np.where(ok, po[:, 2], 1.0)
        return np.column_stack(
            [
                self.f * po[:, 0] / z + self.c[0] - 0.5,
                self.fy * po[:, 1] / z + self.c[1] - 0.5,
            ]
        ), ok

    def row_depth(self, x):
        """Return the ground depth (m) covered by one pixel row straight ahead at
        distance x (m, base).
        """
        px, _ = self.pixel([[x, 0.0], [x + 1e-3, 0.0]])
        return 1e-3 / max(abs(px[1, 1] - px[0, 1]), 1e-9)

    def depth_range(self, tol, near, far):
        """Return the largest x in [near, far] whose pixel row depth is <= tol (near if
        none; far if all).
        """
        if self.row_depth(far) <= tol:
            return far
        lo, hi = near, far  # 줄 깊이는 멀수록 커짐
        for _ in range(40):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if self.row_depth(mid) <= tol else (lo, mid)
        return lo

    def sure_range(self, tol, near, far):
        """Return the largest x in [near, far] up to which the measured line error is <=
        tol (far if no table).
        """
        if not self.err:
            return far  # 잰 값 없음: 줄 깊이 기준 (far) 그대로
        d, e = np.asarray(self.err, float).T
        over = np.nonzero(e > tol)[0]  # 오차가 tol 을 넘는 거리들
        if not len(over):
            return far
        k = over[0]  # 처음 넘는 자리 = 그 앞까지 믿음 (두 점 사이 보간)
        x = (
            near
            if k == 0
            else float(np.interp(tol, e[k - 1 : k + 1], d[k - 1 : k + 1]))
        )
        return max(near, min(far, x))


def load_camera(path):
    """Return a Camera from a robot camera file (ost.yaml + tilt_deg, roll_deg, cam_z);
    '' = simulator camera.
    """
    if not path:
        return Camera()
    with open(path) as f:
        c = yaml.safe_load(f)
    return Camera(
        CamParams(
            width=int(c['image_width']),
            height=int(c['image_height']),
            tilt_deg=float(c['tilt_deg']),
            roll_deg=float(c.get('roll_deg', 0.0)),
            cam_z=float(c['cam_z']) if 'cam_z' in c else None,
            k=tuple(c['camera_matrix']['data']),
            dist=tuple(c['distortion_coefficients']['data']),
            p=tuple(c['projection_matrix']['data'])
            if 'projection_matrix' in c
            else None,
            err=tuple(map(tuple, c['depth_error'])) if 'depth_error' in c else None,
        )
    )
