"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_slot.py

바닥 칸 선 -> 평행 주차 칸 (앞 카메라 한 장)

역할: 앞 카메라 영상 한 장에서 바닥과 대비되는 칸 선을 찾아 로봇 기준 (base_footprint, m) 칸 사각형 후보를 낸다. ROS 미사용.
방법: (주차선·차선 검출의 표준 구성: 선 픽셀 뽑기 -> 바닥 역투영 (IPM) -> 직선 검출 -> 기하 조건)
      1. 선 픽셀 뽑기 (line_extract: 기본 = 밝기 대비, 바닥·선 색 무관 / color = 채도 높은 파란 픽셀, 비교용)
         이웃 차 (boxes, 라이다 OBB) 가 있으면 높이 box_h 의 3D 상자를 영상에 투영해 그 안 픽셀을 뺌
         (바닥면 = 차체 그대로, 윗면만 box_margin 넓힘: 차 옆 5 mm 의 차선 쪽 / 연석 선은 살림):
         바퀴 (색 무관) 는 바닥보다 높아 역투영하면 차 뒤로 길게 뻗은 가짜 선이 되기 때문
         상자에 높이 (6 번째 값) 를 주면 그 높이까지 뺌: 높이를 모르는 물체 (라이다가 본 자리) 는 큰 값을 주어
         그 자리 바닥부터 화면 위 끝까지 = 물체 뒤 (세워 둔 블럭 옆면 무늬가 바닥으로 늘어져 가짜 선이 됨, 실물 12-03)
      2. 픽셀 광선을 바닥 (z = 0) 과 만나는 점으로 (camera_model.Camera: 시뮬 기본값 또는 로봇별 보정 파일)
      3. 마스크를 바닥 격자 (res m/칸) 로 역투영 (warpPerspective) -> 직선 (line_fit.fit_lines: 선의 칸
         전체로 맞춤) far 0.70 m: 그보다 멀면 픽셀 1 개가 약 1 cm 깊이라 선이 뭉개짐. 나눔 선 (시선과 수직) 은 가까울 때만 보임
      4. 가장 긴 선 방향과 나란한 선 = 차선 쪽 / 연석 선 후보, 수직 선 = 나눔 선 후보
         나란한 두 선 간격 ~ width, 이웃한 나눔 선 간격 ~ length 인 사각형 = 칸 (본 변 표시)
      선 픽셀 뽑기 (대비 / 색) 와 한 장 검출 (detect) 은 line_extract.
실행: 라이브러리 (line_extract, line_map, test_line_slot 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import dataclass  # 파라미터 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 색 변환, 직선 검출
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import (  # noqa: F401
    Camera,  # noqa: F401 기존 import 호환
    CamParams,  # noqa: F401 기존 import 호환
)


@dataclass
class LineParams:
    hue: tuple = (95, 130)  # color 방식: 파랑 (OpenCV 0~180)
    sat_min: int = 70  # color 방식: 채도 최소 (먼 선은 바닥과 섞여 옅어짐)
    val_min: int = 40  # color 방식: 밝기 최소
    near: float = 0.10  # 바닥 점 앞 최소 (m)
    far: float = 0.70  # 바닥 점 앞 최대 (m, 픽셀 1 개가 약 1 cm 깊이)
    side: float = 0.60  # 바닥 점 옆 최대 (m)
    res: float = 0.002  # 위에서 본 격자 (m/칸)
    min_len: float = 0.03  # 선분 최소 길이 (m)
    merge_d: float = 0.008  # 같은 직선: 선분 끝 -> 선 거리 (m)
    width: float = 0.120  # 칸 폭 (m)
    length: float = 0.230  # 칸 길이 (m)
    tol_w: float = 0.025  # 폭 허용 (m)
    tol_l: float = 0.035  # 길이 허용 (m)
    box_h: float = 0.15  # 이웃 차 상자 높이 (m, 라이다 꼭대기 약 0.125)
    box_margin: float = 0.010  # 이웃 차 상자 윗면 여유 (m, 바닥면은 0)


@dataclass
class SlotRect:
    cx: float  # 칸 중심 x (base, m)
    cy: float  # 칸 중심 y (base, m)
    yaw: float  # 칸 길이 방향 (rad)
    length: float  # 나눔 선 간격 (m)
    width: float  # 두 긴 선 간격 (m, 하나면 기본값)
    edges: str  # 본 변: L 차선 쪽, C 연석, D 나눔 선 2


def line_mask(rgb, lp):
    """Return a uint8 mask of saturated blue pixels in an RGB image."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    return cv2.inRange(hsv, (lp.hue[0], lp.sat_min, lp.val_min), (lp.hue[1], 255, 255))


def occluder_mask(boxes, cam, lp):
    """Return a uint8 mask of pixels covered by boxes (cx, cy, yaw, hl, hw[, height],
    base frame); height = box_h.
    """
    occ = np.zeros((cam.size[1], cam.size[0]), np.uint8)
    for cx, cy, yaw, hl, hw, *h in boxes:
        # 높이 없으면 이웃 차 높이
        co = math.cos(yaw)
        si = math.sin(yaw)
        top = h[0] if h else lp.box_h
        pts = [
            (
                cx + co * sx * (hl + m) - si * sy * (hw + m),
                cy + si * sx * (hl + m) + co * sy * (hw + m),
                z,
            )
            for z, m in ((0.0, 0.0), (top, lp.box_margin))
            for sx in (-1, 1)
            for sy in (-1, 1)
        ]
        px, ok = cam.pixel(pts)
        if ok.sum() >= 3:  # 카메라 앞 모서리만 (뒤쪽 차는 안 보임)
            cv2.fillConvexPoly(
                occ, cv2.convexHull(np.clip(px[ok], -1e5, 1e5).astype(np.int32)), 255
            )
    return occ


def top_view(mask, cam, lp, flags=cv2.INTER_NEAREST, border=cv2.BORDER_CONSTANT):
    """Return the image warped onto the ground grid (rows = y from -side, cols = x from
    0, res m/cell).
    """
    nx, ny = int(lp.far / lp.res) + 1, int(2 * lp.side / lp.res) + 1  # 격자 크기
    corners = np.array(
        [[lp.near, -lp.side], [lp.near, lp.side], [lp.far, lp.side], [lp.far, -lp.side]]
    )
    px, _ = cam.pixel(corners)  # 바닥 네 점 -> 픽셀
    cells = (
        np.column_stack([corners[:, 0], corners[:, 1] + lp.side]) / lp.res
    )  # 바닥 네 점 -> 격자
    h = cv2.getPerspectiveTransform(px.astype(np.float32), cells.astype(np.float32))
    return cv2.warpPerspective(
        mask, h, (nx, ny), flags=flags, borderMode=border
    )  # 바닥 평면 역투영 (IPM)


def find_slots(lines, lp):
    """Return SlotRect candidates (base frame) from merged ground lines."""
    if not lines:
        return []
    th0 = max(lines, key=lambda ln: ln[3] - ln[2])[0]  # 긴 선 방향
    par, per = [], []  # 나란한 선 (거리), 수직 선 (위치)
    for th, d, s0, s1 in lines:
        dth = (th - th0 + math.pi / 2) % math.pi - math.pi / 2
        if abs(dth) < math.radians(10):
            par.append(d if abs(th - th0) < math.pi / 2 else -d)
        elif abs(abs(dth) - math.pi / 2) < math.radians(10):
            n = np.array([-math.sin(th), math.cos(th)])  # 수직 선 법선
            mid = (
                n * d + np.array([math.cos(th), math.sin(th)]) * (s0 + s1) / 2
            )  # 수직 선 가운데
            per.append(mid @ np.array([math.cos(th0), math.sin(th0)]))
    par, per = sorted(par, key=abs), sorted(per)  # 가까운 선부터, 앞뒤 순
    pair = next(
        (
            (a, b)
            for i, a in enumerate(par)
            for b in par[i + 1 :]
            if abs(abs(a - b) - lp.width) < lp.tol_w
        ),
        None,
    )
    if pair:
        mid_d, width, edges = (pair[0] + pair[1]) / 2, abs(pair[1] - pair[0]), 'LC'
    elif par:
        mid_d = par[0] + math.copysign(lp.width / 2, par[0])
        width = lp.width
        edges = 'L'
    else:
        return []
    e = np.array([math.cos(th0), math.sin(th0)])
    n = np.array([-math.sin(th0), math.cos(th0)])
    out = []
    for s0, s1 in zip(per, per[1:], strict=False):
        if abs(s1 - s0 - lp.length) < lp.tol_l:
            c = e * (s0 + s1) / 2 + n * mid_d  # 칸 중심
            yaw = th0 if math.cos(th0) >= 0 else th0 - math.pi  # 로봇 앞 방향 쪽
            out.append(
                SlotRect(float(c[0]), float(c[1]), yaw, s1 - s0, width, edges + 'D')
            )
    return out
