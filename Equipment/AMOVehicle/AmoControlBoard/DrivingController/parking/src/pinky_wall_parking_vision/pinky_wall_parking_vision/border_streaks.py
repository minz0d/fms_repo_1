"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/border_streaks.py

영상 테두리 가짜 선 버리기

역할: 영상 좌우 끝 띠에서 테두리 방향으로 뻗은 줄무늬 (카메라 가장자리 가짜 선) 를 찾아 선 마스크에서 버린다 (border_dirs,
      drop_border_streaks). (line_extract.py 에서 나눔, 파일 200 줄 규칙)
"""

import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 색 변환, 형태 필터
import numpy as np  # 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.line_slot import top_view  # 바닥 역투영


def border_dirs(cam, lp):
    """Return the ground directions (rad, base) of the left and right image borders
    (bottom -> 40 % height).
    """
    out = []
    for u in (0.0, cam.size[0] - 1.0):
        g, _ = cam.ground(
            np.array([u, u]), np.array([cam.size[1] - 1.0, 0.4 * cam.size[1]])
        )
        out.append(math.atan2(g[1, 1] - g[0, 1], g[1, 0] - g[0, 0]))
    return out


def drop_border_streaks(top, cam, lp, xp):
    """Return top without pieces that lie in the left / right image border strips and
    run along the border.
    """
    if xp.edge_px <= 0:
        return top
    strip = np.zeros((cam.size[1], cam.size[0]), np.uint8)
    strip[:, : xp.edge_px], strip[:, -xp.edge_px :] = 255, 255  # 좌우 끝 띠 (영상)
    inside = top_view(strip, cam, lp) > 0  # 끝 띠 (바닥 격자)
    n, lab = cv2.connectedComponents((top > 0).astype(np.uint8), connectivity=8)
    total = np.bincount(lab.ravel(), minlength=n)
    part = np.bincount(lab[inside], minlength=n)
    dirs, out = border_dirs(cam, lp), top.copy()
    for i in range(1, n):
        if (
            total[i] < 3 or part[i] < xp.edge_in * total[i]
        ):  # 띠 밖으로 뻗은 조각 = 진짜 선
            continue
        r, q = np.nonzero(lab == i)
        pts = np.column_stack([q, r]).astype(float)
        e = np.linalg.eigh(np.cov((pts - pts.mean(axis=0)).T))[1][
            :, 1
        ]  # 조각 주성분 방향 (격자 = 바닥)
        ang, a, w = math.atan2(e[1], e[0]), pts @ e, pts @ [-e[1], e[0]]
        long_ = np.ptp(a) * lp.res >= xp.edge_len and np.ptp(a) >= 3 * np.ptp(
            w
        )  # 짧고 뭉툭한 조각 = 선 끝 (방향 불확실)
        if long_ and min(
            abs(math.remainder(ang - b, math.pi)) for b in dirs
        ) < math.radians(xp.edge_deg):
            out[lab == i] = 0  # 테두리를 따라 생긴 가짜 선
    return out
