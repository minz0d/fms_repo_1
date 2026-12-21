"""Korean stereo demo rendering and selection adapter."""

from typing import Any

import cv2
import numpy as np

from face_relief import GROUPS, MEASUREMENT_IDS, NOSE_PROFILE, color_for
from shape_banner import text


def cloud_panel(xyz: Any, valid: Any, surface: Any) -> Any:
    view = np.zeros((380, 640, 3), np.uint8)
    text(view, '실측 스테레오 점: 얼굴 기준 3D 보기', (10, 23))
    text(view, 'H축: 얼굴 바깥 방향 | 모델의 추정 깊이 미사용', (10, 45), size=0.4)
    if not surface or surface['normal_outward'] is None:
        text(view, '신뢰할 수 있는 눈썹·광대·턱 기준점 대기 중', (20, 180))
        return view
    n = np.array(surface['normal_outward'])
    center = np.array(surface['reference_center_mm'])
    regions = {
        k: np.array(v) if v is not None else None
        for k, v in surface['region_xyz_mm'].items()
    }
    up = regions.get('forehead')
    down = regions.get('chin_area')
    upvec = (
        up - down if up is not None and down is not None else np.array([0.0, -1.0, 0.0])
    )
    upvec -= n * (upvec @ n)
    if np.linalg.norm(upvec) < 1e-6:
        return view
    upvec /= np.linalg.norm(upvec)
    horizontal = np.cross(upvec, n)
    ids = np.array(MEASUREMENT_IDS)
    ids = ids[valid[ids]]
    local = np.c_[
        (xyz[ids] - center) @ horizontal,
        (xyz[ids] - center) @ upvec,
        (xyz[ids] - center) @ n,
    ]
    if not len(local):
        return view
    raw = np.c_[local[:, 0] + 0.65 * local[:, 2], -local[:, 1] + 0.25 * local[:, 2]]
    extent = np.percentile(np.abs(raw), 95, axis=0)
    scale = min(245 / max(extent[0], 1), 145 / max(extent[1], 1))

    def project(point: Any) -> Any:
        p = np.asarray(point) - center
        h = p @ n
        return np.rint(
            [
                320 + scale * ((p @ horizontal) + 0.65 * h),
                215 + scale * (-(p @ upvec) + 0.25 * h),
            ]
        ).astype(int)

    for x in np.linspace(-80, 80, 5):
        a = project(center + horizontal * x + upvec * -90)
        b = project(center + horizontal * x + upvec * 90)
        cv2.line(view, tuple(a), tuple(b), (35, 45, 55), 1)
    for y in np.linspace(-90, 90, 5):
        a = project(center + upvec * y - horizontal * 80)
        b = project(center + upvec * y + horizontal * 80)
        cv2.line(view, tuple(a), tuple(b), (35, 45, 55), 1)
    for name, ids in GROUPS.items():
        for i in ids:
            if valid[i]:
                cv2.circle(view, tuple(project(xyz[i])), 3, color_for(name), -1)
    previous = None
    for i in NOSE_PROFILE:
        if not valid[i]:
            previous = None
            continue
        point = tuple(project(xyz[i]))
        if previous is not None:
            cv2.line(view, previous, point, (0, 170, 255), 2)
        previous = point
    for name, short in [
        ('nose_tip', 'N1'),
        ('brow_L', '좌눈썹'),
        ('brow_R', '우눈썹'),
        ('cheek_L', '좌광대'),
        ('cheek_R', '우광대'),
        ('chin_tip', '턱끝'),
    ]:
        if regions[name] is not None:
            p = project(regions[name])
            text(view, short, tuple(p + [5, -5]), color_for(name), 0.36)
    origin = project(center)
    arrow = project(center + n * 40)
    cv2.arrowedLine(
        view, tuple(origin), tuple(arrow), (240, 240, 240), 1, tipLength=0.15
    )
    text(view, '+H', tuple(arrow + [3, 0]), size=0.4)
    text(
        view,
        '추정 형상 | 평면 사진의 점들은 평면에 가까워야 합니다',
        (10, 367),
        size=0.38,
    )
    return view
