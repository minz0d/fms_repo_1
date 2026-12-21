"""Korean stereo demo rendering and selection adapter."""

from typing import Any

import numpy as np

from face_relief import GROUPS, color_for
from shape_banner import text


def metric_panel(surface: Any) -> Any:
    view = np.zeros((380, 640, 3), np.uint8)
    text(view, 'Δh = (코끝 - 비교 부위) · 얼굴 바깥 방향', (10, 24), size=0.48)
    labels = [
        ('brow_L', '눈썹 부위(좌)'),
        ('brow_R', '눈썹 부위(우)'),
        ('cheek_L', '광대 부위(좌)'),
        ('cheek_R', '광대 부위(우)'),
        ('jaw_L', '턱선(좌)'),
        ('jaw_R', '턱선(우)'),
        ('chin_tip', '턱끝'),
        ('nose_root', '코뿌리'),
        ('nose_bridge_upper', '콧대 상부'),
        ('nose_bridge_middle', '콧대 중부'),
        ('nose_base', '코밑'),
        ('nose_wing_L', '콧방울(좌)'),
        ('nose_wing_R', '콧방울(우)'),
    ]
    for i, (name, title) in enumerate(labels):
        y = 48 + 22 * i
        value = surface['delta_h_mm'].get('tip_minus_' + name) if surface else None
        count = surface['region_valid_counts'].get(name, 0) if surface else 0
        display = f'{value:+7.2f} mm' if value is not None else '측정 불가'
        text(view, '코끝 - ' + title, (12, y), color_for(name), 0.46)
        text(view, display, (300, y), color_for(name), 0.46)
        text(view, f'[{count}/{len(GROUPS[name])}]', (475, y), color_for(name), 0.46)
    if surface:
        rms = surface['surface_nonplanarity_rms_mm']
        span = surface['surface_relief_p05_p95_mm']
        text(
            view,
            f'비평면 RMS: {rms:.2f} mm | 입체 높이 범위: {span:.2f} mm'
            if rms is not None and span is not None
            else '비평면 정도: 측정 불가',
            (12, 352),
            size=0.43,
        )
    return view
