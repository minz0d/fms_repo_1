"""Korean display strings and cached Hangul rasterization for OpenCV panels."""

from functools import lru_cache
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT_PATH = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
STRINGS = {
    'HEIGHTS_AVAILABLE': '높이차 측정 가능',
    'INSUFFICIENT_REFERENCE_POINTS': '신뢰할 수 있는 기준점 부족',
    'DEGENERATE_FACE_REFERENCE': '얼굴 기준면 계산 불안정',
    'NOSE_TIP_UNRELIABLE': '코끝 대응점 불안정',
    'NEED_ONE_FACE_IN_BOTH_VIEWS': '양쪽 화면에서 같은 얼굴이 보여야 합니다',
    'TIME_QUALITY_INSUFFICIENT': '양쪽 영상의 시간 일치도 부족',
    'REGISTERED_FACE_NOT_CONFIRMED_IN_CROWD': '여러 얼굴 중 등록된 사용자를 확인할 수 없음',
    'WAITING_REMOTE': '다른 카메라 연결 대기',
    'unlabelled': '미지정',
    'real': '실제 얼굴',
    'photo': '사진',
    'replay': '영상 재생',
    'NO_FACE': '얼굴 감지 안 됨',
    'ONE_PERSON_ONLY': '한 명만 화면에 들어오세요',
    'MOVE_CLOSER': '카메라에 조금 더 가까이 오세요',
    'KEEP_WHOLE_FACE_IN_VIEW': '얼굴 전체가 화면에 들어오게 해주세요',
    'HOLD_STILL_OR_ADD_LIGHT': '움직임을 멈추거나 조명을 밝게 해주세요',
    'KEEP_SAME_PERSON_LOOK_AT_THIS_CAMERA': '같은 사람이 이 카메라를 바라보세요',
    'FACE_READY': '얼굴 측정 준비 완료',
    'FACE_CLIPPED': '얼굴 일부가 화면 밖에 있음',
    'ENROLLING': '얼굴 등록 중',
    'VERIFYING': '본인 확인 중',
    'NOT_ENROLLED_PRESS_E': '미등록 사용자 · E를 눌러 등록',
    'ENROLLED_STEP_OUT_THEN_RETURN': '등록 완료 · 잠시 화면 밖으로 나갔다 돌아오세요',
    'VERIFYING_RETURN_TO_CAMERA': '카메라 앞으로 돌아와 본인 확인',
    'IDENTITY_NOT_MATCHED': '등록된 사용자와 일치하지 않음',
    'LOCAL_DEMO_LOGGED_IN': '로컬 실험 로그인 성공',
}


def ko(value: Any) -> str:
    if value.startswith('CHECKING_IDENTITY_'):
        return '본인 확인 중 ' + value.removeprefix('CHECKING_IDENTITY_')
    if value.startswith('WAITING_REMOTE_OR_BAD_PAIR:'):
        return '다른 카메라 연결 또는 영상 상태 확인 필요'
    return STRINGS.get(value, value)


@lru_cache(maxsize=32)
def font(pixels: int) -> Any:
    return ImageFont.truetype(str(FONT_PATH), pixels)


@lru_cache(maxsize=512)
def glyph(value: Any, color: Any, pixels: int) -> Any:
    f = font(pixels)
    box = f.getbbox(value)
    image = Image.new(
        'RGBA', (max(1, box[2] - box[0]), max(1, box[3] - box[1])), (0, 0, 0, 0)
    )
    # Raw channel values are intentionally BGR for direct OpenCV compositing.
    ImageDraw.Draw(image).text((-box[0], -box[1]), value, font=f, fill=(*color, 255))
    data = np.array(image)
    return data[:, :, :3], data[:, :, 3:4].astype(np.float32) / 255


def draw_text(
    view: Any, value: Any, xy: Any, color: Any = (225, 235, 240), size: Any = 0.47
) -> None:
    value = str(value)
    if value.isascii() or not FONT_PATH.exists():
        cv2.putText(
            view, value, xy, cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA
        )
        return
    rgb, alpha = glyph(value, tuple(color), max(11, round(size * 38)))
    x, y = int(xy[0]), int(xy[1]) - rgb.shape[0]
    h, w = view.shape[:2]
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(w, x + rgb.shape[1]), min(h, y + rgb.shape[0])
    if x0 >= x1 or y0 >= y1:
        return
    source = rgb[y0 - y : y1 - y, x0 - x : x1 - x]
    a = alpha[y0 - y : y1 - y, x0 - x : x1 - x]
    view[y0:y1, x0:x1] = (source * a + view[y0:y1, x0:x1] * (1 - a)).astype(np.uint8)
