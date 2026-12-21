"""Render local enrollment/identity status and write private local telemetry."""

import os
import time
from typing import Any

import cv2
import numpy as np

from settings import ROOT, write_json
from ui_ko import draw_text, ko


def render_identity(
    frame: Any,
    face: Any,
    session_id: str | None,
    display_name: str,
    args: Any,
    current_state: Any,
    quality: Any,
    samples: Any,
    similarity: float,
    pending_departure: Any,
    template: Any,
    now: float | None,
    last_status: Any,
) -> Any:
    preview = frame.copy()
    if face is not None:
        x, y, w, h = np.rint(face[:4]).astype(int)
        color = (40, 210, 40) if session_id else (0, 200, 255)
        cv2.rectangle(preview, (x, y), (x + w, y + h), color, 2)
        for point in face[4:14].reshape(5, 2):
            cv2.circle(preview, tuple(np.rint(point).astype(int)), 2, color, -1)
    strip = np.zeros((190, preview.shape[1], 3), np.uint8)
    lines = [
        f'{display_name} ({args.user_id}) | {ko(current_state)}',
        f'{ko(quality)} | 등록 표본: {len(samples)}/{args.samples}',
        f'코사인 유사도: {similarity:.3f} | 실험 기준: {args.threshold:.3f}'
        if similarity is not None
        else '선명한 얼굴 한 명을 기다리는 중',
        'E 등록 | L 로그아웃 | Q 종료',
        '로컬 본인 확인 실험 | 라이브니스: 미검증',
        '1초 동안 화면 밖으로 나갔다 돌아오세요'
        if pending_departure
        else '이 카메라를 보세요 · 고개는 조금만 움직이세요',
    ]
    for i, line in enumerate(lines):
        draw_text(strip, line, (10, 26 * (i + 1)), (230, 240, 230), 0.48)
    cv2.imshow('본인 확인 - 로컬 데이터베이스 실험', np.vstack([preview, strip]))
    if now - last_status > 0.5:
        write_json(
            ROOT / '.state/identity_status.json',
            {
                'updated_at': time.time(),
                'user_id': args.user_id,
                'display_name': display_name,
                'state': current_state,
                'quality': quality,
                'enrollment_samples': len(samples),
                'enrolled': template is not None,
                'similarity': similarity,
                'threshold': args.threshold,
                'local_demo_logged_in': session_id is not None,
                'liveness_verified': False,
                'database': str(args.database),
                'raw_face_images_saved': False,
            },
        )
        last_status = now
    return last_status


def initialize_identity_window() -> None:
    """Open and position the enrollment preview without taking camera ownership."""
    cv2.namedWindow('본인 확인 - 로컬 데이터베이스 실험', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('본인 확인 - 로컬 데이터베이스 실험', 960, 720)
    if os.environ.get('LAB_WINDOW_X') and os.environ.get('LAB_WINDOW_Y'):
        cv2.moveWindow(
            '본인 확인 - 로컬 데이터베이스 실험',
            int(os.environ['LAB_WINDOW_X']),
            int(os.environ['LAB_WINDOW_Y']),
        )
