"""Korean stereo demo rendering and selection adapter."""

from functools import lru_cache
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from demo_decision import SENSITIVITY_PROFILES
from ui_ko import draw_text, ko


def text(
    view: Any, value: Any, xy: Any, color: Any = (225, 235, 240), size: Any = 0.47
) -> Any:
    draw_text(view, value, xy, color, size)


@lru_cache(maxsize=1)
def status_fonts() -> Any:
    path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    return (
        ImageFont.truetype(path, 19),
        ImageFont.truetype(path, 23),
        ImageFont.truetype(path, 16),
        ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 68),
    )


def clear_status_banner(
    display_name: str,
    user_id: str,
    identity_scores: Any,
    identity_quality: Any,
    threshold: float,
    status: Any,
    evidence: Any,
    valid_count: Any,
    label: Any,
    pair_gap: Any,
    uncertainty: Any,
    logging_enabled: Any,
    decision: Any,
) -> Any:
    panel = Image.new('RGB', (1280, 265), (0, 0, 0))
    draw = ImageDraw.Draw(panel)
    font_path = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font_path.exists():
        font, title_font, small_font, large_font = status_fonts()
        scores = ' / '.join(
            f'{side} {identity_scores[side]:.2f}'
            if identity_scores[side] is not None
            else f'{side} 감지 안 됨'
            for side in ('A', 'B')
        )
        profile = decision.get('sensitivity_profile', 'standard')
        panels = [
            (10, '본인 확인: ' + display_name, decision['identity_verdict'], scores),
            (
                650,
                '라이브니스 검사 (실험 / 높은 감도)'
                if profile == 'responsive'
                else '라이브니스 검사 (실험 / 기본 감도)',
                decision['liveness_verdict'],
                decision['liveness_reason'],
            ),
        ]
        for x, title, verdict, reason in panels:
            passed = verdict == 'PASS'
            color = (60, 235, 110) if passed else (255, 75, 75)
            draw.rounded_rectangle(
                (x, 5, x + 620, 137),
                radius=12,
                fill=(7, 30, 15) if passed else (40, 8, 10),
                outline=color,
                width=3,
            )
            draw.text((x + 15, 10), title, font=title_font, fill=(235, 240, 245))
            box = draw.textbbox((0, 0), verdict, font=large_font)
            draw.text(
                (x + (620 - (box[2] - box[0])) / 2, 31),
                verdict,
                font=large_font,
                fill=color,
            )
            draw.text((x + 15, 110), reason, font=small_font, fill=(220, 225, 230))
        meanings = {
            'FLAT_SURFACE_SUSPECT': (
                '평면 사진/화면 의심 (실험 기하 판정)',
                (255, 100, 90),
            ),
            'NONPLANAR_SURFACE_EVIDENCE': (
                '입체 표면 감지 · 생체 증명과는 별개',
                (100, 190, 255),
            ),
            'COLLECTING_STABLE_EVIDENCE': (
                '안정적인 입체 정보 수집 중',
                (240, 200, 100),
            ),
            'UNCERTAIN_GEOMETRY': ('입체 정보가 불확실함', (230, 210, 130)),
        }
        message, color = meanings.get(
            evidence, ('신뢰할 수 있는 측정값 부족', (180, 180, 180))
        )
        draw.text(
            (10, 142),
            '종합 결과: ' + decision['combined_verdict'] + ' | 기하 판정: ' + message,
            font=font,
            fill=color,
        )
        yaw = decision['yaw_delta_deg']
        draw.text(
            (10, 170),
            decision['challenge_prompt']
            + (f' | 회전 변화 {yaw:+.1f}°' if yaw is not None else ''),
            font=title_font,
            fill=(255, 220, 110),
        )
        draw.text(
            (10, 203),
            f'{ko(status)} | 유효점 {valid_count}/478 | {ko(label)} | R 실제얼굴 P 사진 V 영상 U 미지정 C 재검사 F 전체화면 Q 종료',
            font=small_font,
            fill=(220, 230, 235),
        )
        draw.text(
            (10, 225),
            'PASS는 실험 조건 충족을 뜻하며, 독립적인 위조 방지 검증이 완료된 운영 인증이 아닙니다.',
            font=small_font,
            fill=(255, 190, 90),
        )
        timing = (
            f'프레임 차이 {pair_gap:.1f} ms | 시계 오차 추정 ±{uncertainty:.1f} ms'
            if pair_gap is not None
            else '양쪽 영상 연결 대기'
        )
        params = decision.get(
            'sensitivity_parameters', SENSITIVITY_PROFILES['standard']
        )
        sensitivity = f' | 회전 {params["turn_degrees"]:g}° / 동작 {params["movement_frames"]}프레임'
        draw.text(
            (10, 246),
            'Δh 실험 추정 | '
            + timing
            + sensitivity
            + (' | 기록 중' if logging_enabled else ' | 기록 중지'),
            font=small_font,
            fill=(190, 200, 205),
        )
    else:
        fallback = np.zeros((265, 1280, 3), np.uint8)
        for x, title, key in [
            (10, 'IDENTITY', 'identity_verdict'),
            (650, 'LIVENESS EXPERIMENT', 'liveness_verdict'),
        ]:
            verdict = decision[key]
            color = (80, 235, 80) if verdict == 'PASS' else (70, 70, 255)
            cv2.rectangle(fallback, (x, 5), (x + 620, 155), color, 3)
            text(fallback, title, (x + 15, 33), size=0.8)
            cv2.putText(
                fallback,
                verdict,
                (x + 25, 125),
                cv2.FONT_HERSHEY_SIMPLEX,
                2.8,
                color,
                5,
            )
        text(
            fallback,
            'Experimental PASS/REJECT only; not validated for production authentication',
            (10, 190),
            (80, 180, 255),
        )
        text(
            fallback,
            f'{status} | {evidence} | valid points {valid_count}/478',
            (10, 220),
        )
        return fallback
    return cv2.cvtColor(np.array(panel), cv2.COLOR_RGB2BGR)
