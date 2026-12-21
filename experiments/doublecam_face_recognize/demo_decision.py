"""Explicitly experimental identity + stereo/turn-challenge decisions."""

import math
import secrets
import statistics
from typing import Any

SENSITIVITY_PROFILES = {
    'standard': {
        'geometry_frames': 5,
        'baseline_frames': 5,
        'turn_degrees': 10.0,
        'movement_frames': 3,
    },
    'responsive': {
        'geometry_frames': 3,
        'baseline_frames': 3,
        'turn_degrees': 7.0,
        'movement_frames': 2,
    },
}


class DemoDecision:
    def __init__(
        self,
        threshold: float = 0.5,
        first_direction: int | None = None,
        sensitivity: str = 'standard',
        turn_mode: str = 'bilateral',
    ) -> None:
        self.threshold = threshold
        if sensitivity not in SENSITIVITY_PROFILES:
            raise ValueError('Unknown sensitivity profile')
        self.sensitivity = sensitivity
        self.parameters = SENSITIVITY_PROFILES[sensitivity].copy()
        if turn_mode not in ('either', 'bilateral'):
            raise ValueError('Unknown turn mode')
        self.turn_mode = turn_mode
        self.first_direction = first_direction or secrets.choice([-1, 1])
        self.identity_streak = 0
        self.reset()

    def reset(self) -> None:
        self.stage = 0
        self.baseline = []
        self.baseline_yaw = None
        self.movement_streak = 0
        self.invalid_since = None
        self.passed_at = None

    def update(
        self, scores: Any, evidence: Any, surface: Any, now: float
    ) -> dict[str, Any]:
        """Return experimental verdicts from current scores and shape; now is monotonic seconds."""
        identity_ok = all(
            scores.get(side) is not None and scores[side] >= self.threshold
            for side in ('A', 'B')
        )
        self.identity_streak = self.identity_streak + 1 if identity_ok else 0
        identity_pass = self.identity_streak >= 5
        live_pass = False
        delta = None
        reason = '안정적인 입체 정보가 필요합니다'
        prompt = '두 카메라의 중간을 보고 정면을 유지하세요'
        if evidence == 'FLAT_SURFACE_SUSPECT':
            self.reset()
            reason = '평면 사진/화면 의심'
            prompt = '평면 매체는 실험 라이브니스 검사에서 REJECT됩니다'
        elif (
            evidence != 'NONPLANAR_SURFACE_EVIDENCE'
            or not surface
            or surface.get('normal_outward') is None
            or (surface.get('normal_uncertainty_ratio') or 0) > 0.5
        ):
            self.movement_streak = 0
            self.invalid_since = self.invalid_since or now
            if now - self.invalid_since > 2:
                self.reset()
        else:
            self.invalid_since = None
            n = surface['normal_outward']
            yaw = math.degrees(math.atan2(n[0], -n[2]))
            if self.passed_at is not None and now - self.passed_at > 15:
                self.reset()
            if self.stage == 0:
                self.baseline.append(yaw)
                self.baseline = self.baseline[-self.parameters['baseline_frames'] :]
                if len(self.baseline) == self.parameters['baseline_frames']:
                    self.baseline_yaw = statistics.median(self.baseline)
                    self.stage = 1
            if self.baseline_yaw is not None:
                delta = (yaw - self.baseline_yaw + 180) % 360 - 180
            if self.stage in (1, 3):
                direction = (
                    self.first_direction if self.stage == 1 else -self.first_direction
                )
                angle = self.parameters['turn_degrees']
                if self.turn_mode == 'either':
                    prompt = f'왼쪽 또는 오른쪽 중 한쪽으로 {angle:g}–{angle + 5:g}° 돌린 뒤 멈추세요'
                    satisfied = delta is not None and abs(delta) >= angle
                else:
                    prompt = (
                        '본인 기준 '
                        + ('왼쪽' if direction > 0 else '오른쪽')
                        + f'으로 {angle:g}–{angle + 5:g}° 천천히 돌린 뒤 멈추세요'
                    )
                    satisfied = delta is not None and direction * delta >= angle
            elif self.stage in (2, 4):
                prompt = '처음 정면 방향으로 돌아와 잠시 멈추세요'
                satisfied = delta is not None and abs(delta) <= 5
            else:
                satisfied = False
            if self.stage in (1, 2, 3, 4):
                self.movement_streak = self.movement_streak + 1 if satisfied else 0
                if self.movement_streak >= self.parameters['movement_frames']:
                    self.stage = 5 if self.turn_mode == 'either' else self.stage + 1
                    self.movement_streak = 0
                    if self.stage == 5:
                        self.passed_at = now
            if self.stage == 5:
                live_pass = True
                reason = (
                    '입체 정보와 한쪽 고개 돌리기 조건 충족'
                    if self.turn_mode == 'either'
                    else '입체 정보와 좌우 고개 돌리기 조건 충족'
                )
                prompt = '실험 라이브니스 PASS · 얼굴을 화면 안에 유지하세요'
            else:
                reason = '고개 돌리기 미완료'
        return {
            'identity_verdict': 'PASS' if identity_pass else 'REJECT',
            'liveness_verdict': 'PASS' if live_pass else 'REJECT',
            'combined_verdict': 'PASS' if identity_pass and live_pass else 'REJECT',
            'liveness_reason': reason,
            'challenge_prompt': prompt,
            'challenge_stage': self.stage,
            'yaw_delta_deg': delta,
            'identity_streak': self.identity_streak,
            'experimental_only': True,
            'sensitivity_profile': self.sensitivity,
            'sensitivity_parameters': self.parameters.copy(),
        }
