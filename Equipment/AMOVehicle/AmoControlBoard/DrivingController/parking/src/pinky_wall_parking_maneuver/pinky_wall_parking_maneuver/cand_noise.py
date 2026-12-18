"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/cand_noise.py

칸 후보 실물 잡음 (시뮬·학습 환경 전용, 기본 꺼짐)

역할: 시뮬 칸 후보는 거의 정답이라 (lot_par 45 회: 앞뒤 ±1.5, 좌우 ±0.5 mm, 칸 중심
      0.365 m 앞에서 보임) 확정 판단의 차이가 드러나지 않는다. 실물 녹화 29 회에서 잰 모양
      (results/learn/noise_table_real_2026-12-10.md) 대로 후보를 흔든다.
      탐색 노드 (search_core, 파라미터 cand_noise_seed >= 0) 와 학습 빠른 환경 (tools/learn)
      이 같은 계산을 씀.
방법: 회차마다 (seed) 한 번 고름: 앞뒤 치우침 bias (±bias_max, 처음 본 장부터), 가짜 줄 끝,
      넓게 흩어지는 회차인지.
      장마다: 칸 중심이 로봇 앞 see_dist 보다 멀거나 see_near 보다 가까우면 (지나가는 칸)
      안 보임, drop_p 확률로 빠짐.
      같은 칸 (assoc 안) 을 본 장 수 k 로 흩어짐이 줄어든다 (실물 표 1 절: 처음 본 장 앞뒤 ±4.9 mm,
      8 장 뒤 ±2.7 mm, 처음 장 평균은 나중보다 2.7 mm 뒤): 앞뒤 = bias + first_shift x (1 - s)
      + N(along_first -> along_sd), 좌우 = N(across_first -> across_sd),
      s = k / settle (0 -> 1).
      길이·폭·각도·출처는 그대로. 12-10 고침: 옛 모양은 처음 본 장이 가장 정확해서 (치우침이
      다가갈수록 붙음) 학습 정책이 1 장 확정을 배웠다. 실물은 처음 장이 가장 흩어진다.
      넓게 흩어지는 회차 (wide_p 비율): 흔들림이 wide_mult 배 (실물에서 후보가 5~13 mm 로
      흩어져 룰이 확정 못 한 회차. 12-11 추가: 성공 회차로만 만든 모형에는 없던 것).
      가짜 줄 끝: 출발에서 그 거리를 지나면 줄 끝 문장 (실물 실패 6 회 중 3 회가 가짜 줄 끝).
실행: 라이브러리 (search_core, tools/learn, test_cand_noise)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향
from dataclasses import dataclass, replace  # 파라미터 묶음, 후보 복사

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 난수


@dataclass
class NoiseParams:
    see_dist: float = 0.33  # 이보다 멀면 안 보임 (실물 첫 후보 0.33 m 앞, 시뮬 0.365)
    see_near: float = 0.15  # 이보다 가까우면 안 보임 (실물 최대 25 장 뒤, 추정)
    bias_max: float = 0.008  # 회차 앞뒤 치우침 최대 (m, 실물 끝 오차 ±4.4 mm)
    first_shift: float = -0.0027  # 처음 본 장 앞뒤 평균 밀림 (m, settle 동안 0 으로)
    along_first: float = 0.0049  # 처음 본 장의 앞뒤 흔들림 (m)
    along_sd: float = 0.0027  # settle 장 뒤 앞뒤 흔들림 (m)
    across_first: float = 0.0022  # 처음 본 장의 좌우 흔들림 (m)
    across_sd: float = 0.0015  # settle 장 뒤 좌우 흔들림 (m)
    settle: int = 8  # 흩어짐이 다 줄기까지 그 칸을 본 장 수
    assoc: float = 0.12  # 같은 칸으로 세는 거리 (m, 칸 길이의 반)
    wide_p: float = 0.07  # 넓게 흩어지는 회차 비율 (실물 29 회 중 2 회 확정 못 함)
    wide_mult: float = 2.0  # 그 회차의 흔들림 배수 (흩어짐 5~13 mm, 보통 약 4, 추정)
    drop_p: float = 0.05  # 후보가 보일 거리에서 빠지는 확률 (실물 약 5 %)
    false_end_p: float = 0.1  # 가짜 줄 끝이 나는 회차 비율 (실물 29 회 중 3 회)
    false_end_min: float = 0.2  # 가짜 줄 끝 거리 범위 (출발에서, m)
    false_end_max: float = 0.8


class CandNoise:
    """Real-robot-like noise on slot candidates for one search run (seed)."""

    def __init__(self, seed, np_=None):
        self.np = np_ or NoiseParams()
        self.rng = np.random.default_rng(seed)
        n = self.np
        self.bias = float(self.rng.uniform(-n.bias_max, n.bias_max))
        fake = self.rng.random() < n.false_end_p
        self.mult = n.wide_mult if self.rng.random() < n.wide_p else 1.0
        self.end_at = (
            float(self.rng.uniform(n.false_end_min, n.false_end_max)) if fake else None
        )
        self.seen = []  # 칸마다 [x, y, 본 장 수] (잡음 전 자리)

    def ahead(self, c, robot):
        """Return how far the candidate center is ahead of the robot (m)."""
        return (c.cx - robot[0]) * math.cos(robot[2]) + (c.cy - robot[1]) * math.sin(
            robot[2]
        )

    def settled(self, c):
        """Count this sighting of c's slot; return how settled it is (0 first .. 1)."""
        for s in self.seen:
            if math.hypot(s[0] - c.cx, s[1] - c.cy) < self.np.assoc:
                s[2] += 1
                return min(s[2] / self.np.settle, 1.0)
        self.seen.append([c.cx, c.cy, 0])
        return 0.0

    def one(self, c, robot):
        """Return the noisy candidate c seen from robot pose, or None when not seen."""
        n = self.np
        d = self.ahead(c, robot)
        if d > n.see_dist or d < n.see_near or self.rng.random() < n.drop_p:
            return None
        s = self.settled(c)
        sd_a = self.mult * (n.along_first + (n.along_sd - n.along_first) * s)
        sd_c = self.mult * (n.across_first + (n.across_sd - n.across_first) * s)
        da = self.bias + n.first_shift * (1.0 - s) + self.rng.normal(0.0, sd_a)
        dc = self.rng.normal(0.0, sd_c)
        ca, sa = math.cos(c.yaw), math.sin(c.yaw)
        return replace(c, cx=c.cx + da * ca - dc * sa, cy=c.cy + da * sa + dc * ca)

    def apply(self, cands, robot):
        """Return the candidates (order kept) after noise, without unseen / dropped."""
        return [c for c in (self.one(c, robot) for c in cands) if c is not None]

    def false_end(self, robot):
        """Return a row-end text once past the fake row-end distance, else None."""
        if self.end_at is None or math.hypot(robot[0], robot[1]) < self.end_at:
            return None
        return (
            f'row end: (cand noise) fake row end at {self.end_at:.3f} m from the start'
        )
