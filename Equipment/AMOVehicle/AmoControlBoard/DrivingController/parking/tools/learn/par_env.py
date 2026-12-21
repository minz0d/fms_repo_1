"""tools/learn/par_env.py - 평행 주차 상위 판단 빠른 환경 (gymnasium, ROS 없음)

역할: 주차장 평행 줄 (칸 A·B·C) 탐색 한 번을 영상 장 단위로 흉내 낸다. 로봇은 차선을 따라 cruise_v 로 곧게 가고
      (선 따라가기는 룰베이스가 이미 함), 빈 칸 후보는 정답 + 잡음 (탐색 노드와 같은 cand_noise), 찬 칸은 후보 없음
      (라이다). 정책이 장마다 고름: 0 = 탐색 계속, 1..n = 그 후보 칸 확정 (멈추고 주차), n+1 = 줄 끝 선언 (U 턴·출구).
      확정하면 그 칸 기억의 평균 (노드 goal 과 같음) 으로 주차 결과 (outcome) 를 내고 끝. 주차 계획 실패면 계속 탐색.
입력 (관측, 모두 출발 기준 m): 후보 n_cands 개마다 [있음, 앞 거리, 옆, 이번 장에 봄, 기억 수 / k, 퍼짐, 연속 장 / k],
      + [간 거리, 남은 거리, 줄 끝 신호, 실패 수]. 순서 = 가까운 칸 먼저 (패키지 cand_tracks, 노드와 같음).
장면: options 로 parked (찬 칸 번호 0 A 1 B 2 C), gear (1 전진 / -1 후진), noise (sim / real)
      를 고정, 없으면 무작위.
보상: config reward (성공, 실패, 침범 mm, 시간 s, 없는 후보 확정). 정답 = 진행 방향 첫 빈 칸
      (lot_par pick 1), 다 차면 END.
실행: 라이브러리 (rule_check.py, train_*.py). 값: config/par_env.yaml
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 경로
import sys  # 패키지 경로
from dataclasses import replace  # 잡음 값 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import gymnasium as gym  # 환경 틀
import numpy as np  # 관측
import yaml  # 설정

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [
    HERE,
    os.path.join(HERE, '../../src/pinky_wall_parking_maneuver'),
]  # 빌드 없이 패키지
from cand_outcome import outcome  # noqa: E402  주차 결과
from pinky_wall_parking_maneuver.cand_noise import CandNoise, NoiseParams  # noqa: E402
from pinky_wall_parking_maneuver.cand_tracks import (  # noqa: E402
    CONTINUE,
    END,
    EXTRA,
    PER_CAND,
    Tracks,
    chosen,
    observe,
    rule_action,
)
from pinky_wall_parking_maneuver.fusion_params import FusedSlot  # noqa: E402


def load_cfg(path=None):
    with open(path or os.path.join(HERE, 'config/par_env.yaml')) as f:
        return yaml.safe_load(f)


class ParEnv(gym.Env):
    """One parallel-row search: pick when to confirm which slot, or end the row."""

    def __init__(self, cfg=None, noise='real', n_cands=None):
        self.cfg = cfg or load_cfg()
        self.noise_kind = noise
        self.n = n_cands or self.cfg['obs']['n_cands']
        self.action_space = gym.spaces.Discrete(self.n + 2)
        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf, (self.n * PER_CAND + EXTRA,), np.float32
        )

    # --- 장면 ---------------------------------------------------------------------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        o, r, c = options or {}, self.np_random, self.cfg
        k = int(r.integers(0, 8))  # 찬 칸 무작위 (비트 = A B C)
        self.parked = set(o.get('parked', [i for i in range(3) if k >> i & 1]))
        self.gear = o.get('gear', int(r.choice([1, -1])))
        kind = o.get('noise', self.noise_kind)
        npar = replace(NoiseParams(), **(c['noise'][kind] or {}))
        self.cn = CandNoise(int(r.integers(0, 2**31)), npar)
        self.lat = c['row']['slot_lat'] + float(r.normal(0.0, c['row']['start_lat_sd']))
        sh = o['shift'] if 'shift' in o else r.uniform(*c['row']['shift_range'])
        self.shift = float(sh)  # 이 회차의 칸 위치 밀림 (판 배치 차이)
        self.slots = [s + self.shift for s in c['row']['slots_ahead']]
        self.end_at = float(r.uniform(*c['drive']['row_end_at'])) + self.shift
        self.x, self.t, self.fails = 0.0, 0.0, 0
        self.tracks = Tracks(c['rule']['confirm_k'], c['rule']['assoc'])
        self.row_end = None
        self.step_frame()
        return self.obs(), {}

    def free(self):
        return [i for i in range(3) if i not in self.parked]

    def step_frame(self):
        """Move one frame and update candidates and the row-end signal."""
        c = self.cfg
        L, W = c['row']['slot_size']
        robot = (self.x, 0.0, 0.0)
        truth = [
            FusedSlot(
                self.slots[i],
                self.lat,
                0.0,
                L,
                W,
                1,
                {'check': 'cam+lidar'},
            )
            for i in self.free()
        ]
        self.tracks.update(self.cn.apply(truth, robot))
        self.tracks.prune(c['track']['max_missed'])
        self.row_end = self.x >= self.end_at or self.cn.false_end(robot) is not None

    # --- 관측 ---------------------------------------------------------------------
    def obs(self):
        left = self.cfg['drive']['max_dist'] - self.x
        return observe(self.tracks, self.n, self.x, left, self.row_end, self.fails)

    def rule(self):
        """Return the rule decision as an action of this env."""
        r = self.cfg['rule']
        a = rule_action(self.tracks, self.row_end, r['confirm_tol'], r['confirm_k'])
        return self.n + 1 if a == END else a if a <= self.n else CONTINUE

    # --- 한 장 --------------------------------------------------------------------
    def step(self, action):
        c, rw = self.cfg, self.cfg['reward']
        info = {'x': self.x, 't': self.t}
        if action == self.n + 1:  # 줄 끝 선언
            ok = not self.free()
            return self.finish(
                ok, 0.0, c['park']['time_exit'], dict(info, result='END')
            )
        if 1 <= action <= self.n:
            t = chosen(self.tracks, action, c['rule']['min_hits'])
            if t is None:  # 없는 후보 / 아직 min_hits 장을 못 봄: 계속 탐색
                return self.advance(rw['bad_action'], info)
            mx, my = t.mean()
            want = self.free()[0] if self.free() else None
            slot = min(range(3), key=lambda i: abs(self.slots[i] - mx))
            near = [
                -1 if j in (-1, 3) else int(j in self.parked)
                for j in (slot - 1, slot + 1)
            ]
            ea, ec = mx - self.slots[slot], my - self.lat
            res = outcome(ea, ec, self.gear, c, near)
            if res['plan_fail']:
                self.fails += 1
                return self.advance(0.0, dict(info, plan_fail=True))
            ok = slot == want and res['intr_mm'] == 0.0 and not res['hit']
            park = c['park']['time_fwd' if self.gear > 0 else 'time_rev']
            info.update(result='PARKED', slot=slot, want=want, **res)
            return self.finish(ok, res['intr_mm'], park, info)
        return self.advance(0.0, info)

    def advance(self, r, info):
        d = self.cfg['drive']
        self.x += d['cruise_v'] * d['frame_dt']
        self.t += d['frame_dt']
        if self.x > d['max_dist'] + self.shift:
            return self.finish(False, 0.0, 0.0, dict(info, result='MAX_DIST'))
        self.step_frame()
        return self.obs(), r, False, False, info

    def finish(self, ok, intr_mm, extra_t, info):
        rw = self.cfg['reward']
        total = self.t + extra_t
        r = (
            (rw['success'] if ok else rw['fail'])
            + rw['intr_per_mm'] * intr_mm
            + rw['time_per_s'] * total
        )
        info.update(ok=ok, time=total, search_t=self.t, intr_mm=intr_mm)
        return self.obs(), r, True, False, info
