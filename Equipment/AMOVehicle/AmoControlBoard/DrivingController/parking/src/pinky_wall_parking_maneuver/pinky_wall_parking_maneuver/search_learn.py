"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_learn.py

탐색 중 학습 쪽 기능: 칸 후보 실물 잡음, 학습 정책의 상위 판단 (둘 다 기본 꺼짐)

역할: SearchCore 섞기 (mixin). 파라미터
      - cand_noise_seed >= 0: 칸 후보에 실물 잡음 (cand_noise, 시뮬·학습 비교 전용)
      - decider = 'policy' + policy_file (npz, tools/learn/export_policy.py): 영상 장마다
        확정 / 계속 / 줄 끝을 룰 대신 학습 정책이 고름. 기본 'rule' 이면 지금 룰
        (search_confirm.check) 그대로.
방법: 장마다 쓸 수 있는 후보 (slot_side 쪽, 출처 need) 를 칸마다 기억 (cand_tracks, 학습 환경과 같은 코드)
      -> 관측 (cand_tracks.observe, 줄 끝 신호 = 이 장의 룰 줄 끝) -> 정책 행동.
      확정 = 그 칸 기억 (최근 confirm_k 개) 을 hits 로 -> goal 이 그 평균 (룰과 같은 방식).
      그 칸을 본 장이 min_hits (정책 파일 값) 보다 적거나 이 장에 안 보이면 (룰과 같음)
      확정을 받지 않고 계속 탐색.
      줄 끝 선언 = end (row_done). 계속 = 룰 줄 끝 신호가 있어도 탐색 계속 (max_dist 는 노드가 막음).
실행: 라이브러리 (search_core)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.cand_noise import CandNoise  # 칸 후보 실물 잡음
from pinky_wall_parking_maneuver.cand_tracks import (
    Tracks,  # 칸 기억
    chosen,  # 확정할 칸 (최소 장 수 한도)
    observe,  # 관측
)
from pinky_wall_parking_maneuver.policy_np import NpPolicy  # numpy 정책


class SearchLearn:
    """Learning-side options of one search run (mixin for SearchCore)."""

    def learn_init(self, p):
        seed = int(p.get('cand_noise_seed', -1))
        self.noise = CandNoise(seed) if seed >= 0 else None
        self.policy = None
        if p.get('decider', 'rule') == 'policy':
            self.policy = NpPolicy(p['policy_file'])
            self.tracks = Tracks(p['confirm_k'], self.policy.meta['assoc'])

    def decide(self, done, cands, odom):
        """Return True when the slot is confirmed: the rule result done, or the
        policy decision on this frame's candidates (also sets end on END).
        """
        if self.policy is None:
            return done
        m, n = self.policy.meta, self.policy.meta['n_cands']
        usable = [
            c
            for c in cands
            if c.side == self.p['slot_side'] and c.src['check'] == self.p['need']
        ]
        self.tracks.update(usable)
        self.tracks.prune(m['max_missed'])
        x = float(odom[0])
        obs = observe(self.tracks, n, x, m['max_dist'] - x, self.end is not None, 0)
        a = self.policy(obs)
        if a == n + 1:
            self.end = self.end or f'row end: policy at x {x:.3f} m'
            self.row_done = True
            return False
        self.end, self.row_done = (
            None,
            False,
        )  # 계속 / 확정: 룰 줄 끝 신호는 정책이 판단
        t = chosen(self.tracks, a, m['min_hits']) if a <= n else None
        if t is not None:  # 최소 장 수를 보고 지금 보이는 칸만
            self.hits = list(t.hits)
            self.log.append(f'policy confirm {a}: {len(self.hits)} hits')
            return True
        return False
