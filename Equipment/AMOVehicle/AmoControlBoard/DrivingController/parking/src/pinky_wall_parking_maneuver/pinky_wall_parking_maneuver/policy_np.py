"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/policy_np.py

학습 정책 (탐색 상위 판단) 을 numpy 로 계산

역할: 빠른 환경에서 학습한 정책 망 (완전 연결 층 + tanh / relu) 을 tools/learn/export_policy.py 가 npz 로 내보낸
      것을 읽어, 관측 하나에 가장 점수가 큰 행동을 낸다. 로봇·노드에 torch 가 필요 없다.
      npz 안: w0, b0, w1, b1, ... (층 순서), act ('tanh' | 'relu'), 그리고 관측 설정 (학습 환경 값:
      n_cands, assoc, max_missed, max_dist, min_hits) 을 같이 담아 노드가 학습 때와 같은 입력을 만든다.
실행: 라이브러리 (search_learn, test_search_learn)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 행렬 곱

ACTS = {'tanh': np.tanh, 'relu': lambda z: np.maximum(z, 0.0)}  # 숨은 층 활성


class NpPolicy:
    """Deterministic MLP policy loaded from an exported npz file."""

    def __init__(self, path):
        with np.load(path) as f:
            n = sum(k.startswith('w') for k in f.files)
            self.layers = [(f[f'w{i}'], f[f'b{i}']) for i in range(n)]
            self.act = ACTS[str(f['act'])]
            self.meta = {
                k: f[k].item()
                for k in ('n_cands', 'assoc', 'max_missed', 'max_dist', 'min_hits')
            }

    def scores(self, obs):
        """Return the score of each action for one observation: logits or Q values."""
        z = np.asarray(obs, np.float64)
        for i, (w, b) in enumerate(self.layers):
            z = w @ z + b
            if i < len(self.layers) - 1:
                z = self.act(z)
        return z

    def __call__(self, obs):
        """Return the best action (int)."""
        return int(np.argmax(self.scores(obs)))
