"""tools/learn/export_policy.py - 학습 모델 (zip) -> 탐색 노드용 numpy 정책 (npz)

역할: stable-baselines3 모델에서 판단에 쓰는 층만 꺼내 (PPO·모방: 정책 망 + 행동 층, tanh / DQN: Q 망, relu)
      패키지 policy_np.NpPolicy 가 읽는 npz 로 저장한다. 관측 설정 (후보 수, 기억 묶는 거리, 놓친 장 한도,
      탐색 한도) 도 학습 환경 config 값으로 같이 넣어 노드가 학습 때와 같은 입력을 만든다.
      저장 뒤 무작위 관측 몇 개로 torch 와 numpy 의 행동이 같은지 확인한다.
실행: python3 tools/learn/export_policy.py runs/learn/ppo_c3_real_s0.zip [...]
      -> 같은 이름 .npz (launch: decider:=policy policy_file:=<절대 경로 npz>)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 경로
import re  # 후보 수 읽기
import sys  # 인자

# --- 외부 라이브러리 + 이 폴더 (par_env) -------------------------------------------
import numpy as np  # 저장
import torch  # 층 꺼내기
from par_env import load_cfg  # 학습 환경 값
from pinky_wall_parking_maneuver.policy_np import NpPolicy  # 확인용
from stable_baselines3 import DQN, PPO  # 모델 읽기

CHECK_N = 200  # torch 와 비교할 무작위 관측 수


def layers(model):
    """Return ([Linear ...], activation name) of the decision network."""
    if isinstance(model, DQN):
        seq, act = model.policy.q_net.q_net, 'relu'
    else:
        seq = [*model.policy.mlp_extractor.policy_net, model.policy.action_net]
        act = 'tanh'
    return [m for m in seq if isinstance(m, torch.nn.Linear)], act


def export(zip_path, cfg):
    name = os.path.basename(zip_path)
    model = (DQN if name.startswith('dqn') else PPO).load(zip_path, device='cpu')
    lin, act = layers(model)
    arrays = {}
    for i, m in enumerate(lin):
        arrays[f'w{i}'] = m.weight.detach().numpy().astype(np.float64)
        arrays[f'b{i}'] = m.bias.detach().numpy().astype(np.float64)
    out = zip_path[: -len('.zip')] + '.npz'
    np.savez(
        out,
        act=act,
        n_cands=int(re.search(r'_c(\d+)_', name).group(1)),
        assoc=cfg['rule']['assoc'],
        max_missed=cfg['track']['max_missed'],
        max_dist=cfg['drive']['max_dist'],
        min_hits=cfg['rule']['min_hits'],
        **arrays,
    )
    pol, rng = NpPolicy(out), np.random.default_rng(0)
    obs = rng.normal(size=(CHECK_N, lin[0].in_features)).astype(np.float32)
    same = sum(int(model.predict(o, deterministic=True)[0]) == pol(o) for o in obs)
    print(
        f'{out}: 층 {len(lin)}, {act}, torch 와 같은 행동 {same}/{CHECK_N}', flush=True
    )
    return same == CHECK_N


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    cfg = load_cfg()
    results = [export(p, cfg) for p in sys.argv[1:]]  # 모두 내보낸 뒤 판정
    ok = all(results)
    raise SystemExit(0 if ok else 1)
