"""tools/learn/bc.py - 모방학습 (룰 판단 따라 하기): 룰 기록 모으기와 정책 망 지도 학습

역할: 빠른 환경에서 룰 판단 (ParEnv.rule = 탐색 노드 확정 규칙) 으로 회차를 돌려 (관측, 행동) 을 모으고,
      PPO 정책 망 (sb3) 이 그 행동의 확률을 높이도록 학습한다 (-log p). 같은 망을 그대로 PPO 로 이어 학습하면
      "모방 -> PPO". 실제 MuJoCo 녹화 (판단 기록) 대신 빠른 환경 룰 기록을 씀 (같은 규칙, 회차 수가 많음).
실행: 라이브러리 (train.py)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
import torch  # 학습


def collect(env, episodes, seed, stride):
    """Return (obs, actions) arrays from rule-driven episodes."""
    obs, acts = [], []
    for i in range(episodes):
        o, _ = env.reset(seed=seed * stride + i)
        while True:
            a = env.rule()
            obs.append(o)
            acts.append(a)
            o, _, done, _, _ = env.step(a)
            if done:
                break
    return np.asarray(obs, np.float32), np.asarray(acts, np.int64)


def train_bc(model, obs, acts, epochs, batch, lr, seed):
    """Fit model.policy to the rule actions (maximize log-probability); return the last
    epoch's mean loss and accuracy.
    """
    pol, rng = model.policy, np.random.default_rng(seed)
    opt = torch.optim.Adam(pol.parameters(), lr=lr)
    o_t = torch.as_tensor(obs, device=pol.device)
    a_t = torch.as_tensor(acts, device=pol.device)
    loss_m = acc = 0.0
    for _ in range(epochs):
        idx, losses = rng.permutation(len(obs)), []
        for k in range(0, len(idx), batch):
            j = torch.as_tensor(idx[k : k + batch], device=pol.device)
            _, logp, _ = pol.evaluate_actions(o_t[j], a_t[j])
            loss = -logp.mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            losses.append(float(loss))
        loss_m = float(np.mean(losses))
    with torch.no_grad():
        pred = pol.get_distribution(o_t).distribution.probs.argmax(1)
        acc = float((pred == a_t).float().mean())
    return loss_m, acc
