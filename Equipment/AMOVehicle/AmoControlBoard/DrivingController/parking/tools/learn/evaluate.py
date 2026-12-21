"""tools/learn/evaluate.py - 빠른 환경에서 룰과 학습 정책들을 같은 lot_par 15 조건으로 비교

판 배치 (config row.boards: 시뮬 주차장, 메인 PC 3칸 폼보드 = 칸 위치 밀림) 마다 따로 평가.

역할: 조건마다 eval_episodes 회 (같은 잡음 seed 를 모든 방법이 받음) 돌려 방법·학습 시드별로 성공률, 침범 mm,
      끝 앞뒤·옆 오차 mm, 걸린 시간 s (탐색 + 주차) 를 내고, 방법별로 학습 시드 평균 ± 편차를 표로.
      결정적 선택 (deterministic). 결과: <출력 폴더>/fast_eval.csv (회차마다 한 줄), fast_summary.txt.
실행: python3 tools/learn/evaluate.py <출력 폴더> [잡음 real|sim] [모델 zip ...]
      (모델을 안 주면 runs/learn/*.zip 전부, 룰은 항상 포함)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import csv  # 표
import glob  # 모델 찾기
import os  # 경로
import re  # 이름 읽기
import sys  # 인자

# --- 외부 라이브러리 + 이 폴더 (cases, par_env) ------------------------------------
import numpy as np  # 평균
from cases import lot_par_cases  # 15 조건
from par_env import HERE, ParEnv, load_cfg  # 빠른 환경
from stable_baselines3 import DQN, PPO  # 모델 읽기

COLS = (
    'board',
    'method',
    'train_seed',
    'case',
    'ep',
    'ok',
    'result',
    'intr_mm',
    'end_x_mm',
    'end_y_mm',
    'time',
)


def episodes(env, act, n, base, shift):
    """Yield (case, ep, info) for each lot_par case and episode, policy act(obs)."""
    for name, opts in lot_par_cases(shift):
        for ep in range(n):
            o, _ = env.reset(seed=base + ep, options=opts)  # 학습에 안 쓴 seed
            while True:
                o, _, done, _, info = env.step(act(o))
                if done:
                    yield name, ep, info
                    break


def policies(paths, cfg, noise):
    """Yield (method, train seed, env, act) for the rule and each model."""
    env = ParEnv(cfg, noise=noise)
    yield 'rule', 0, env, lambda o: env.rule()
    for p in paths:
        m = re.match(r'(\w+?)_c(\d)_\w+_s(\d+)\.zip', os.path.basename(p))
        method, n, seed = m.group(1), int(m.group(2)), int(m.group(3))
        model = (DQN if method == 'dqn' else PPO).load(p, device='cpu')
        e = ParEnv(cfg, noise=noise, n_cands=n)
        yield (
            f'{method}_c{n}',
            seed,
            e,
            lambda o, m=model: int(m.predict(o, deterministic=True)[0]),
        )


def main(out, noise='real', paths=()):
    cfg = load_cfg()
    paths = paths or sorted(glob.glob(os.path.join(HERE, '../../runs/learn/*.zip')))
    os.makedirs(out, exist_ok=True)
    rows = []
    lc = cfg['learn']
    for method, seed, env, act in policies(paths, cfg, noise):
        for board, shift in cfg['row']['boards'].items():  # 판 배치마다
            new = [
                dict(row(method, seed, case, ep, info), board=board)
                for case, ep, info in episodes(
                    env, act, lc['eval_episodes'], lc['seed_eval'], shift
                )
            ]
            rows += new
            ok = np.mean([r['ok'] for r in new]) * 100
            print(f'{board} {method} s{seed}: 성공 {ok:.1f} %', flush=True)
    with open(os.path.join(out, 'fast_eval.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, COLS)
        w.writeheader()
        w.writerows(rows)
    lines = []
    for board in cfg['row']['boards']:
        lines += [f'[판 배치 {board}]'] + summary(
            [r for r in rows if r['board'] == board]
        )
    print('\n'.join(lines))
    with open(os.path.join(out, 'fast_summary.txt'), 'w') as f:
        f.write('\n'.join(lines) + '\n')


def row(method, seed, case, ep, info):
    """Return the csv line of one episode (COLS keys)."""
    return {
        'method': method,
        'train_seed': seed,
        'case': case,
        'ep': ep,
        'ok': int(info['ok']),
        'result': info['result'],
        'intr_mm': info.get('intr_mm', 0.0),
        'end_x_mm': info.get('end_x_mm', ''),
        'end_y_mm': info.get('end_y_mm', ''),
        'time': round(info['time'], 1),
    }


def summary(rows):
    """Return text lines: per method, mean ± std over training seeds of each metric."""
    out = [f'{"방법":10s} 시드  성공 %          침범 mm       |끝 앞뒤| mm   시간 s']
    for method in dict.fromkeys(r['method'] for r in rows):
        per = {}
        for r in rows:
            if r['method'] == method:
                per.setdefault(r['train_seed'], []).append(r)
        m = {k: [] for k in ('ok', 'intr', 'ex', 't')}
        for rs in per.values():
            m['ok'].append(100 * np.mean([r['ok'] for r in rs]))
            m['intr'].append(np.mean([r['intr_mm'] for r in rs]))
            m['ex'].append(
                np.mean([abs(r['end_x_mm']) for r in rs if r['end_x_mm'] != ''])
            )
            m['t'].append(np.mean([r['time'] for r in rs]))
        f = {k: f'{np.mean(v):6.1f} ± {np.std(v):4.1f}' for k, v in m.items()}
        out.append(
            f'{method:10s} {len(per):3d}  {f["ok"]}  {f["intr"]}  {f["ex"]}  {f["t"]}'
        )
    return out


if __name__ == '__main__':
    a = sys.argv[1:]
    if not a:
        raise SystemExit(__doc__)
    main(a[0], a[1] if len(a) > 1 else 'real', tuple(a[2:]))
