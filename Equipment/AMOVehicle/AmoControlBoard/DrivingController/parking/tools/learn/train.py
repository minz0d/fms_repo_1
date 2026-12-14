"""tools/learn/train.py - 평행 주차 상위 판단 학습 한 번 (방법 x 시드 x 입력 후보 수)

역할: 같은 빠른 환경 (실물 잡음, 무작위 배치·기어) 에서 방법 하나를 학습해 저장:
      bc     = 모방 (룰 판단 기록, 지도 학습만)
      ppo    = PPO 처음부터
      bc_ppo = 모방으로 시작한 망을 PPO 로 이어 학습
      dqn    = DQN 처음부터
      값은 config learn (스텝, 망, 하이퍼파라미터). 진행은 sb3 출력 (몇 스텝마다 평균 보상).
이어 하기: save_every 스텝마다 runs/learn/ckpt 에 중간 저장. 같은 명령을 다시 실행하면 끝난 모델은 건너뛰고,
      중간 저장이 있으면 그 스텝부터 남은 만큼만 학습한다 (난수 상태는 이어지지 않아 한 번에 돌린 것과
      숫자가 조금 다를 수 있음). 처음부터 다시 하려면 그 모델의 zip 과 ckpt 파일을 지운다.
실행: python3 tools/learn/train.py <방법> <시드> [후보 수 3|1] [잡음 real|sim]
      -> runs/learn/<방법>_c<후보 수>_<잡음>_s<시드>.zip (저장소 폴더 기준)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # 중간 저장 찾기
import os  # 경로
import re  # 스텝 수 읽기
import sys  # 인자
import time  # 시간

# --- 외부 라이브러리 + 이 폴더 (bc, par_env) ----------------------------------------
from bc import collect, train_bc  # 모방
from par_env import HERE, ParEnv, load_cfg  # 빠른 환경
from stable_baselines3 import DQN, PPO  # 강화학습
from stable_baselines3.common.callbacks import CheckpointCallback  # 중간 저장
from stable_baselines3.common.monitor import Monitor  # 회차 보상 기록

OUT = os.path.join(HERE, '../../runs/learn')
CKPT = os.path.join(OUT, 'ckpt')  # 중간 저장 폴더


def build(method, env, cfg, seed):
    lc = cfg['learn']
    if method == 'dqn':
        kw = dict(policy_kwargs={'net_arch': lc['net']}, **lc['dqn'])
        return DQN('MlpPolicy', env, seed=seed, verbose=1, **kw)
    net = {'net_arch': {'pi': lc['net'], 'vf': lc['net']}}
    return PPO('MlpPolicy', env, seed=seed, verbose=1, policy_kwargs=net, **lc['ppo'])


def latest(name):
    """Return (path, steps) of the newest checkpoint of this model, or (None, 0)."""
    found = [
        (int(re.search(r'_(\d+)_steps\.zip$', p).group(1)), p)
        for p in glob.glob(os.path.join(CKPT, f'{name}_*_steps.zip'))
    ]
    steps, path = max(found, default=(0, None))
    return path, steps


def resume(method, env, path, steps):
    """Load the checkpoint (DQN: with its replay buffer) to continue training."""
    model = (DQN if method == 'dqn' else PPO).load(path, env=env)
    buf = os.path.join(CKPT, os.path.basename(path)[: -len(f'{steps}_steps.zip')])
    buf += f'replay_buffer_{steps}_steps.pkl'
    if method == 'dqn' and os.path.exists(buf):
        model.load_replay_buffer(buf)
    return model


def imitate(model, cfg, noise, n_cands, seed):
    b = cfg['learn']['bc']
    obs, acts = collect(
        ParEnv(cfg, noise=noise, n_cands=n_cands),
        b['episodes'],
        seed,
        cfg['learn']['seed_stride'],
    )
    loss, acc = train_bc(model, obs, acts, b['epochs'], b['batch'], b['lr'], seed)
    print(
        f'모방: {len(obs)} 장, 손실 {loss:.4f}, 룰과 같은 선택 {acc * 100:.1f} %',
        flush=True,
    )


def main(method, seed, n_cands=3, noise='real'):
    cfg, t0 = load_cfg(), time.time()
    lc, name = cfg['learn'], f'{method}_c{n_cands}_{noise}_s{seed}'
    path = os.path.join(OUT, name)
    if os.path.exists(path + '.zip'):
        print(f'이미 끝남, 건너뜀: {path}.zip', flush=True)
        return
    env = Monitor(ParEnv(cfg, noise=noise, n_cands=n_cands))
    ckpt, done = latest(name)
    if ckpt:
        print(f'이어 학습: {ckpt} ({done} / {lc["steps"]} 스텝)', flush=True)
        model = resume(method, env, ckpt, done)
    else:
        model = build(method, env, cfg, seed)
        if method in ('bc', 'bc_ppo'):
            imitate(model, cfg, noise, n_cands, seed)
    if method != 'bc' and done < lc['steps']:
        save = CheckpointCallback(
            lc['save_every'], CKPT, name, save_replay_buffer=method == 'dqn'
        )
        model.learn(
            lc['steps'] - done,
            callback=save,
            log_interval=10,
            reset_num_timesteps=not ckpt,
        )
    os.makedirs(OUT, exist_ok=True)
    model.save(path)
    print(f'저장 {path}.zip ({time.time() - t0:.0f} s)', flush=True)


if __name__ == '__main__':
    a = sys.argv[1:]
    if len(a) < 2 or a[0] not in ('bc', 'ppo', 'bc_ppo', 'dqn'):
        raise SystemExit(__doc__)
    main(
        a[0], int(a[1]), int(a[2]) if len(a) > 2 else 3, a[3] if len(a) > 3 else 'real'
    )
