"""tools/learn/rule_check.py - 빠른 환경에서 룰 판단을 돌려 시뮬·실물 기록과 맞는지 보기

역할: lot_par 15 조건 x seed 개 회차를 룰 판단 (cand_tracks.rule_action, 탐색 노드 확정 규칙과 같음) 으로 돌려
      조건별 성공 수, 탐색 시간 (확정·END 까지), 확정 칸 앞뒤·옆 오차를 낸다. noise sim = 지금 MuJoCo 와,
      noise real = 실물 기록과 비교 (환경이 맞는지 검사).
실행: python3 tools/learn/rule_check.py [sim|real] [회차 수, 기본 30]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import sys  # 인자

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 평균

# --- 이 폴더 -----------------------------------------------------------------------
from cases import lot_par_cases  # 15 조건
from par_env import ParEnv  # 빠른 환경


def run(env, opts, seed):
    """Run one episode with the rule; return the final info."""
    env.reset(seed=seed, options=opts)
    while True:
        _, _, done, _, info = env.step(env.rule())
        if done:
            return info


def main(kind='real', n=30):
    env = ParEnv(noise=kind)
    print(f'noise {kind}, {n} 회씩: 조건  성공  탐색 s  앞뒤 mm  옆 mm  결과')
    tot = 0
    for name, opts in lot_par_cases():
        res = [run(env, opts, s) for s in range(n)]
        ok = sum(r['ok'] for r in res)
        tot += ok
        st = np.array([r['search_t'] for r in res])
        ex = np.array([r.get('end_x_mm', np.nan) for r in res])
        ey = np.array([r.get('end_y_mm', np.nan) for r in res])
        kinds = {}
        for r in res:
            kinds[r['result']] = kinds.get(r['result'], 0) + 1
        print(
            f'{name:9s} {ok:3d}/{n}  {st.mean():5.1f} ± {st.std():4.1f}  '
            f'{np.nanmean(ex):+5.1f} ± {np.nanstd(ex):4.1f}  '
            f'{np.nanmean(ey):+5.1f} ± {np.nanstd(ey):4.1f}  {kinds}'
        )
    print(f'합계 {tot}/{n * len(lot_par_cases())}')


if __name__ == '__main__':
    main(
        sys.argv[1] if len(sys.argv) > 1 else 'real',
        int(sys.argv[2]) if len(sys.argv) > 2 else 30,
    )
