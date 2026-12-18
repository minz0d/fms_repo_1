#!/usr/bin/env python3
"""tools/real/perp_input_gaps.py

직각 탐색 동안 녹화기가 받은 영상·스캔·odom 의 간격과 늦음 (받은 시각 - 찍힌 시각) 을 보기 (읽기만)

역할: 노드가 영상을 띄엄띄엄 처리했을 때, 영상이 PC 에 늦게·띄엄띄엄 왔는지 (통신·카메라) 아니면 와 있었는데
      노드가 못 처리했는지 (노드 쪽) 를 가른다. 녹화기는 노드와 같은 PC 에서 받으므로 받은 시각 = PC 도착.
      탐색 구간 = lot_drive/debug 의 search_start (3b) 부터 --secs 초. 토픽마다: 개수, 초당, 가장 긴 간격,
      0.5 s 넘는 간격 수, 늦음 중앙값·최대 (s). --gaps 면 0.5 s 넘는 영상 간격을 하나씩 (탐색 시작부터 s).
실행: cd ~/pinky_wall_parking &&
      python3 tools/real/perp_input_gaps.py <bag> [--secs 71] [--gaps]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 통계

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_decode import perp_start  # noqa: E402
from bag_read import Cdr, read_mcap  # noqa: E402

TOPICS = ('/camera/image_raw/compressed', '/scan', '/odom')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--secs', type=float, default=71.0)  # 볼 탐색 구간 길이
    ap.add_argument('--gaps', action='store_true')
    a = ap.parse_args()
    t0 = perp_start(a.bag)[0]
    got = {k: [] for k in TOPICS}  # (받은 시각, 찍힌 시각)
    for f in sorted(glob.glob(os.path.join(a.bag, '*.mcap'))):
        for topic, t, d in read_mcap(f, set(TOPICS)):
            if t0 <= t <= t0 + a.secs:
                got[topic].append((t, Cdr(d).header()[0]))
    print(f'[gaps] 탐색 시작 {t0:.3f}, {a.secs:.0f} s 구간')
    for topic, v in got.items():
        if len(v) < 2:
            print(f'[gaps] {topic}: {len(v)} 개')
            continue
        t, s = np.array(v).T
        dt, late = np.diff(t), t - s
        print(
            f'[gaps] {topic}: {len(t)} 개, {len(t) / a.secs:.1f} /s, 가장 긴 간격 '
            f'{dt.max():.2f} s, 0.5 s 넘는 간격 {int((dt > 0.5).sum())}, 늦음 중앙값 '
            f'{np.median(late):.3f} 최대 {late.max():.3f} s'
        )
        if a.gaps and topic == TOPICS[0]:
            for i in np.flatnonzero(dt > 0.5):
                print(f'[gaps]   영상 {t[i] - t0:5.1f} -> {t[i + 1] - t0:5.1f} s')


if __name__ == '__main__':
    main()
