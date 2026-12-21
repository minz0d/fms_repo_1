#!/usr/bin/env python3
"""tools/real/search_rate_check.py

탐색 노드가 영상을 몇 장·어떤 간격으로 처리했는지 녹화의 노드 기록으로 보기 (읽기만)

역할: 노드 기록 토픽 (/slot_search/debug, /perp_search_N/debug 등) 의 image 기록 (영상 한 장 처리마다 하나)
      을 세어, 처리한 구간 (첫 장 ~ 끝 장), 초당 장 수, 가장 긴 간격, 0.5 s 넘는 간격 수, 처리 지연
      (기록 시각 - 영상 찍힌 시각, 기록에 img 가 있을 때만) 중앙값·최대를 찍는다. 평행·직각 탐색 공용.
실행: cd ~/pinky_wall_parking &&
      python3 tools/real/search_rate_check.py <bag> [<bag> ...] [--topic <기록 토픽>]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 통계

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_msgs import dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402


def rate(bag, topic):
    """Return the summary text of the image records of topic in bag."""
    recs = [
        json.loads(dec_string(d))
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, _, d in read_mcap(f, {topic})
    ]
    rows = [r for r in recs if r.get('event') == 'image']
    if len(rows) < 2:
        return f'image 기록 {len(rows)} 개'
    t = np.array([r['t'] for r in rows])
    dt, span = np.diff(t), t[-1] - t[0]
    lag = np.array([r['t'] - r['img'] for r in rows if r.get('img')])
    late = f'{np.median(lag):.2f} / {lag.max():.2f} s' if len(lag) else '기록 없음'
    return (
        f'image {len(t)} 장 / {span:.1f} s = {len(t) / span:.1f} 장/s, 가장 긴 간격 '
        f'{dt.max():.2f} s, 0.5 s 넘는 간격 {int((dt > 0.5).sum())}, 처리 지연 '
        f'중앙값/최대 {late}'
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--topic', default='/slot_search/debug')
    a = ap.parse_args()
    for bag in a.bags:
        print(
            f'[rate] {os.path.basename(bag.rstrip("/"))} {a.topic}: '
            + rate(bag, a.topic)
        )


if __name__ == '__main__':
    main()
