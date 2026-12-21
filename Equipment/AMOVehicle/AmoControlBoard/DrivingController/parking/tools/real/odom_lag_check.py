#!/usr/bin/env python3
"""tools/real/odom_lag_check.py

노드가 쓴 로봇 자세가 실제 odom 보다 얼마나 늦었는지 녹화로 잼 (읽기만)

역할: 탐색 노드는 영상의 선을 그 순간 로봇 자세로 바닥에 찍음. 노드가 받은 odom 이 밀리면 선이 틀린
      자리에 기억됨 (실물 12-17 final_P5_x2_9: 오른쪽 직각 탐색 노드 자세가 3.5 s 멈춤 -> P7 나눔 선 쌍이
      안 맞아 줄 끝). 어느 회차·어느 노드에서 얼마나 자주, 길게 생기는지 본다.
방법: bag 의 /odom (받은 시각 = 메인 PC 시계) 과 노드 기록 (/perp_search_left|right/debug 의 t, robot)
      을 견줌. 노드 자세는 탐색 기준이라, 그 탐색 첫 기록 (CRUISE) 때 odom 으로 기준을 되찾음 (그 순간은
      안 밀렸다고 봄). 기록마다 그 시각 실제 odom 과의 차 (mm, deg) 와 밀린 시간 (노드 자세와 가장 가까운
      odom 이 받아진 시각까지, 로봇이 서 있으면 0). 탐색마다 한 줄 모음 + --all 이면 기록마다.
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/odom_lag_check.py ~/bags/<녹화> [...] [--all]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_msgs import dec_odom, dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import compose, relative  # noqa: E402

NODES = ('/perp_search_left/debug', '/perp_search_right/debug')
ODOM, BACK = '/odom', 10.0  # 밀린 시간을 찾는 범위 (s) = 노드 odom 기록 길이의 반


def load(bag):
    """Return (odom rows [received t, x, y, yaw], {topic: records})."""
    odom, recs = [], {n: [] for n in NODES}
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for topic, t, d in read_mcap(f, {ODOM, *NODES}):
            if topic == ODOM:
                odom.append((t, *dec_odom(d)[1:4]))
            else:
                recs[topic].append(json.loads(dec_string(d)))
    return np.array(odom, float).reshape(-1, 4), recs


def searches(recs):
    """Return the records split per search (a CRUISE event starts one)."""
    out = []
    for r in recs:
        if r.get('event') == 'CRUISE':
            out.append([])
        if out and r.get('robot'):
            out[-1].append(r)
    return out


def pose_at(odom, t):
    i = min(max(int(np.searchsorted(odom[:, 0], t)) - 1, 0), len(odom) - 1)
    return tuple(odom[i, 1:])  # 그때까지 받은 마지막 odom


def lag(odom, start, r):
    """Return (mm off, deg off, s late) of record r against the odom received."""
    want, t = r['robot'], r['t']
    rows = odom[(odom[:, 0] > t - BACK) & (odom[:, 0] <= t)]
    rel = np.array([relative(start, tuple(q)) for q in rows[:, 1:]])
    if not len(rel):
        return float('nan'), float('nan'), float('nan')
    d = np.hypot(rel[:, 0] - want[0], rel[:, 1] - want[1])
    a = np.abs([math.remainder(v - want[2], math.tau) for v in rel[:, 2]])
    best = len(d) - 1 - int(np.argmin((d + a)[::-1]))  # 같으면 가장 늦은 것
    return 1000.0 * d[-1], math.degrees(a[-1]), t - rows[best, 0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--all', action='store_true', help='기록마다 출력')
    a = ap.parse_args()
    for bag in a.bags:
        odom, recs = load(bag)
        print(f'[lag] {os.path.basename(bag.rstrip("/"))}: odom {len(odom)} 개')
        for node in NODES:
            for g in searches(recs[node]):
                zero = (0.0, 0.0, 0.0)
                back = relative(tuple(g[0]['robot']), zero)  # 탐색 기준 되찾기
                start = compose(pose_at(odom, g[0]['t']), back)
                m = np.array([lag(odom, start, r) for r in g])
                late = m[:, 2] > np.nanmedian(m[:, 2]) + 1.0  # 평소보다 1 s 넘게
                name, span = node.split('/')[1], g[-1]['t'] - g[0]['t']
                print(
                    f'  {name}: 기록 {len(g)} 개 ({span:.1f} s)'
                    f', 자세 차 최대 {np.nanmax(m[:, 0]):.0f} mm {np.nanmax(m[:, 1]):.1f} '
                    f'deg, 밀림 중간 {np.nanmedian(m[:, 2]):.2f} 최대 '
                    f'{np.nanmax(m[:, 2]):.2f} s, 1 s 넘게 밀린 기록 {int(late.sum())} 개'
                )
                for r, (mm, deg, s) in zip(g, m, strict=True) if a.all else ():
                    print(
                        f'   {r["t"] - g[0]["t"]:6.2f}s {r["event"]:6s} 차 {mm:4.0f} mm '
                        f'{deg:5.1f} deg 밀림 {s:5.2f} s'
                    )


if __name__ == '__main__':
    main()
