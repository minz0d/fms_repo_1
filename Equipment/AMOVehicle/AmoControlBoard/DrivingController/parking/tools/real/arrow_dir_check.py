#!/usr/bin/env python3
"""tools/real/arrow_dir_check.py

본 화살표의 방향을 장마다 봄 (읽기만)

역할: 화살표 한 바퀴는 본 화살표 선을 차로 선으로 씀. 그 방향이 회차마다 약 2 도씩 달라 (12-17
      final_P5_x2_7 입구 +1.81 도) 줄 확정이 깨졌을 때, 장마다 흔들리는지 (장 수를 늘리면 줄어듦),
      다가가며 한쪽으로 흐르는지 (거리·카메라 탓), 회차마다 통째로 다른지 (놓은 자세 탓) 를 가린다.
방법: bag 의 /lot_arrow/seen (t, robot odom 자세, 꼬리·머리 odom) 을 읽어 같은 화살표끼리 묶음
      (머리가 몸통 길이 안에 모인 장들). 장마다 앞 거리 (로봇 -> 머리), 옆 자리, 몸통 길이, 방향
      (odom, deg), 로봇 방향과의 차. 묶음마다 방향 평균·표준편차·범위, 앞 거리와 방향의 기울기 (deg/m).
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/arrow_dir_check.py ~/bags/<녹화 폴더> [...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 통계

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_msgs import dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import relative  # noqa: E402

SEEN = '/lot_arrow/seen'


def sightings(bag):
    """Return the seen records of a bag in time order."""
    out = [
        json.loads(dec_string(d))
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, _, d in read_mcap(f, {SEEN})
    ]
    return sorted(out, key=lambda r: r['t'])


def measure(r):
    """Return (ahead, side, shaft length, direction deg odom, minus robot heading)."""
    tail, head = np.array(r['tail'], float), np.array(r['head'], float)
    d, robot = head - tail, tuple(r['robot'])
    ahead, side, _ = relative(robot, (*head, 0.0))
    deg = math.degrees(math.atan2(d[1], d[0]))
    turn = math.degrees(math.remainder(math.radians(deg) - robot[2], math.tau))
    return ahead, side, float(np.linalg.norm(d)), deg, turn


def groups(recs):
    """Return the records grouped by arrow: a new group when the head is farther
    than the shaft from the head before.
    """
    out = []
    for r in recs:
        length = measure(r)[2]
        near = out and math.dist(r['head'], out[-1][-1]['head']) < length
        out[-1].append(r) if near else out.append([r])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    a = ap.parse_args()
    for bag in a.bags:
        recs = sightings(bag)
        print(f'[arrow] {os.path.basename(bag.rstrip("/"))}: 본 장 {len(recs)}')
        for i, g in enumerate(groups(recs)):
            m = np.array([measure(r) for r in g])
            for r, (ahead, side, length, deg, turn) in zip(g, m, strict=True):
                print(
                    f'  {i} t {r["t"] - recs[0]["t"]:7.2f} 앞 {ahead:.3f} 옆 {side:+.3f} '
                    f'몸통 {length:.3f} 방향 {deg:8.2f} 로봇과 {turn:+7.2f} deg'
                )
            rad = np.radians(m[:, 3] - m[0, 3])  # 첫 장 방향에서 벗어난 각
            lean = np.degrees([math.remainder(v, math.tau) for v in rad])
            fit = len(g) > 2 and np.ptp(m[:, 0]) > 0  # 앞 거리가 바뀐 묶음만
            slope = np.polyfit(m[:, 0], lean, 1)[0] if fit else float('nan')
            print(
                f'  {i} 묶음 {len(g)} 장: 방향 평균 {m[0, 3] + lean.mean():.2f} 표준편차 '
                f'{lean.std():.2f} 범위 {np.ptp(lean):.2f} deg, 로봇과 평균 '
                f'{m[:, 4].mean():+.2f}, 앞 거리 기울기 {slope:+.1f} deg/m'
            )


if __name__ == '__main__':
    main()
