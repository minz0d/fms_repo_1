#!/usr/bin/env python3
"""tools/real/corner_check.py

실물 녹화의 바닥 선에서 꺾음 화살표 모서리 (free_corner) 가 영상마다 잡히는지 보기 (읽기만)

역할: 머리가 화면 밖일 때 모서리와 꺾인 선으로 꺾음 화살표를 확정하는 규칙 (lot_free_corner) 을 실물에
      돌리기 전에, 이미 찍은 녹화의 선으로 확인한다: 모서리가 몇 장 잡히고, 자리가 장마다 얼마나 흩어지는지.
방법: bag 의 /lot_arrow/lines (화살표 노드가 푼 영상마다: 찍힌 시각 t, odom 자세, 믿을 거리에서 자른 바닥
      선 + 진짜 끝 표시) 를 --from ~ --to (lot_drive 기록의 t, s) 안에서 한 장씩 corner_mark 에 넣음.
      따라가는 선 = 그 장의 로봇 자리와 방향 (곧은 구간에서는 노드의 선과 같음). 한 줄 = 시각, 로봇 odom
      자세, 선 수, 모서리 odom 자리, 로봇 기준 (앞, 왼쪽) m, 꺾인 방향 (로봇 기준 deg, + = 왼쪽).
      끝에 잡힌 장 수와 모서리 자리의 흩어짐 (평균에서 가장 먼 장, mm).
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/corner_check.py ~/bags/<녹화 폴더>
        --from T0 --to T1
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_msgs import dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.free_corner import corner_mark  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import relative  # noqa: E402
from pinky_wall_parking_vision.line_slot import LineParams  # noqa: E402

GATE = math.radians(45.0)  # 짝 각 (v28 지도 화살표, 노드와 같음)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--from', dest='t0', type=float, required=True)
    ap.add_argument('--to', dest='t1', type=float, required=True)
    a = ap.parse_args()
    short, at = LineParams().min_len, []
    for f in sorted(glob.glob(os.path.join(a.bag, '*.mcap'))):
        for _, _, d in read_mcap(f, {'/lot_arrow/lines'}):
            r = json.loads(dec_string(d))
            if not a.t0 <= r['t'] <= a.t1:
                continue
            robot = tuple(r['robot'])
            segs = [
                ((v[0], v[1]), (v[2], v[3]), tuple(bool(e) for e in v[4:6]))
                for v in r['lines']
            ]
            u = (math.cos(robot[2]), math.sin(robot[2]))
            mark = corner_mark(segs, robot[:2], u, GATE, r.get('short', short))
            head = f'[corner] {r["t"] - a.t0:6.2f} 자세 {robot} 선 {len(segs)}'
            if mark is None:
                print(f'{head} | 모서리 없음')
                continue
            x, v = mark
            rel = relative(robot, (*x, 0.0))
            turn = math.degrees(
                math.remainder(math.atan2(v[1], v[0]) - robot[2], math.tau)
            )
            at.append(x)
            print(
                f'{head} | 모서리 odom [{x[0]:.4f}, {x[1]:.4f}] 앞 {rel[0]:.3f} '
                f'왼쪽 {rel[1]:+.3f} 꺾임 {turn:+.1f} deg'
            )
    if at:
        far = np.hypot(*(np.array(at) - np.mean(at, axis=0)).T).max() * 1000
        print(f'[corner] 모서리 {len(at)} 장, 평균에서 가장 먼 장 {far:.1f} mm')
    else:
        print('[corner] 모서리 0 장')


if __name__ == '__main__':
    main()
