#!/usr/bin/env python3
"""tools/real/line_dir_check.py

본 바닥 선의 방향을 본 화살표 방향과 견줌 (읽기만)

역할: 줄 확정은 나눔 선 끝의 옆 거리를 본 화살표 선에서 잼. 그 거리가 나아가며 흐를 때 (12-17
      final_P5_x2_7: N 줄 0.178 -> 0.167) 화살표가 주차선과 실제로 어긋나 붙었는지 (기운 각이 처음부터
      끝까지 같음), 엿보며 꺾는 동안 odom 방향이 밀렸는지 (기운 각이 시간에 따라 커짐) 를 가린다.
방법: bag 의 /lot_arrow/seen 을 화살표마다 묶어 방향 (odom) 을 평균 (arrow_dir_check 와 같은 묶음).
      /lot_arrow/lines 장마다 그때까지 본 마지막 화살표를 기준으로, 선마다 화살표 방향에서 기운 각
      (나란한 선 = 0 도, 직각 선 = 90 도에서 벗어난 각) 을 길이로 무게 준 평균. 좌표는 모두 odom 그대로
      (지도 바꿈 없음). 끝에 (상태, 화살표, 쪽, 종류) 마다 앞 절반·뒤 절반 평균.
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/line_dir_check.py ~/bags/<녹화 폴더> [...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arrow_dir_check import groups, sightings  # noqa: E402
from peek_rows_check import NAMES, records, state_at, states  # noqa: E402

KINDS = ('par', 'perp')  # 화살표와 나란한 선, 직각 선


def arrow_lines(bag):
    """Return [(first t, tail point, unit direction)] of the seen arrows (odom)."""
    out = []
    for g in groups(sightings(bag)):
        tails = np.array([r['tail'] for r in g], float)
        d = np.array([r['head'] for r in g], float) - tails
        u = (d / np.linalg.norm(d, axis=1)[:, None]).mean(axis=0)
        out.append((g[0]['t'], tails.mean(axis=0), u / np.linalg.norm(u)))
    return out


def lean(seg, p, u):
    """Return (side, kind, lean deg, length) of one line against the arrow line."""
    a, b = np.asarray(seg[:2], float), np.asarray(seg[2:4], float)
    d, left = b - a, np.array([-u[1], u[0]])
    ang = math.atan2(float(d @ left), float(d @ u))  # 화살표 방향에서 잰 각
    par = math.remainder(2.0 * ang, math.tau) / 2.0  # 선은 앞뒤가 없음 (-90 ~ 90 도)
    perp = math.remainder(2.0 * ang - math.pi, math.tau) / 2.0
    kind = int(abs(perp) < abs(par))
    side = 1 if float(((a + b) / 2.0 - p) @ left) > 0.0 else -1
    return side, KINDS[kind], math.degrees((par, perp)[kind]), float(np.linalg.norm(d))


def mean(rows):
    """Return the length-weighted mean lean of [(lean, length)], None if empty."""
    w = sum(n for _, n in rows)
    return sum(v * n for v, n in rows) / w if w > 0.0 else None


def frame(r, p, u):
    """Return {(side, kind): [(lean, length)]} of the lines of one record."""
    out = {}
    for seg in r['lines']:
        side, kind, deg, length = lean(seg, p, u)
        out.setdefault((side, kind), []).append((deg, length))
    return out


def text(got):
    return ' '.join(
        f'{NAMES[s]} {k} {mean(v):+5.1f} ({len(v)})'
        for (s, k), v in sorted(got.items())
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    a = ap.parse_args()
    for bag in a.bags:
        arrows, lines = arrow_lines(bag), records(bag, '/lot_arrow/lines')
        rows = states(records(bag, '/lot_drive/debug'))
        print(f'[line] {os.path.basename(bag.rstrip("/"))}: 화살표 {len(arrows)}')
        allv = {}
        for r in sorted(lines, key=lambda q: q['t']):
            seen = [i for i, (t, _, _) in enumerate(arrows) if t <= r['t']]
            if not seen:
                continue
            i, st = seen[-1], state_at(rows, r['t'])
            _, p, u = arrows[i]
            yaw = math.remainder(r['robot'][2] - math.atan2(u[1], u[0]), math.tau)
            got = frame(r, p, u)
            for key, v in got.items():
                allv.setdefault((st, i, *key), []).append((r['t'], mean(v)))
            print(
                f'  {r["t"] - arrows[0][0]:6.2f}s {st!s:8s} 화살표 {i} 로봇 '
                f'{math.degrees(yaw):+6.1f} | {text(got)}'
            )
        print(
            '[line] 모음: 상태 화살표 쪽 종류 = 장 수, 앞 절반 / 뒤 절반 기운 각 (deg)'
        )
        for (st, i, s, k), v in sorted(allv.items(), key=str):
            deg = np.array([d for _, d in v])
            half = len(deg) // 2
            first, last = deg[: max(half, 1)].mean(), deg[half:].mean()
            print(
                f'  {st!s:8s} {i} {NAMES[s]:5s} {k:4s} = {len(deg):3d} 장, '
                f'{first:+5.2f} / {last:+5.2f}'
            )


if __name__ == '__main__':
    main()
