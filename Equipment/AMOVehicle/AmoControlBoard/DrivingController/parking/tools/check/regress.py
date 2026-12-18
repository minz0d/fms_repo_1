#!/usr/bin/env python3
"""tools/check/regress.py - 전체 재확인 시험 한 묶음: 저장된 bag 전부 + 가상 주행 51 회를 지금 코드로 다시 계산해 표로 냄

역할: 패치를 넣기 전과 뒤에 같은 명령을 돌려, 전에 되던 것이 그대로 되는지 한 번에 확인한다 (실패할 때마다 한 곳만 고쳐
      다른 곳이 깨지는 일을 막음). 코드를 바꾸지 않음 (읽고 계산만).
      1. bag (bag_case.py): 실물 bag 마다 탐색 재생 결과 (DONE / NONE / FAIL, 칸 위치) + 주차 경로 계획 (ok
         / failed), 그때 실제 결과와 나란히
      2. 가상 주행 (synth_search.py): 빈 칸 A / B / C x (오차 없음, 카메라 보정 오차, odom 눈금, 출발 자세) 51
         회의 확정 여부와 칸 위치 오차 (x = 앞뒤, y = 옆, mm)
      결과는 한 줄씩 바로 화면에 나오고 (끝난 순서), 표는 --out (기본 ~/bags/regress_<시각>.csv) 에 저장.
      --base 전에 저장한 표: 판정이 바뀌었거나 위치가 MOVE mm 넘게 달라진 줄만 따로 보여 줌.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/check/regress.py                       (bag =
      ~/bags 의 날짜 폴더 전부)
      PYTHONNOUSERSITE=1 python3 tools/check/regress.py --base
      ~/bags/regress_20261208_1930.csv
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import argparse
import csv
import glob
import os
import sys
import time
from multiprocessing import Pool

# --- 외부 라이브러리 --------------------------------------------------------------
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bag_case  # noqa: E402  bag 하나
import synth_search  # noqa: E402  가상 주행 하나

KEYS = ['kind', 'name', 'verdict', 'x_mm', 'y_mm', 'info']
MOVE = 3.0  # 전 표와 이만큼 넘게 달라지면 알림 (mm)


def quiet():
    """Use one OpenCV thread per worker (the workers already fill the cores)."""
    cv2.setNumThreads(1)


def batch(pool, func, jobs, label):
    """Run func over jobs in the pool; print each row as it ends; return the rows."""
    rows, t0 = [], time.time()
    for i, r in enumerate(pool.imap_unordered(func, jobs), 1):
        rows.append(r)
        pos = f'({r["x_mm"]}, {r["y_mm"]}) mm ' if r.get('x_mm', '') != '' else ''
        print(
            f'[regress] {label} {i}/{len(jobs)} ({time.time() - t0:.0f} s) '
            f'{r["name"]}: {r["verdict"]} {pos}'
            f'| {r.get("info", "")}',
            flush=True,
        )
    return rows


def changed(rows, base):
    """Return texts for rows whose verdict changed or whose position moved more than
    MOVE from the base table.
    """
    with open(base, newline='') as f:
        old = {(r['kind'], r['name']): r for r in csv.DictReader(f)}
    out = []
    for r in rows:
        o = old.get((r['kind'], r['name']))
        if o is None:
            out.append(f'{r["name"]}: 새 항목 ({r["verdict"]})')
        elif o['verdict'] != r['verdict']:
            out.append(f'{r["name"]}: 판정 {o["verdict"]} -> {r["verdict"]}')
        elif o['x_mm'] != '' and r.get('x_mm', '') != '':
            dx = float(r['x_mm']) - float(o['x_mm'])
            dy = float(r['y_mm']) - float(o['y_mm'])
            if max(abs(dx), abs(dy)) > MOVE:
                out.append(f'{r["name"]}: 위치 ({dx:+.1f}, {dy:+.1f}) mm 달라짐')
    return out


def main():
    ap = argparse.ArgumentParser(
        description='전체 재확인 시험: bag 전부 + 가상 주행 51 회'
    )
    ap.add_argument('bags', nargs='*', help='bag 폴더 (기본 ~/bags/20*)')
    ap.add_argument('--base', default=None, help='비교할 전 결과 표 (csv)')
    ap.add_argument(
        '--out', default=None, help='결과 표 (기본 ~/bags/regress_<시각>.csv)'
    )
    ap.add_argument('--jobs', type=int, default=3, help='한 번에 돌릴 수')
    ap.add_argument('--no-synth', action='store_true', help='가상 주행 건너뜀')
    a = ap.parse_args()
    bags = [os.path.expanduser(b) for b in a.bags] or sorted(
        glob.glob(os.path.expanduser('~/bags/20*/'))
    )
    print(
        f'[regress] bag {len(bags)} 개, 가상 주행 '
        f'{0 if a.no_synth else len(synth_search.JOBS)} 회, '
        f'한 번에 {a.jobs} 개 (한 줄씩 끝난 순서로 나옴)',
        flush=True,
    )
    with Pool(
        a.jobs, initializer=quiet, maxtasksperchild=1
    ) as pool:  # 하나 끝나면 메모리 돌려줌
        rows = batch(pool, bag_case.one, bags, 'bag') if bags else []
        rows += (
            []
            if a.no_synth
            else batch(pool, synth_search.one, synth_search.JOBS, '가상')
        )
    rows.sort(key=lambda r: (r['kind'], r['name']))
    out = a.out or os.path.expanduser(time.strftime('~/bags/regress_%Y%m%d_%H%M.csv'))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, KEYS)
        w.writeheader()
        w.writerows({k: r.get(k, '') for k in KEYS} for r in rows)
    for kind in ('bag', 'synth'):
        part = [r['verdict'] for r in rows if r['kind'] == kind]
        print(
            f'[regress] {kind}: '
            + ', '.join(f'{v} {part.count(v)}' for v in sorted(set(part))),
            flush=True,
        )
    if a.base:
        diff = changed(rows, a.base)
        print(
            f'[regress] 전 표와 달라진 줄 {len(diff)} 개'
            + ''.join(f'\n[regress]   {d}' for d in diff),
            flush=True,
        )
    print(f'[regress] 저장: {out}', flush=True)


if __name__ == '__main__':
    main()
