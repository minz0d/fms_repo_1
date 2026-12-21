#!/usr/bin/env python3
"""tools/real/safety_check.py

실물 bag 으로 지도 길 안전 판정 두 가지 (lot_stale, guard_swept.swept_hit) 를 다시 돌려 봄 (읽기만)

역할: 안전 패치 (12-15) 를 실물에 켜기 전에, 문제없던 회차에서 괜히 멈추지 않는지와 충돌 회차에서 멈췄을지를
      같은 입력으로 확인한다.
      1. 오래된 입력 (lot_stale.blind_stop): 움직이는 cmd_vel 마다 그 순간 bag 에 들어와 있던 마지막 odom·스캔의
         찍힌 시각으로 나이를 재고, 안 보고 간 거리가 guard_gap 을 넘는 cmd 수와 처음 시각을 냄.
         bag 이 받은 시각 기준이라 노드가 받은 때와 조금 다를 수 있음 (근사).
      2. 앞 감시: 움직일 때 스캔마다 앞 상자 멈춤 (guard_hit) 과, 그 밖에 도는 동안 차체 자리 멈춤
         (guard_swept.swept_hit, 그 순간 cmd 의 v, w) 수. 물체 없는 곳에서 모서리 멈춤이 나오면 괜히 섬.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/safety_check.py ~/bags/<녹화 폴더> [...]
      (--laser-yaw 기본 -2.2 = 실물 launch 값)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from bag_msgs import dec_odom  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.guard_swept import swept_hit  # noqa: E402
from pinky_wall_parking_maneuver.lot_stale import blind_stop  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,  # 자세 곱
    scan_points,  # 스캔 -> 점
)
from pinky_wall_parking_maneuver.search_guard import guard_hit  # noqa: E402
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402

GAP = DEFAULTS['guard_gap']  # 앞 감시 거리 (노드 기본)


def last_before(times, t):
    """Index of the last time <= t, or -1."""
    return int(np.searchsorted(times, t, side='right')) - 1


def odom_received(bag):
    """Return [(bag receive time s, header stamp s)] of /odom."""
    rows = [
        (t, dec_odom(d)[0])
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, t, d in read_mcap(f, {'/odom'})
    ]
    return sorted(rows)


def stale_part(ev):
    """Print how many moving commands would have stopped on old inputs."""
    od_rx = np.array([t for t, *_ in ev['odom_rx']])
    od_st = np.array([s for _, s in ev['odom_rx']])
    sc_rx = np.array([t for t, _ in ev['scan']])
    sc_st = np.array([m[0] for _, m in ev['scan']])
    moving, stops, first, worst = 0, 0, None, (0.0, '')
    for t, cmd in ev['cmd']:
        v = cmd[0]
        if not v:
            continue
        i, j = last_before(od_rx, t), last_before(sc_rx, t)
        if i < 0 or j < 0:
            continue  # 녹화 시작 직후 (bag 에 아직 없음)
        moving += 1
        stamps = {
            'odom': od_st[i],
            'scan': sc_st[j],
        }
        why = blind_stop(v, t, stamps, GAP)
        if why:
            stops += 1
            first = first or (t - ev['t0'], why)
        age = max(t - s for s in stamps.values())
        worst = max(worst, (age, f'{t - ev["t0"]:.1f} s'))
    print(f'  오래된 입력: 움직이는 cmd {moving} 개 중 멈춤 {stops} 개')
    if first:
        print(f'    처음 {first[0]:.1f} s: {first[1]}')
    print(f'    가장 오래된 입력 나이 {worst[0]:.2f} s ({worst[1]})')


def guard_part(ev, tfs, laser_yaw):
    """Print per-scan front box results while the robot moves."""
    od = np.array(list(ev['odom']))
    od[:, 3] = np.unwrap(od[:, 3])
    cmd_t = np.array([t for t, _ in ev['cmd']])
    cmd_v = np.array([c[0] for _, c in ev['cmd']])
    cmd_w = np.array([c[1] for _, c in ev['cmd']])
    op, mounts = ObsParams(), {}
    n = hit = 0
    swept = []
    for t, (st, fr, a0, da, rmin, rmax, r) in ev['scan']:
        k = last_before(cmd_t, t)
        if k < 0 or not cmd_v[k]:
            continue  # 움직일 때만
        if fr not in mounts:
            m = mount(tfs, fr)
            mounts[fr] = (m[0], m[1], m[2] + math.radians(laser_yaw))
        robot = tuple(float(np.interp(st, od[:, 0], od[:, i])) for i in (1, 2, 3))
        sensor = compose(robot, mounts[fr])
        msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
        msg.range_min, msg.range_max = rmin, rmax
        n += 1
        pts = scan_points(msg, sensor, REAL_NEAR)
        if guard_hit(pts, robot, op, 0, GAP, side_gap=op.margin):
            hit += 1
        elif swept_hit(pts, robot, op, cmd_v[k], cmd_w[k], GAP):
            swept.append((round(t - ev['t0'], 1), round(float(cmd_w[k]), 2)))
    print(
        f'  앞 감시: 움직일 때 스캔 {n} 개 = 앞 상자 멈춤 {hit}, 도는 모서리 멈춤 {len(swept)}'
    )
    if swept:
        print('    모서리 멈춤 (s, w, 앞 10 개):', swept[:10])


def main():
    ap = argparse.ArgumentParser(description='실물 bag 으로 지도 길 안전 판정 확인')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    a = ap.parse_args()
    for bag in a.bags:
        ev, tfs = load(bag)
        ev['t0'], ev['odom_rx'] = ev['odom'][0][0], odom_received(bag)
        print(os.path.basename(bag.rstrip('/')))
        stale_part(ev)
        guard_part(ev, tfs, a.laser_yaw)


if __name__ == '__main__':
    main()
