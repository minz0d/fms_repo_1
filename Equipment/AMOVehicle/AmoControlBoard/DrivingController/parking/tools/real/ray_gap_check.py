#!/usr/bin/env python3
"""tools/real/ray_gap_check.py

park_full_check 의 칸 폭 틈마다 라이다 광선이 그 틈의 칸 띠를 실제로 지나갔는지 녹화로 다시 계산 (읽기만)

역할: 12-16 실물 final_B_x2_1 에서 N 줄이 다 찼는데 row_gaps 가 sure (줄 안 빈 칸) 로 읽음 = 먼 칸 물체를
      가까운 물체가 가려 물체마다 점 하나씩만 남아, 점 사이 (칸 간격 0.15) 가 칸 폭 (0.15) 과 같아진 것으로 추정.
      틈이 정말 빈 바닥인지 (광선이 띠를 지나 그 뒤에 닿음) 가려져 못 본 곳인지 가른다.
방법: park_full_check 와 같은 판단 때·점·줄. 띠 뒤 (칸 깊이 너머) 에 닿은 광선마다 라이다에서 그 점까지 선이
      띠 가운데 (입구 + 깊이 반) 를 지나는 자리를 틈마다 모아, 광선이 끝난 곳 (띠 앞 = 가림, 띠 안, 띠 뒤 =
      본 빈 바닥, 응답 없음 = 빈 바닥 또는 약한 반사) 별 수를 출력.
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/ray_gap_check.py ~/bags/<녹화 폴더> [...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import park_full_check as pfc  # noqa: E402
from bag_decode import load, mount  # noqa: E402
from pinky_wall_parking_maneuver.free_geom import clear  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,  # 자세 곱
    relative,  # 상대 자세
    scan_points,  # 스캔 -> 점
)
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402


def scan_at(ev, od, sensor_mount, t, pose):
    """Return (points (map), lidar pose (map), beams (angle map, range or nan)) of
    the scan nearest t, as pfc (near-range correction for the ranges).
    """
    stamps = np.array([m[0] for _, m in ev['scan']])
    st, fr, a0, da, rmin, rmax, r = ev['scan'][int(np.argmin(abs(stamps - t)))][1]
    here = relative(pfc.odom_at(od, t), compose(pfc.odom_at(od, st), sensor_mount(fr)))
    msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
    msg.range_min, msg.range_max = rmin, rmax
    sensor = compose(pose, here)
    pts = scan_points(msg, sensor, REAL_NEAR)
    rr = np.asarray(r, float)
    ok = np.isfinite(rr) & (rr >= max(rmin, REAL_NEAR[0])) & (rr <= rmax)
    tab_r, tab_d = np.array(REAL_NEAR[1]).T
    rr = np.where(
        ok, rr - np.interp(rr, tab_r, tab_d, left=tab_d[0], right=0.0), np.nan
    )
    ang = sensor[2] + a0 + da * np.arange(len(rr))
    return pts, np.asarray(sensor[:2], float), (ang, rr)


KINDS = ('앞 가림', '가운데 전', '가운데 지나 띠 안', '띠 뒤', '응답 없음')


def rays(pts, s, beams, p, u, side, dist, size, robot, reach):
    """Print each slot-width gap with where the beams crossing the band middle
    there ended: before the band, in it, behind it, or no return.
    """
    n = np.array([-u[1], u[0]])
    d = pts - p
    along, off = d @ u, side * (d @ n)
    a0 = float(u @ (robot - p))
    band = (off >= dist) & (off <= dist + size[1])
    band &= (along >= a0) & (along <= a0 + reach)
    edges = np.r_[a0, np.sort(along[band]), a0 + reach]
    so, sa = side * float((s - p) @ n), float((s - p) @ u)
    ang, rr = beams
    du, dn = (
        np.cos(ang) * u[0] + np.sin(ang) * u[1],
        side * (np.cos(ang) * n[0] + np.sin(ang) * n[1]),
    )
    go = dn > 1e-3
    rc = (dist + size[1] / 2 - so) / np.where(go, dn, 1.0)  # 띠 가운데까지 거리
    cross = sa + rc * du
    hit_off = so + rr * dn  # 끝난 자리 옆 거리
    mid = dist + size[1] / 2
    kind = np.select(
        [~np.isfinite(rr), hit_off < dist, hit_off < mid, hit_off <= dist + size[1]],
        [4, 0, 1, 2],
        3,
    )
    clear_mid = go & np.isin(kind, (2, 3))  # 띠 가운데를 비어 있게 지남
    x = lambda a: float((p + u * a)[0])  # noqa: E731
    for a, b in zip(edges[:-1], edges[1:], strict=True):
        if b - a < size[0]:
            continue
        m = go & (cross > min(a, b)) & (cross < max(a, b))
        got = ' '.join(f'{k} {int(np.sum(kind[m] == i))}' for i, k in enumerate(KINDS))
        print(
            f'    틈 x {x(a):.3f}~{x(b):.3f} ({b - a:.3f}) 광선 {int(m.sum())}: {got}'
        )
        print(f'      이어 본 빈 길이 (가운데) {run(clear_mid & m, cross):.3f}')


def run(ok, cross):
    """Longest span of cross over beams next to each other (by index) all ok."""
    best, start = 0.0, None
    for i in range(len(ok) + 1):
        if i < len(ok) and ok[i]:
            start = i if start is None else start
            continue
        if start is not None and i - 1 > start:
            best = max(best, abs(float(cross[i - 1] - cross[start])))
        start = None
    return best


def check(bag, sizes, laser_yaw):
    ev, tfs = load(bag)
    od = np.array(ev['odom'], float)
    od[:, 3] = np.unwrap(od[:, 3])
    mounts = {}

    def sensor_mount(fr):
        if fr not in mounts:
            m = mount(tfs, fr)
            mounts[fr] = (m[0], m[1], m[2] + math.radians(laser_yaw))
        return mounts[fr]

    rows, last, op = {}, None, ObsParams()
    print(os.path.basename(bag.rstrip('/')))
    for r in pfc.debug(bag):
        st, e = r.get('state'), r.get('event')
        if e == 'free_row' and st in pfc.LANES:
            rows[(st, pfc.SIDES[r['side']])] = (r['kind'], float(r['entrance']))
        if e not in pfc.TRIGGER:
            continue
        if last in pfc.MOVES and st in pfc.LANES:
            t, pose = float(r['t']), tuple(r['pose'])
            (p, u, end), robot = pfc.LANES[st], np.asarray(pose[:2], float)
            p, u = np.asarray(p, float), np.asarray(u, float)
            pts, s, beams = scan_at(ev, od, sensor_mount, t, pose)
            room = min(clear(pts, robot, u, op), float(u @ (np.r_[end, p[1]] - robot)))
            for (lane, side), (kind, dist) in sorted(rows.items()):
                if lane == st:
                    name = 'left' if side > 0 else 'right'
                    print(f'  {st} x {pose[0]:.3f} {name} {kind} 입구 {dist:.3f}')
                    rays(pts, s, beams, p, u, side, dist, sizes[kind], robot, room)
        last = e


def main():
    ap = argparse.ArgumentParser(description='녹화로 칸 폭 틈을 광선이 지났는지 계산')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--perp', default='0.15,0.18', help='직각 칸 폭,깊이 m')
    ap.add_argument('--par', default='0.24,0.13', help='평행 칸 길이,폭 m')
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    a = ap.parse_args()
    sizes = {k: tuple(map(float, getattr(a, k).split(','))) for k in ('perp', 'par')}
    for bag in a.bags:
        check(bag, sizes, a.laser_yaw)


if __name__ == '__main__':
    main()
