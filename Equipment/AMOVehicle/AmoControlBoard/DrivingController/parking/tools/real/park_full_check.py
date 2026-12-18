#!/usr/bin/env python3
"""tools/real/park_full_check.py

실물 엿보기 회차 녹화로 2b (park:=true) 의 라이다 "줄 다 참" 판단 (free_rows.row_full) 을 다시 계산 (읽기만)

역할: 실주행 전에, 그 회차 칸 배치에서 노드가 어느 줄을 건너뛰고 (full) 어느 줄을 탐색하러 갈지 (open)
      녹화로 미리 본다. 사용자가 놓았던 물체 자리와 비교.
방법: /lot_drive/debug (지도 자세 기록), /odom, /scan, /tf_static 을 읽음.
      - 판단 때 = 엿보기 움직임 (peek, peek_dwell, peek_back) 이 끝나 다음 기록이 난 때
        (lot_free_park.park_try 와 같음)
      - 그 차로에서 그때까지 기록된 줄 (free_row 쪽마다 마지막 = 바로잡은 답) 마다 row_full
      - 스캔 점 = 판단 때에 가장 가까운 스캔, odom 으로 판단 때 로봇에 옮긴 뒤 기록 지도 자세로 (laser yaw 보정)
      - 근사 (노드와 다름): 화살표 선 = 지도 차로 가운데 (ENTER y 1.135 -x, TO_EXIT y 0.37 +x),
        남은 길 = 라이다 빈 거리와 지도 차로 끝 (ENTER x 0.415, TO_EXIT x 1.70) 중 짧은 쪽
      - 칸 크기 = 실물 launch 가 탐색 노드에 주는 값 (기본 = perp_search_node 기본, 평행 = v28 칸)
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/park_full_check.py ~/bags/<녹화 폴더> [...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import glob  # mcap 파일
import json  # 기록 풀기
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from bag_msgs import dec_string  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.free_geom import clear  # noqa: E402
from pinky_wall_parking_maneuver.free_rows import row_full  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,  # 자세 곱
    relative,  # 상대 자세
    scan_points,  # 스캔 -> 점
)
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402

LANES = {  # 지도 차로 가운데 (점, 방향), 차로 끝 x
    'ENTER': ((0.0, 1.135), (-1.0, 0.0), 0.415),
    'TO_EXIT': ((0.0, 0.37), (1.0, 0.0), 1.70),
}
MOVES = ('peek', 'peek_dwell', 'peek_back')  # 엿보기 움직임 기록
TRIGGER = MOVES + (
    'peek_end',
    'free_leg',
    'park_row',
    'park_skip',
)  # 움직임 끝 다음 기록
SIDES = {'left': 1, 'right': -1}


def debug(bag):
    return [
        json.loads(dec_string(d))
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, _, d in read_mcap(f, {'/lot_drive/debug'})
    ]


def odom_at(od, t):
    """Odom pose (x, y, yaw) at stamp t (interpolated)."""
    return tuple(float(np.interp(t, od[:, 0], od[:, i])) for i in (1, 2, 3))


def points_at(ev, od, sensor_mount, t, pose):
    """Scan points (map) of the scan nearest t, moved to the robot at t (map pose)."""
    stamps = np.array([m[0] for _, m in ev['scan']])
    st, fr, a0, da, rmin, rmax, r = ev['scan'][int(np.argmin(abs(stamps - t)))][1]
    here = relative(odom_at(od, t), compose(odom_at(od, st), sensor_mount(fr)))
    msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
    msg.range_min, msg.range_max = rmin, rmax
    return scan_points(msg, compose(pose, here), REAL_NEAR)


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

    recs, op = debug(bag), ObsParams()
    rows, last = {}, None  # (state, side) -> (kind, entrance), 앞 움직임 기록
    print(os.path.basename(bag.rstrip('/')), f'기록 {len(recs)} 개')
    for r in recs:
        st, e = r.get('state'), r.get('event')
        if e == 'free_row' and st in LANES:
            rows[(st, SIDES[r['side']])] = (r['kind'], float(r['entrance']))
        if e not in TRIGGER:
            continue
        if last in MOVES and st in LANES:  # 엿보기 움직임이 끝난 때
            judge(ev, od, sensor_mount, r, rows, sizes, op)
        last = e


def judge(ev, od, sensor_mount, r, rows, sizes, op):
    """Print row_full of the rows found so far in this lane at record r."""
    st, t, pose = r['state'], float(r['t']), tuple(r['pose'])
    (p, u, end), robot = LANES[st], np.asarray(pose[:2], float)
    p, u = np.asarray(p, float), np.asarray(u, float)
    pts = points_at(ev, od, sensor_mount, t, pose)
    room = min(clear(pts, robot, u, op), float(u @ (np.array([end, p[1]]) - robot)))
    found = {s: v for (lane, s), v in rows.items() if lane == st}
    for side, (kind, dist) in sorted(found.items()):
        full = row_full(pts, p, u, robot, side, dist, sizes[kind], room)
        name = 'left' if side > 0 else 'right'
        print(
            f'  {t:.2f} {st:7s} {r["event"]:10s} x {pose[0]:.3f} {name:5s} {kind:4s} '
            f'입구 {dist:.3f} 남은 길 {room:.3f} -> {"full (건너뜀)" if full else "open (탐색)"}'
        )


def main():
    ap = argparse.ArgumentParser(description='녹화로 2b 라이다 줄 다 참 판단 다시 계산')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--perp', default='0.15,0.18', help='직각 칸 폭,깊이 m')
    ap.add_argument('--par', default='0.24,0.13', help='평행 칸 길이,폭 m')
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    a = ap.parse_args()
    sizes = {
        'perp': tuple(map(float, a.perp.split(','))),
        'par': tuple(map(float, a.par.split(','))),
    }
    for bag in a.bags:
        check(bag, sizes, a.laser_yaw)


if __name__ == '__main__':
    main()
