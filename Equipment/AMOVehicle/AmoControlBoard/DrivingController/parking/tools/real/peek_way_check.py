#!/usr/bin/env python3
"""tools/real/peek_way_check.py

실물 엿보기 회차에서 옆으로 옮기는 길 (peek_move) 이 왜 거절됐는지 녹화로 다시 계산함 (읽기만)

역할: 노드 기록 peek_way (reason no way) 는 계획 실패인지 라이다 점이 길에 걸렸는지 말해 주지 않는다. 그 순간
      노드가 본 것과 같은 입력으로 같은 계산 (lot_peek_moves.peek_move = lot_gentle.gentle +
      free_geom.body_hits) 을 다시 해서 둘 중 무엇인지, 걸린 점이 어디 (지도 좌표) 인지 보인다.
방법: bag 의 /lot_drive/debug (지도 자세 기록), /odom, /scan, /tf_static 을 읽음.
      - 기록 시각 t 의 odom 자세와 기록의 지도 자세로 odom -> 지도 변환을 만듦 (lot_base.to_map 과 같은 뜻)
      - 스캔 = t 전에 찍힌 마지막 장, 그 찍힌 시각의 odom 자세 + 라이다 장착 (tf + yaw 보정) + 근거리 보정
        (lot_guard.on_scan 과 같음) -> 지도 좌표 점
      - 따라가는 선 = 지도 차로 가운데 (ENTER y 1.135 -x 쪽, TO_EXIT y 0.37 +x 쪽) 로 근사 (노드는 본 화살표 선)
      - 기록마다 옆 거리 +shift, -shift, 0 (선 위) 으로 믿을 거리 앞 목표를 계획: 길 있음/없음, 기어 수, 길이,
        길에 걸린 점 수와 가장 먼저 걸린 길 자리·점 자리
      - 새 코드 (peek_cross 패치): far 앞에 길이 없으면 같은 옆 거리 far 넘어 가까운 자리 (노드의
        LotPeekMoves.near_join 그대로). 찾는 끝 = 차로 끝 (ENTER x 0.415, TO_EXIT x 1.70) - far
        로 근사 (노드는 라이다 빈 거리와 지도 한도 중 작은 것)
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/peek_way_check.py ~/bags/<녹화 폴더>
        [--state TO_EXIT]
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
from bag_decode import mount  # noqa: E402
from bag_msgs import dec_odom, dec_scan, dec_string, dec_tf  # noqa: E402
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.car_path import CarParams  # noqa: E402
from pinky_wall_parking_maneuver.free_geom import inside  # noqa: E402
from pinky_wall_parking_maneuver.lot_gentle import gentle  # noqa: E402
from pinky_wall_parking_maneuver.lot_peek_moves import LotPeekMoves  # noqa: E402
from pinky_wall_parking_maneuver.lot_route import at_speed, length  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,  # 자세 곱
    relative,  # 상대 자세
    scan_points,  # 스캔 -> 점
)
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402

LANES = {'ENTER': ((0.0, 1.135), (-1.0, 0.0)), 'TO_EXIT': ((0.0, 0.37), (1.0, 0.0))}
ENDS = {'ENTER': 0.415, 'TO_EXIT': 1.70}  # 차로 끝 x (지도, 근사)
FAR, SHIFT, CRUISE = 0.3548, 0.0686, 0.06  # 노드 값 (실물 믿을 거리, 옮김, 탐색 속도)
EVENTS = ('peek', 'peek_way', 'peek_dwell', 'peek_back', 'peek_start')


def load(bag):
    rec, odom, scans, tfs = [], [], [], []
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for topic, _, d in read_mcap(
            f, {'/lot_drive/debug', '/odom', '/scan', '/tf_static'}
        ):
            if topic == '/lot_drive/debug':
                rec.append(json.loads(dec_string(d)))
            elif topic == '/odom':
                odom.append(dec_odom(d))
            elif topic == '/scan':
                scans.append(dec_scan(d))
            else:
                tfs += dec_tf(d)
    odom.sort()
    scans.sort(key=lambda s: s[0])
    return rec, np.array(odom), scans, tfs


def odom_at(od, t):
    yaw = np.unwrap(od[:, 3])
    return (
        float(np.interp(t, od[:, 0], od[:, 1])),
        float(np.interp(t, od[:, 0], od[:, 2])),
        float(np.interp(t, od[:, 0], yaw)),
    )


def map_points(r, od, scans, lidar):
    """Return the lidar points (Nx2, map) of the last scan before record r."""
    t = r['t']
    to_map = compose(tuple(r['pose']), relative(odom_at(od, t), (0.0, 0.0, 0.0)))
    s = [x for x in scans if x[0] <= t][-1]
    st, _, a0, da, rmin, rmax, rng = s
    msg = SimpleNamespace(ranges=rng, angle_min=a0, angle_increment=da)
    msg.range_min, msg.range_max = rmin, rmax
    pts = scan_points(msg, compose(odom_at(od, st), lidar), REAL_NEAR)
    c, sn = math.cos(to_map[2]), math.sin(to_map[2])
    xy = np.c_[c * pts[:, 0] - sn * pts[:, 1], sn * pts[:, 0] + c * pts[:, 1]]
    return xy + to_map[:2], t - st


def try_move(robot, p, u, off, pts, cp, op):
    r, left = np.asarray(robot[:2]), np.array([-u[1], u[0]])
    q = p + u * (float(u @ (r - p)) + FAR) + left * off
    goal = (float(q[0]), float(q[1]), float(math.atan2(u[1], u[0])))
    gears = gentle(robot, goal, cp)
    if not gears:
        return 'plan none'
    own = inside(pts, gears[0][0][0], op)
    rest = pts[~own]
    for g, _ in gears:
        for pose in g:
            hit = inside(rest, pose, op)
            if hit.any():
                k = rest[hit]
                return (
                    f'HIT {len(gears)} gear {length(gears):.3f} m, at path '
                    f'({pose[0]:.3f}, {pose[1]:.3f}) pts {int(hit.sum())} first '
                    f'({k[0][0]:.3f}, {k[0][1]:.3f}) own {int(own.sum())}'
                )
    return f'ok {len(gears)} gear {length(gears):.3f} m own {int(own.sum())}'


def new_move(robot, p, u, off, pts, cp, op, end):
    """Return the new code move: the far goal, else the nearest reachable beyond far."""
    old = try_move(robot, p, u, off, pts, cp, op)
    if old.startswith('ok'):
        return 'same'
    eye = SimpleNamespace(points=pts, op=op, free_slow=lambda: cp)
    side_p = p + np.array([-u[1], u[0]]) * off
    room = abs(end - robot[0]) - FAR
    best = LotPeekMoves.near_join(eye, robot, side_p, u, room, FAR)
    if best is None:
        return 'no way'
    ahead = float(u @ (np.asarray(best[1][:2]) - np.asarray(robot[:2])))
    return f'ok {len(best[0])} gear {length(best[0]):.3f} m, ahead {ahead:.4f}'


def main():
    ap = argparse.ArgumentParser(description='엿보기 옆 옮김 거절 이유 다시 계산')
    ap.add_argument('bag')
    ap.add_argument('--state', default='', help='ENTER 또는 TO_EXIT (없으면 둘 다)')
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    a = ap.parse_args()
    rec, od, scans, tfs = load(a.bag)
    lid = mount(tfs, scans[0][1])
    lidar = (lid[0], lid[1], lid[2] + math.radians(a.laser_yaw))
    cp, op = at_speed(CarParams(), CRUISE), ObsParams()
    print(f'[way] 기록 {len(rec)}, odom {len(od)}, 스캔 {len(scans)}, 라이다 {lidar}')
    for r in rec:
        st = r.get('state')
        if st not in LANES or a.state not in ('', st) or r.get('event') not in EVENTS:
            continue
        p, u = (np.asarray(v, float) for v in LANES[st])
        pts, age = map_points(r, od, scans, lidar)
        pose = [round(v, 4) for v in r['pose']]
        print(
            f'{r["t"] - rec[0]["t"]:7.2f}s {st} {r["event"]:10s} {pose} '
            f'스캔 {age:.2f} s 전'
        )
        for off in (SHIFT, -SHIFT, 0.0):
            old = try_move(r['pose'], p, u, off, pts, cp, op)
            new = new_move(r['pose'], p, u, off, pts, cp, op, ENDS[st])
            print(f'    옆 {off:+.4f}: {old} | 새 코드 {new}')


if __name__ == '__main__':
    main()
