#!/usr/bin/env python3
"""tools/real/perp_eval.py

저장된 실물 bag 으로 직각 칸 탐색 (3b) 을 노드와 같은 계산으로 다시 돌려 장마다 판단 근거를 보기

역할: perp_search/debug 를 녹화하지 않은 주행도 볼 수 있게, bag 의 odom·스캔·영상을 perp_search_node 와 같은
      순서 (스캔마다 core.scan, 0.2 s 마다 영상 core.image) 로 PerpSearchCore 에 넣는다. 탐색 시작 =
      lot_drive/debug 의 search_start 기록 (시각, 지도 자세). 바뀐 장만 한 줄: 시각, 로봇 지도 자세 (odom 기준),
      선 수, 후보·빈 칸 수, 칸 쪽 나눔 선 (지도 x, 입구 끝까지 카메라로 잰 옆 거리 mm), 입구 선 (지도 y, dir =
      탐색 길 방향에서 벗어난 각 deg: 탐색 주행이 이 방향을 따라감).
      --png 면 끝의 선 지도·라이다 물체·로봇 길을 지도 좌표 그림으로 (회색 = 지도의 나눔 선).
      --all 이면 확정 (DONE) 뒤에도 주차가 끝날 때 (lot_drive 의 parked) 까지 노드처럼 가까이서 다시 재어
      (core.refine) near = 칸의 두 나눔 선마다 가장 가까이서 본 장의 값 (지도 x@본 거리 mm), fix_x = 고친 칸
      중심 (지도 x) 을 찍고, 기어가 바뀐 장 (cmd_vel 속도 부호) 에서 주차 노드처럼 판단한 줄 (다시 잰 칸이 지금
      칸에서 몇 mm, 기어 끝 판정 값을 넘으면 다시 계획 = 그 칸으로 바꿈) 을 찍는다 (끝에 나눔 선 목록, 로봇 끝).
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      python3 tools/real/perp_eval.py <bag> --row N [--png 그림] [--all]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기, 그림
import numpy as np  # 배열

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from bag_decode import latest, load, mount, perp_start  # noqa: E402
from bag_draw import perp_map  # noqa: E402
from bag_msgs import dec_image  # noqa: E402
from pinky_wall_parking_maneuver.car_path import CarParams  # noqa: E402
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # noqa: E402
from pinky_wall_parking_maneuver.lot_map import load_lot  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.perp_find import dividers  # noqa: E402
from pinky_wall_parking_maneuver.perp_search_core import PerpSearchCore  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,
    relative,
    scan_points,
)
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
CAM = os.path.join(REPO, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
MAP = os.path.join(REPO, 'src/pinky_wall_parking_sim/config/lot_v28_map.yaml')
PERIOD, MIN_SCANS, SIZE = 0.2, 3, (0.18, 0.15)  # perp_search_node 기본값
SIDE = {'N': -1, 'P': 1}  # lot_drive 로그의 side (줄 선택 룰 rows N,PAR,P)


def to_map(m0, p):
    """Map (x, y) of a search-frame point p (search start = map pose m0)."""
    q = compose(m0, (p[0], p[1], 0.0))
    return q[0], q[1]


def row_text(core, robot, m0, side):
    """One line: robot map pose, lines, candidates, dividers (map x, camera gap)."""
    rx, ry = to_map(m0, robot)
    rq = -side * robot[1]  # 로봇의 칸 쪽 거리 (탐색 기준)
    divs = [
        f'{to_map(m0, (x, -side * q0))[0]:.3f}:{(q0 - rq) * 1000:.0f}'
        for x, q0, _ in dividers(core.lines, side, core.fp)
    ]
    ent = core.entrance
    ent = ent and f'{to_map(m0, ent)[1]:.3f} dir {math.degrees(ent[2]):+.1f}'
    return (
        f'map {rx:.3f} {ry:.4f} {math.degrees(m0[2] + robot[2]):6.1f}deg '
        f'lines {len(core.lines)} cands {len(core.cands)} free '
        f'{sum(c.free for c in core.cands)} hits {len(core.hits)} '
        f'divs(x:gap mm) {" ".join(divs) or "-"} entrance_y {ent}'
    )


def fix_text(core, fix, m0):
    """Text of the slot measured again: each divider's closest view (map x@mm ahead)
    and the center (map x).
    """
    near = [
        '-' if x is None else f'{to_map(m0, (x, 0.0))[0]:.3f}@{d * 1000:.0f}'
        for x, d in zip(core.last['near'], core.last['ahead'], strict=True)
    ]
    cx = '-' if fix is None else f'{to_map(m0, fix)[0]:.3f}'
    return f' near {near[0]} / {near[1]} fix_x {cx}'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--row', default='N')
    ap.add_argument('--laser-yaw', type=float, default=-2.2)  # 실물 핑키 (lot_real)
    ap.add_argument('--png', default='')
    ap.add_argument('--all', action='store_true')  # 확정 뒤 주차 끝까지 계속
    ap.add_argument('--last', action='store_true')  # 마지막 직각 탐색 (2b: N 뒤 P)
    a = ap.parse_args()
    bag = os.path.expanduser(a.bag).rstrip('/')
    t0, m0, t_end = perp_start(bag, a.last)
    ev, tfs = load(bag)
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])

    def pose(t):
        return tuple(float(np.interp(t, od[:, 0], od[:, i])) for i in (1, 2, 3))

    side, start = SIDE[a.row], pose(t0)
    p = {**DEFAULTS, 'camera_file': CAM, 'slot_side': side}
    core = PerpSearchCore(p, FusionParams(), ObsParams(), SIZE)
    print(
        f'[perp] 시작 지도 자세 {m0}, side {side:+d}, 나눔 선 = 지도 x:입구 끝까지 mm'
    )
    events = sorted(
        [(t, 0, s) for t, s in ev['scan']] + [(t, 1, d) for t, d in ev['img']],
        key=lambda q: q[:2],
    )
    mounts, img_t, last, track, found = {}, -1e9, None, [], None
    drive = [(tc, v) for tc, (v, _) in ev['cmd'] if v]  # 달린 명령 (기어 방향)
    gear, slot_x, tol = 1.0, None, CarParams().goal_tol  # 탐색 = 전진, 지금 칸, 판정 값
    for t, kind, data in events:
        if t < t0:
            continue
        if t > t_end:  # 주차 끝 (그 뒤엔 로봇을 들어 옮길 수 있음)
            break
        if kind == 0 and found:  # 노드도 확정 뒤에는 스캔을 넣지 않음
            continue
        if kind == 0:
            st, fr, a0, da, rmin, rmax, r = data
            if fr not in mounts:
                m = mount(tfs, fr)
                mounts[fr] = (m[0], m[1], m[2] + math.radians(a.laser_yaw))
            robot = relative(start, pose(st))
            sensor = compose(robot, mounts[fr])
            msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
            msg.range_min, msg.range_max = rmin, rmax
            core.scan(scan_points(msg, sensor, REAL_NEAR), robot, sensor[:2])
            continue
        if core.scans < MIN_SCANS or t - img_t < PERIOD:
            continue
        img_t = t
        st, jpg = dec_image(data)
        bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        robot = relative(start, pose(st))
        track.append(robot)
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        if found:  # 확정 뒤: 노드처럼 다시 잼 (선 목록은 기록용으로 새로 읽음)
            fix, done = core.refine(rgb, robot), False
            core.lines = core.map.lines()
            text = row_text(core, robot, m0, side) + fix_text(core, fix, m0)
            was, gear = gear, math.copysign(1.0, latest(drive, t)[0] or gear)
            if gear != was and fix:  # 기어 바뀜: 주차 노드 (perp_steps.refit) 의 판단
                move = abs(fix[0] - slot_x)
                print(
                    f'[perp] {t - t0:5.1f} s 기어 바뀜 ({was:+.0f} -> {gear:+.0f}): 다시 '
                    f'잰 칸 {move * 1000:.1f} mm {"다시 계획" if move > tol else "그대로"}'
                )
                slot_x = fix[0] if move > tol else slot_x
        else:
            done = core.image(rgb, robot, t)
            text = row_text(core, robot, m0, side)
        key = text.split('lines')[1]
        if key != last or (done and not found):
            print(f'[perp] {t - t0:5.1f} s {text}', flush=True)
            last = key
        if done and not found:
            g, h = core.goal()[0], core.hits[-1]
            slot_x = g[0]
            found = [round(to_map(m0, (x, 0.0))[0], 3) for x in (h.x0, h.x1)]
            print(
                f'[perp] DONE 칸 지도 {to_map(m0, g)}, 나눔 선 지도 x '
                f'{found[0]:.3f} / {found[1]:.3f}{" (앞의 것은 채움)" if h.one else ""}',
                flush=True,
            )
            if not a.all:
                break
    if a.all:
        for x, q0, q1 in dividers(core.lines, side, core.fp):
            e0, e1 = to_map(m0, (x, -side * q0)), to_map(m0, (x, -side * q1))
            print(f'[perp] 끝 나눔 선 지도 x {e0[0]:.3f}, y {e0[1]:.3f} ~ {e1[1]:.3f}')
        rx, ry = to_map(m0, track[-1])
        print(f'[perp] 로봇 끝 자리 지도 ({rx:.3f}, {ry:.3f}), 확정한 칸 선 {found}')
    if a.png:
        divs, cells = load_lot(MAP).perp[a.row].divs, core.track.occupied()
        perp_map(a.png, core.lines, cells, track, m0, divs)
        print(f'[perp] 그림: {a.png}')


if __name__ == '__main__':
    main()
