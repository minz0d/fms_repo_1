#!/usr/bin/env python3
"""tools/real/search_eval.py

저장된 실물 bag 으로 칸 찾기 두 방식 (표준 / 잰 값만) 을 같은 입력으로 비교 (매번 같은 결과)

역할: bag 마다 탐색 구간 (원래 CRUISE ~ 원래 STOP/FAIL) 의 라이다·카메라를 탐색 노드 (slot_search_node) 와 같은
      계산으로 순서대로 처리해, 칸 크기 방식 standard (표준 칸 크기 FusionParams 기준) 와 measured (size_free, 잰
      값 + 본 나눔 선 기억) 가 칸을 확정하는지, 어디서 (출발 뒤 몇 s, 로봇 몇 mm), 어떤 칸 (출발 기준 중심, 길이, 폭, 변 출처)
      인지 표로 낸다.
방법: docs/search_eval.md 참고.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/search_eval.py ~/bags/20261207_1445_AC_B_r_1
      ~/bags/20261207_1624_AC_B_r_2
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
import time  # 파일 이름
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from bag_msgs import dec_image  # noqa: E402
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import (  # noqa: E402
    compose,  # noqa: E402
    relative,  # noqa: E402
    scan_points,  # noqa: E402
)
from pinky_wall_parking_maneuver.search_core import SearchCore  # noqa: E402
from pinky_wall_parking_maneuver.search_guard import clearance  # noqa: E402
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402
from search_eval_args import KEYS, parser, save_csv  # noqa: E402  인자, 표
from search_snap import snap_image  # noqa: E402  장면 그림
from search_trace import trace_text  # noqa: E402  장마다 한 줄

PERIOD, MIN_SCANS, MAX_DIST = 0.2, 3, 1.0  # 노드 기본값 (max_dist 는 실물 launch)


def run(ev, tfs, cam, free, laser_yaw, over=None, trace=False, snap=None, **kw):
    """Return a result dict of one search over the bag (see the module docstring);
    kw: each(core, rgb, odom) = called after every processed image, p = search
    parameters to change (DEFAULTS keys, e.g. line_model).
    """
    each = kw.get('each')
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])
    cruise = next(t for t, s in ev['search'] if s == 'CRUISE')
    stop = next(
        (t for t, s in ev['search'] if t > cruise and s in ('STOP', 'FAIL', 'END')),
        od[-1, 0],
    )

    def pose(t):
        return tuple(float(np.interp(t, od[:, 0], od[:, i])) for i in (1, 2, 3))

    start, op = pose(cruise), ObsParams()
    fp = FusionParams(size_free=free, **(over or {}))  # 칸 규격 (--fp 로 바꾼 값)
    p = {**DEFAULTS, 'camera_file': cam, **kw.get('p', {})}
    core = SearchCore(p, fp, op)  # 노드와 같은 계산
    mounts, img_t, snap_t = {}, -1e9, -1e9
    events = sorted(
        [(t, 0, s) for t, s in ev['scan']] + [(t, 1, d) for t, d in ev['img']],
        key=lambda q: q[:2],
    )
    out = {'result': 'NONE', 'orig_stop_s': round(stop - cruise, 1), 'start': start}
    for t, kind, data in events:
        if t < cruise:
            continue
        if t > stop + 0.5:
            break
        if kind == 0:
            st, fr, a0, da, rmin, rmax, r = data
            if fr not in mounts:
                m = mount(tfs, fr)
                mounts[fr] = (m[0], m[1], m[2] + math.radians(laser_yaw))
            robot = relative(start, pose(st))
            sensor = compose(robot, mounts[fr])
            msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
            msg.range_min, msg.range_max = rmin, rmax
            # 노드 near_correction (실물 launch)
            pts = scan_points(msg, sensor, REAL_NEAR)
            hit = core.scan(pts, robot, sensor[:2])  # 노드라면 hit 에서 정지 + FAIL
            gap = clearance(pts, robot, op, 1)  # 앞 / 칸 쪽 옆 가장 가까운 점
            if gap * 1000 < out.get('min_gap_mm', math.inf):
                out['min_gap_mm'] = round(gap * 1000)
            if hit and 'guard' not in out:
                out['guard'] = f'{t - cruise:.1f} s: {hit}'
            continue
        if core.scans < MIN_SCANS or t - img_t < PERIOD:
            continue
        img_t = t
        st, jpg = dec_image(data)
        bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        odom = relative(start, pose(st))
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        done = core.image(rgb, odom, t)
        if each:
            each(core, rgb, odom)
        if core.lane.note:
            out['lane_note'] = (
                out.get('lane_note', '') + f' | {t - cruise:.1f} s {core.lane.note}'
            ).strip(' |')
        here = {**out, 't_s': round(t - cruise, 1), 'robot_x_mm': round(odom[0] * 1000)}
        # 차선을 못 본 채 lane_lost 넘게 감
        if core.end and core.end.startswith('lane lost'):
            return {**here, 'result': 'FAIL', 'src': 'lane lost'}
        cands, hits = core.cands, core.hits
        if snap and (cands or t - snap_t >= 1.0):  # 그림: 후보가 있는 장 + 1 s 마다
            snap_t = t
            snap_image(
                os.path.join(snap, f't{t - cruise:05.1f}.png'),
                bgr,
                core.boxes,
                core.map,
                core.raw,
                core.lines,
                core.occ,
                cands,
                odom,
                core.fp,
                op,
                f'{t - cruise:.1f} s  cand {len(cands)}  hits {len(hits)}',
            )
        if trace:
            print(f'[trace] {t - cruise:5.1f} s {trace_text(core, odom)}', flush=True)
        if done:
            best = hits[-1]
            return {
                **here,
                'result': 'DONE',
                'slot_x_mm': round(np.mean([h.cx for h in hits]) * 1000),
                'slot_y_mm': round(np.mean([h.cy for h in hits]) * 1000),
                'length_mm': round(np.mean([h.length for h in hits]) * 1000),
                'width_mm': round(np.mean([h.width for h in hits]) * 1000),
                'src': f'near {best.src["near"]} far {best.src["far"]} curb '
                f'{best.src["curb"]}',
            }
        if core.end or math.hypot(odom[0], odom[1]) > MAX_DIST:
            return {
                **here,
                'result': 'FAIL',
                'src': 'row end' if core.end else 'max_dist',
            }
    return {**out, 'hits': len(core.hits)}


def main():
    a = parser().parse_args()
    over = {k: float(v) for k, v in (q.split('=') for q in a.fp)}
    repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    cam = a.camera or os.path.join(
        repo, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml'
    )
    rows = []
    for b in a.bags:
        b = os.path.expanduser(b).rstrip('/')
        print(f'[eval] 읽는 중: {b}', flush=True)
        ev, tfs = load(b)
        if not any(s == 'CRUISE' for _, s in ev['search']):
            print('[eval]   탐색 시작 (CRUISE) 없음: 건너뜀', flush=True)
            continue
        for mode in a.modes.split(','):
            sdir = os.path.join(b, 'snap') if a.snap else None
            if sdir:
                os.makedirs(sdir, exist_ok=True)
            r = {
                'bag': os.path.basename(b),
                'mode': mode,
                **run(
                    ev, tfs, cam, mode == 'measured', a.laser_yaw, over, a.trace, sdir
                ),
            }
            rows.append(r)
            print(
                '[eval]   ' + ' '.join(f'{k} {r[k]}' for k in KEYS[1:] if k in r),
                flush=True,
            )
    out = os.path.join(
        os.path.dirname(os.path.expanduser(a.bags[0]).rstrip('/')),
        time.strftime('search_eval_%Y%m%d_%H%M.csv'),
    )
    save_csv(out, KEYS, rows)
    print(f'[eval] 저장: {out}')


if __name__ == '__main__':
    main()
