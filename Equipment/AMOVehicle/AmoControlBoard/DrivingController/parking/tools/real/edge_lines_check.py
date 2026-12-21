#!/usr/bin/env python3
"""tools/real/edge_lines_check.py

엿보기 회차에서 본 바닥 선이 라이다 물체 가림 영역에 얼마나 붙어 있는지 봄 (읽기만)

역할: 물체가 바닥에 닿는 모서리가 선으로 잡혀 줄 판단에 섞이는지 가린다 (12-17 final_B_x2_5: 위 왼쪽
      판단이 두 무리로 갈려 N 줄 미확정, 앞 무리 = 빨강·초록 물체 바닥 모서리).
방법: bag 의 /scan, /odom 으로 노드처럼 물체 격자를 쌓고 (occ_lines_check 와 같음), 선 기록
      (/lot_arrow/lines) 과 같은 장의 영상을 노드 설정 (밝은 띠, 가림 있음) 으로 다시 풂.
      - 선마다: 선 위 점들에서 가장 가까운 가림 칸까지 거리의 중간값 (mm, 위에서 본 격자)
      - 줄 판단 (free_rows.row_marks, 본 화살표 선 기준) 을 두 가지로: 모든 선 / 가림에 --near 안으로
        붙은 선을 뺀 선. 끝에 쪽별 모음과 확정 (6 장 5 mm) 비교
      - --save 폴더: 가림 (빨강), 남긴 선 (보라), 붙은 선 (노랑) 을 그린 영상
      주의: 노드는 영상을 풀 때까지 온 스캔을 쓰고 여기는 찍힌 시각까지만 씀 (조금 다를 수 있음).
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/edge_lines_check.py ~/bags/<녹화>
        [--state ENTER] [--save 폴더]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from dataclasses import replace  # 선 뽑기 값 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기, 거리 변환
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from bag_msgs import dec_image  # noqa: E402
from occ_lines_check import CAM, pose_at, scan_pts  # noqa: E402
from peek_lanes import arrow_lanes  # noqa: E402
from peek_rows_check import (  # noqa: E402
    GATE,
    LANES,
    NAMES,
    OFFSET,
    TOL,
    K,
    records,
    state_at,
    states,
)
from pinky_wall_parking_maneuver.free_rows import row_found, row_marks  # noqa: E402
from pinky_wall_parking_maneuver.occupancy import LidarView  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import compose, relative  # noqa: E402
from pinky_wall_parking_vision.arrow_find import ArrowEye  # noqa: E402
from pinky_wall_parking_vision.line_slot import occluder_mask, top_view  # noqa: E402

STEPS = 21  # 선 위에서 거리를 재는 점 수


def gaps(seen, occ, eye):
    """Return the median distance (m) from each seen line to the nearest hidden
    cell of the top view (inf when nothing is hidden).
    """
    lp = eye.lp
    cars = top_view(occ, eye.cam, lp) > 0
    if not cars.any():
        return [math.inf] * len(seen)
    dist = cv2.distanceTransform((~cars).astype(np.uint8), cv2.DIST_L2, 3) * lp.res
    out = []
    for a, b, _ in seen:
        pts = np.linspace(a, b, STEPS)
        r = np.clip(((pts[:, 1] + lp.side) / lp.res).astype(int), 0, dist.shape[0] - 1)
        c = np.clip((pts[:, 0] / lp.res).astype(int), 0, dist.shape[1] - 1)
        out.append(float(np.median(dist[r, c])))
    return out


def draw(path, rgb, occ, seen, gap, near, eye, text):
    """Save the image with the hidden area (red) and lines (yellow = at an object)."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    bgr[occ > 0] = (0.5 * bgr[occ > 0] + (0, 0, 127)).astype(np.uint8)
    for (a, b, _), g in zip(seen, gap, strict=True):
        px, ok = eye.cam.pixel(np.array([a, b]))
        if ok.all():
            pa, pb = (tuple(int(v) for v in q) for q in px)
            cv2.line(bgr, pa, pb, (0, 255, 255) if g <= near else (255, 0, 255), 2)
    cv2.putText(bgr, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    cv2.imwrite(path, bgr)


def to_map(seen, robot, start, odom0):
    """Return the lines of one image (robot frame) as map segments for row_marks."""
    segs = []
    for a, b, real in seen:
        q = [
            compose(start, relative(odom0, compose(robot, (*p, 0.0))))[:2]
            for p in (a, b)
        ]
        segs.append((q[0], q[1], tuple(bool(e) for e in real)))
    return segs


def main():
    ap = argparse.ArgumentParser(description='본 선이 물체 가림에 붙었는지')
    ap.add_argument('bag')
    ap.add_argument('--state', default='ENTER', help='볼 차로 (ENTER / TO_EXIT)')
    ap.add_argument('--near', type=float, default=0.010, help='붙었다고 볼 거리 m')
    ap.add_argument('--camera', default=CAM)
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    ap.add_argument('--save', default='', help='그림 폴더')
    a = ap.parse_args()
    debug, lines = (
        records(a.bag, '/lot_drive/debug'),
        records(a.bag, '/lot_arrow/lines'),
    )
    first = next((r for r in debug if r.get('event') == 'free_start'), debug[0])
    start = tuple(first['pose'])
    odom0 = tuple(
        ([r for r in lines if r['t'] <= first['t']] or lines[:1])[-1]['robot']
    )
    rows, lanes = states(debug), arrow_lanes(debug, LANES)
    want = {round(r['t'], 3): r for r in lines if state_at(rows, r['t']) == a.state}
    p, u = (np.asarray(v, float) for v in lanes[a.state])
    ev, tfs = load(a.bag)
    od = np.array(ev['odom'], float)
    od[:, 3] = np.unwrap(od[:, 3])
    eye, mounts, view = ArrowEye(a.camera, 0.005), {}, LidarView()
    eye.xp = replace(eye.xp, polarity='bright')  # 노드 (엿보기) 와 같음
    items = [(m[0], 's', m) for _, m in ev['scan']]
    items += [(dec_image(d)[0], 'i', d) for _, d in ev['img']]
    items.sort(key=lambda v: v[0])
    os.makedirs(a.save, exist_ok=True) if a.save else None
    print(f'[edge] {a.state} 선 기록 {len(want)} 장, 붙음 기준 {a.near * 1000:.0f} mm')
    marks = {'all': {}, 'kept': {}}
    for t, kind, x in items:
        if kind == 's':
            if x[1] not in mounts:
                m = mount(tfs, x[1])
                mounts[x[1]] = (m[0], m[1], m[2] + math.radians(a.laser_yaw))
            sensor = compose(pose_at(od, t), mounts[x[1]])
            view.update(scan_pts(x, sensor), sensor[:2])
            continue
        r = want.get(round(t, 3))
        if r is None:
            continue
        bgr = cv2.imdecode(np.frombuffer(dec_image(x)[1], np.uint8), cv2.IMREAD_COLOR)
        rgb, robot = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), tuple(r['robot'])
        boxes = view.occluders(robot)
        occ = occluder_mask(boxes, eye.cam, eye.lp)
        seen = eye.look(rgb, boxes)[1]
        gap = gaps(seen, occ, eye)
        kept = [s for s, g in zip(seen, gap, strict=True) if g > a.near]
        got = {
            'all': row_marks(
                to_map(seen, robot, start, odom0), p, u, OFFSET, GATE, TOL
            ),
            'kept': row_marks(
                to_map(kept, robot, start, odom0), p, u, OFFSET, GATE, TOL
            ),
        }
        for k, g in got.items():
            for s, m in g.items():
                marks[k].setdefault(s, []).append(m)
        if not (got['all'] or got['kept']):
            continue
        pose = compose(start, relative(odom0, robot))
        mm = sorted(round(g * 1000) for g in gap if g < math.inf)
        show = {
            k: {NAMES[s]: (m[0], round(m[1], 3)) for s, m in g.items()}
            for k, g in got.items()
        }
        head = f'{t - first["t"]:6.2f}s x {pose[0]:.3f}'
        print(
            f'{head} 선 {len(seen)} (노드 {len(r["lines"])}) 가림까지 mm {mm} | '
            f'모두 {show["all"]} | 뺀 뒤 {show["kept"]}'
        )
        if a.save:
            name = os.path.join(a.save, f'{t - first["t"]:06.2f}.jpg')
            draw(name, rgb, occ, seen, gap, a.near, eye, head)
    print('[edge] 쪽별 모음 -> 확정 (6 장 5 mm): 모든 선 / 붙은 선 뺀 뒤')
    for k, name in (('all', '모든 선'), ('kept', '뺀 뒤 ')):
        for s, ms in sorted(marks[k].items()):
            firsts = (row_found(ms[:i], K, TOL) for i in range(1, len(ms) + 1))
            vals = [(kind, round(d, 3)) for kind, d in ms]
            print(
                f'  {name} {NAMES[s]}: {len(ms)} 장 {vals[:14]} '
                f'-> {next((g for g in firsts if g), None)}'
            )


if __name__ == '__main__':
    main()
