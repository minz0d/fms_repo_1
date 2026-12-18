#!/usr/bin/env python3
"""tools/real/occ_lines_check.py

lot_arrow 노드의 라이다 가림 (LidarView -> occluders -> ArrowEye.look) 을 녹화로
다시 만들어 바닥 선 수를 비교 (읽기만)

역할: 물체가 칸을 채운 배치 (12-16 final_P5_x2_1) 에서 노드가 아래 차로 선을 0 개 기록한 이유를 가린다.
방법: bag 의 /scan, /odom, /tf_static, /camera/image_raw/compressed 를 시각 순서로 노드처럼 처리.
      - 스캔: 찍힌 시각 odom 자세 + 장착 자세 (laser yaw 보정) 로 점 -> LidarView.update (노드와 같음, 쌓기만)
      - 영상 (--from ~ --to, 녹화 시각 s): 같은 영상을 세 가지로 풂
        all = 노드와 같음 (처음부터 쌓은 격자), recent = 최근 --recent 초 스캔만 쌓은 격자, none = 가림 없음
      - 장마다 선 수와 진짜 끝 수, 앞쪽 가림 격자 수. --save 폴더: all 가림 영역 (빨강) 을 그린 영상
      - --boxes N: 장마다 영상 아래 반 (가까운 바닥) 을 가장 많이 덮는 all 상자 N 개 (로봇 기준 자리)
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/occ_lines_check.py ~/bags/<녹화>
        --from T0 --to T1 [--save 폴더]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로
from collections import deque  # 최근 스캔
from types import SimpleNamespace  # 스캔 메시지 꼴

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from bag_msgs import dec_image  # noqa: E402
from pinky_wall_parking_maneuver.occupancy import LidarView  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import compose, scan_points  # noqa: E402
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # noqa: E402
from pinky_wall_parking_vision.arrow_find import ArrowEye  # noqa: E402
from pinky_wall_parking_vision.line_slot import occluder_mask  # noqa: E402

CAM = 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml'  # robot pinky1 카메라


def pose_at(od, t):
    return tuple(float(np.interp(t, od[:, 0], od[:, i])) for i in (1, 2, 3))


def scan_pts(m, sensor):
    st, fr, a0, da, rmin, rmax, r = m
    msg = SimpleNamespace(ranges=r, angle_min=a0, angle_increment=da)
    msg.range_min, msg.range_max = rmin, rmax
    return scan_points(msg, sensor, REAL_NEAR)


def count(lines):
    return len(lines), sum(sum(real) for _, _, real in lines)


def show_boxes(boxes, eye, n):
    """Print the n boxes that cover the most floor pixels in the lower image half."""
    rows = eye.cam.size[1] // 2  # 아래 반 = 가까운 바닥
    got = []
    for b in boxes:
        px = int((occluder_mask([b], eye.cam, eye.lp)[rows:] > 0).sum())
        if px:
            got.append((px, b[0], b[1]))
    for px, x, y in sorted(got, reverse=True)[:n]:
        print(f'    상자 앞 {x:.3f} 왼쪽 {y:+.3f} m | 아래 반 덮은 픽셀 {px}')


def main():
    ap = argparse.ArgumentParser(description='녹화로 lot_arrow 라이다 가림 다시 만들기')
    ap.add_argument('bag')
    ap.add_argument('--from', dest='t0', type=float, required=True, help='녹화 시각 s')
    ap.add_argument('--to', dest='t1', type=float, required=True)
    ap.add_argument('--recent', type=float, default=1.0, help='recent 격자 스캔 초')
    ap.add_argument('--every', type=float, default=0.5, help='영상 간격 s')
    ap.add_argument('--camera', default=CAM)
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    ap.add_argument('--save', default='', help='가림 그림 폴더')
    ap.add_argument(
        '--boxes', type=int, default=0, help='장마다 바닥 덮는 상자 N 개 출력'
    )
    a = ap.parse_args()
    ev, tfs = load(a.bag)
    od = np.array(ev['odom'], float)
    od[:, 3] = np.unwrap(od[:, 3])
    eye, mounts = ArrowEye(a.camera, 0.005), {}
    full, recent, last = LidarView(), deque(), -1e9
    items = [(m[0], 's', m) for _, m in ev['scan']] + [
        (None, 'i', d) for _, d in ev['img']
    ]
    items = [  # 영상 시각은 풀어야 앎
        (dec_image(x)[0], k, x) if k == 'i' else (t, k, x) for t, k, x in items
    ]
    items.sort(key=lambda v: v[0])
    if a.save:
        os.makedirs(a.save, exist_ok=True)
    print('t  x y yaw | 가림 격자 all / recent | 선 (끝) all / recent / none')
    for t, kind, x in items:
        if kind == 's':
            fr = x[1]
            if fr not in mounts:
                m = mount(tfs, fr)
                mounts[fr] = (m[0], m[1], m[2] + math.radians(a.laser_yaw))
            sensor = compose(pose_at(od, t), mounts[fr])
            pts = scan_pts(x, sensor)
            full.update(pts, sensor[:2])
            recent.append((t, pts, sensor[:2]))
            while recent and recent[0][0] < t - a.recent:
                recent.popleft()
            continue
        if not a.t0 <= t <= a.t1 or t - last < a.every:
            continue
        last = t
        rgb = cv2.cvtColor(
            cv2.imdecode(np.frombuffer(dec_image(x)[1], np.uint8), cv2.IMREAD_COLOR),
            cv2.COLOR_BGR2RGB,
        )
        robot = pose_at(od, t)
        near = LidarView()
        for _, pts, s in recent:
            near.update(pts, s)
        boxes = {'all': full.occluders(robot), 'recent': near.occluders(robot)}
        got = {k: count(eye.look(rgb, b)[1]) for k, b in boxes.items()}
        got['none'] = count(eye.look(rgb, None)[1])
        print(
            f'{t:.1f} {robot[0]:.3f} {robot[1]:.3f} {math.degrees(robot[2]):6.1f} | '
            f'{len(boxes["all"])} / {len(boxes["recent"])} | '
            + ' / '.join(f'{n} ({e})' for n, e in got.values())
        )
        if a.boxes:
            show_boxes(boxes['all'], eye, a.boxes)
        if a.save:
            occ = occluder_mask(boxes['all'], eye.cam, eye.lp)
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            bgr[occ > 0] = (0.5 * bgr[occ > 0] + (0, 0, 127)).astype(np.uint8)
            cv2.imwrite(os.path.join(a.save, f'{t:.1f}.jpg'), bgr)


if __name__ == '__main__':
    main()
