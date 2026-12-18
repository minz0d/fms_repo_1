#!/usr/bin/env python3
"""tools/check/cam_check.py - 카메라 보정 실측: 세워 둔 로봇의 영상으로 잰 선까지 거리를 자로 잰 값과 비교

역할: 로봇을 차선 옆에 세워 두고 녹화한 bag 의 영상을 탐색과 같은 계산 (LineMap, 보정 파일 카메라) 으로 바닥 지도에 쌓아
      1. 차선 흰 선의 로봇 쪽 가장자리까지 옆 거리를 앞쪽 여러 거리 (로봇 중심에서 앞으로 160 ~ 440 mm) 에서,
      2. 가장 가까운 나눔 선의 로봇 쪽 가장자리까지 앞 거리를
      재고, 자로 잰 세 값 (그림 board/cam_check_points_2026-12-08.png) 으로 계산한 값과 나란히 낸다.
      자 값 -> 기대값: 옆 거리 (x) = [2] + 차체 반폭 + ([2] - [3]) / 76 x  (x = 바퀴 축에서 앞으로, mm. 76 =
                       뒤 끝까지) 앞 거리 = [1] (차체 앞 끝 기준)
      카메라 값이 모든 거리에서 같은 비율로 짧으면 높이·눈금, 멀수록 더 어긋나면 기울기·좌우 방향 쪽 (판정은 사람이 함).
      로봇 코드를 바꾸지 않음. 로봇은 움직이지 않아야 함 (odom 은 안 씀).
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/check/cam_check.py ~/bags/cam_check_1 --front 220
      --wheel 40 --rear 41
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import argparse
import glob
import math
import os
import sys

# --- 외부 라이브러리 --------------------------------------------------------------
import cv2
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, 'tools', 'real'))
from bag_msgs import dec_image  # noqa: E402
from bag_read import read_mcap  # noqa: E402  bag 읽기
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402  차체 치수
from pinky_wall_parking_vision.line_map import LineMap  # noqa: E402  바닥 지도

CAM = os.path.join(REPO, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
TOPIC = '/camera/image_raw/compressed'
XS = [0.16, 0.20, 0.24, 0.28, 0.32, 0.36, 0.40, 0.44]  # 차선 옆 거리를 잴 앞 거리 (m)
TOL = 0.005  # 탐색과 같은 범위 (confirm_tol)


def images(bag, n=15):
    """Return up to n RGB images spread over the bag."""
    raw = [
        d
        for f in sorted(glob.glob(os.path.join(bag, '*.mcap')))
        for _, _, d in read_mcap(f, {TOPIC})
    ]
    out = []
    for d in raw[:: max(1, len(raw) // n)][:n]:
        bgr = cv2.imdecode(np.frombuffer(dec_image(d)[1], np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            out.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    return out


def measure(rgbs, cam_file, line=0.010):
    """Return (lane rows [(x, edge lateral, seen width)], divider edge x, map lines,
    lane angle deg), robot frame.
    """
    lmap = LineMap.with_camera(cam_file, TOL)  # 탐색과 같은 선 뽑기, 같은 범위
    for rgb in rgbs:
        lmap.add(rgb, (0.0, 0.0, 0.0), [])
    lines, (x0, _, y0, _), res = lmap.lines(), lmap.mp.bounds, lmap.lp.res
    lane = [
        q
        for q in lines
        if abs(math.sin(q[0])) < 0.26
        and q[3] - q[2] > 0.10  # 나란한 긴 선 중
        and q[1] * math.cos(q[0]) < 0
    ]  # 로봇 오른쪽
    if not lane:
        return [], None, lines, 0.0
    th, d = min(lane, key=lambda q: abs(q[1]))[:2]  # 가장 가까운 것 = 차선
    rows, ev = [], lmap.evidence() > 0

    def lane_y(x):
        return (d + math.sin(th) * x) / math.cos(th)

    for x in XS:
        c0 = int(round((x - x0) / res))  # 앞 거리 +- 10 mm 띠
        y = y0 + np.flatnonzero(ev[:, c0 - 5 : c0 + 6].any(axis=1)) * res
        y = y[np.abs(y - lane_y(x)) < 0.015]  # 맞춘 차선 둘레의 선 칸만
        wide = line / abs(math.cos(th)) + 0.02 * abs(
            math.tan(th)
        )  # 기운 선이 20 mm 띠에서 보이는 폭
        if (
            len(y) and 0.7 * wide <= np.ptp(y) + res <= 1.4 * wide
        ):  # 선 폭이 온전히 보인 곳만
            rows.append(
                (
                    x,
                    -float(y.mean()) - line / 2 / abs(math.cos(th)),
                    float(np.ptp(y)) + res,
                )
            )
    # 나눔 선: 차선 안쪽 15 ~ 45 mm 띠가 찬 앞 거리
    xs = np.arange(0.15, 0.50, res)
    full = []
    for x in xs:
        r0, c0 = int(round((lane_y(x) - 0.045 - y0) / res)), int(round((x - x0) / res))
        seen = lmap.seen[r0 : r0 + 16, c0] >= lmap.mp.min_seen  # 화면에 들어온 칸만 셈
        full.append(seen.sum() >= 5 and ev[r0 : r0 + 16, c0][seen].mean() >= 0.6)
    hit = xs[np.array(full)]
    near = hit[hit - hit[0] < 2 * line] if len(hit) else hit  # 가장 가까운 나눔 선 하나
    return (
        rows,
        (float(near.mean()) - line / 2 if len(near) else None),
        lines,
        math.degrees(math.atan(math.tan(th))),
    )


def main():
    ap = argparse.ArgumentParser(
        description='카메라 보정 실측: 카메라가 잰 선까지 거리 vs 자'
    )
    ap.add_argument('bag')
    ap.add_argument(
        '--front',
        type=float,
        required=True,
        help='[1] 차체 앞 끝 -> 나눔 선 가장자리 (mm)',
    )
    ap.add_argument(
        '--wheel',
        type=float,
        required=True,
        help='[2] 오른쪽 바퀴 바깥면 -> 차선 가장자리 (mm)',
    )
    ap.add_argument(
        '--rear',
        type=float,
        required=True,
        help='[3] 오른쪽 뒤 모서리 -> 차선 가장자리 (mm)',
    )
    ap.add_argument('--line', type=float, default=10.0, help='흰 선 폭 (mm)')
    ap.add_argument('--camera', default=CAM, help='카메라 보정 파일')
    a = ap.parse_args()
    rgbs, op = images(os.path.expanduser(a.bag).rstrip('/')), ObsParams()
    if len(rgbs) < 3:
        raise SystemExit(f'영상 {len(rgbs)} 장: bag 에 {TOPIC} 가 없거나 너무 짧음')
    rows, div, lines, ang = measure(rgbs, a.camera, a.line / 1000)
    print(
        '[cam] 지도 선 (방향 deg, 거리 mm, 길이 mm): '
        + ', '.join(
            f'({math.degrees(t):.0f}, {d * 1000:.0f}, {(s1 - s0) * 1000:.0f})'
            for t, d, s0, s1 in lines
        ),
        flush=True,
    )
    half, rear, front = op.body_w * 1000, -op.body_x[0] * 1000, op.body_x[1] * 1000
    slope = (a.wheel - a.rear) / rear
    print(
        f'[cam] 영상 {len(rgbs)} 장. 자로 본 로봇 각도 '
        f'{math.degrees(math.atan(-slope)):+.2f} deg (+ = 앞이 선 쪽)'
    )
    print('[cam] 차선 가장자리까지 옆 거리 (로봇 중심선 기준, mm)')
    print('[cam]   앞 거리   카메라     자   차이   비율   보인 선 폭')
    for x, lat, wid in rows:
        want = a.wheel + half + slope * x * 1000
        got = lat * 1000
        print(
            f'[cam]   {x * 1000:5.0f}  {got:7.1f} {want:6.1f} {got - want:+6.1f}  '
            f'{got / want:5.3f}   '
            f'{wid * 1000:5.1f}',
            flush=True,
        )
    if len(rows) >= 2:
        k, b = np.polyfit(
            [r[0] * 1000 for r in rows], [r[1] * 1000 for r in rows], 1
        )  # 옆 거리 = b + k x
        print(
            f'[cam] 카메라로 본 로봇 각도 {ang:+.2f} deg, 바퀴 축 옆 (x = 0) 으로 늘린 옆 거리: 카메라 '
            f'{b:.1f}, '
            f'자 {a.wheel + half:.1f}, 차이 {b - a.wheel - half:+.1f} mm'
        )
    else:
        print('[cam]   차선을 못 찾음 (로봇 오른쪽에 나란한 선이 보여야 함)')
    if div is None:
        print('[cam] 나눔 선을 못 찾음')
    else:
        got = div * 1000 - front
        print(
            f'[cam] 나눔 선 가장자리까지 앞 거리 (차체 앞 끝 기준, mm): 카메라 {got:.1f}, 자 {a.front:.1f}, '
            f'차이 {got - a.front:+.1f}, 비율 {(got + front) / (a.front + front):.3f} '
            '(바퀴 축 기준)'
        )


if __name__ == '__main__':
    main()
