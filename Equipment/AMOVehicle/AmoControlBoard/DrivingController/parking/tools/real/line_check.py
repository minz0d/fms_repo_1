#!/usr/bin/env python3
"""tools/real/line_check.py - 서 있는 로봇의 카메라가 옆 선까지 거리를 얼마로 재는지 bag 으로 확인

역할: 로봇을 선 옆에 세워 두고 잠깐 녹화한 bag 의 영상을 탐색 노드와 같은 처리 (LineMap) 로 바닥 선으로 바꿔,
      로봇 진행 방향과 나란한 선마다 로봇 중심에서 선 중심까지 옆 거리 (mm, 오른쪽 +)·각도·길이를 낸다.
      -> 자로 잰 거리와 비교해 카메라 (장착 방향, 보정 값) 가 선 위치를 치우쳐 재는지 본다.
방법: 로봇 위치는 (0, 0, 0) 고정 (odom 안 씀, 로봇이 서 있어야 함), 영상은 0.2 s 마다 지도에 쌓음, 가림 처리 없음.
      장마다 한 줄 + 끝에 중간값.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/line_check.py ~/bags/line_check_1
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bag_decode as bv  # noqa: E402  bag 읽기
from bag_msgs import dec_image  # noqa: E402  영상 풀기
from pinky_wall_parking_vision.line_map import LineMap  # noqa: E402

PERIOD, TOL = 0.2, 0.005  # 노드와 같은 영상 간격, 지도 칸


def main():
    """Print the camera-measured side distance of the lines beside a standing robot."""
    ap = argparse.ArgumentParser()
    ap.add_argument('bags', nargs='+')
    ap.add_argument(
        '--camera',
        default=None,
        help='카메라 파일 (기본 vision config/camera_pinky1.yaml)',
    )
    ap.add_argument(
        '--deg', type=float, default=20.0, help='진행 방향과 이 각도 안인 선만'
    )
    ap.add_argument(
        '--t0', type=float, default=0.0, help='bag 시작 뒤 이 시각 (s) 부터'
    )
    ap.add_argument(
        '--t1', type=float, default=1e9, help='bag 시작 뒤 이 시각 (s) 까지'
    )
    a = ap.parse_args()
    repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    cam = a.camera or os.path.join(
        repo, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml'
    )
    for b in a.bags:
        b = os.path.expanduser(b).rstrip('/')
        print(f'[line] 읽는 중: {b}', flush=True)
        ev, _ = bv.load(b)
        first, img_t, rows = ev['img'][0][0], -1e9, []
        lmap = LineMap.with_camera(cam, TOL)  # 로봇이 서 있으므로 지도 하나에 쌓음
        for t, data in ev['img']:
            if not a.t0 <= t - first <= a.t1 or t - img_t < PERIOD:
                continue
            img_t = t
            bgr = cv2.imdecode(
                np.frombuffer(dec_image(data)[1], np.uint8), cv2.IMREAD_COLOR
            )
            if bgr is None:
                continue
            lmap.add(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (0.0, 0.0, 0.0), [])
            got = []
            for th, d, s0, s1 in lmap.lines():
                flip = (
                    -1.0 if math.cos(th) < 0 else 1.0
                )  # 방향을 앞쪽 (-90 ~ +90 deg) 으로
                ang = math.degrees(math.atan2(flip * math.sin(th), flip * math.cos(th)))
                if abs(ang) > a.deg:
                    continue
                lo, hi = sorted((flip * s0 * 1000, flip * s1 * 1000))
                got.append(
                    (-flip * d * 1000, ang, hi - lo, lo, hi)
                )  # 옆 거리: 오른쪽 +
            got.sort()
            rows.append(got)
            print(
                f'[line] {t - first:5.1f} s | '
                + (
                    ' | '.join(
                        f'옆 {g[0]:+6.1f} mm {g[1]:+5.1f} deg 길이 {g[2]:3.0f} (앞 '
                        f'{g[3]:.0f}~{g[4]:.0f})'
                        for g in got
                    )
                    or '선 없음'
                ),
                flush=True,
            )
        right = [
            min(
                (g for g in r if g[0] > 0 and g[2] >= 40),
                default=None,
                key=lambda g: g[0],
            )
            for r in rows
        ]
        right = [g for g in right if g is not None]
        if right:
            print(
                '[line]   오른쪽 가장 가까운 선 (길이 40 mm 이상) 중간값: 옆 '
                f'{np.median([g[0] for g in right]):+.1f} mm, '
                f'각도 {np.median([g[1] for g in right]):+.2f} deg '
                f'({len(right)}/{len(rows)} 장)',
                flush=True,
            )
        else:
            print('[line]   오른쪽 선을 못 봄', flush=True)


if __name__ == '__main__':
    main()
