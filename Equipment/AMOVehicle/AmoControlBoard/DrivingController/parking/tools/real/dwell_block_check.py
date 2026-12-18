#!/usr/bin/env python3
"""tools/real/dwell_block_check.py

실물 2b 회차 녹화로 "막힌 쪽 머무름 건너뛰기" (lot_peek_moves.side_blocked) 를 다시 계산 (읽기만)

역할: 실주행 전에, 그 회차의 머무르기 (peek_dwell) 마다 새 규칙이면 머물지 않고 반대쪽으로 갔을지 본다.
      12-16 실물 final_P5_x2_1 아래 차로: M 7 칸 참에 머물다 빈 P5 쪽을 못 봄.
방법: /lot_drive/debug 의 peek_dwell 기록 (때, 지도 자세, 길이 d) 마다
      - 쪽 = 지도 차로 가운데 (park_full_check.LANES) 에서 로봇이 옮겨 간 쪽, off = 그 옆 거리
      - 스캔 점 = 그때 가장 가까운 스캔 (park_full_check.points_at, laser yaw 보정)
      - 노드와 같은 계산: 옆 띠 (탐색 선 옆 거리 offset .. off + 화면 옆 끝 reach), 길이 d + far,
        가장 좁은 칸 폭 (perp 폭, par 길이 중 작은 값) 마다 점이 있으면 막힘 = 건너뜀
      - offset = LaneKeep 기본, far·reach = 실물 카메라 파일 (lot_real_args 와 같음)
      - 근사 (노드와 다름): 화살표 선 = 지도 차로 가운데
      - --every: 옆으로 옮긴 채 난 엿보기 기록 (peek, peek_dwell, peek_back, peek_end)
        마다 (길이 = d 또는 far)
      - --deeper: 띠 끝에 더한 값마다 같이 출력 (설계 비교용)
실행: cd ~/pinky_arrow_check && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/dwell_block_check.py ~/bags/<녹화 폴더> [...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import math  # 각도
import os  # 경로
import sys  # 같은 폴더 도구 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load, mount  # noqa: E402
from park_full_check import LANES, debug, points_at  # noqa: E402
from pinky_wall_parking_maneuver.arrow_view import side_reach  # noqa: E402
from pinky_wall_parking_maneuver.free_rows import side_gaps  # noqa: E402
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # noqa: E402
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_vision.arrow_find import ArrowEye  # noqa: E402

CAM = 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml'  # robot pinky1 카메라
TOL = DEFAULTS['confirm_tol']  # 화살표 확정 허용 (lot_real_args 와 같음)


def check(bag, width, laser_yaw, cam, deeper, every):
    ev, tfs = load(bag)
    od = np.array(ev['odom'], float)
    od[:, 3] = np.unwrap(od[:, 3])
    mounts = {}

    def sensor_mount(fr):
        if fr not in mounts:
            m = mount(tfs, fr)
            mounts[fr] = (m[0], m[1], m[2] + math.radians(laser_yaw))
        return mounts[fr]

    eye = ArrowEye(cam, TOL)
    far, reach = eye.far, side_reach(eye.cam, eye.lp, eye.far, TOL)
    offset = LaneKeep(0.0, 0.0).offset
    kinds = (
        ('peek', 'peek_dwell', 'peek_back', 'peek_end') if every else ('peek_dwell',)
    )
    dwells = [r for r in debug(bag) if r.get('event') in kinds]
    print(os.path.basename(bag.rstrip('/')), f'판단 자리 {len(dwells)} 번')
    for r in dwells:
        st, t, pose = r['state'], float(r['t']), tuple(r['pose'])
        if st not in LANES:
            continue
        p, u, _ = LANES[st]
        p, u = np.asarray(p, float), np.asarray(u, float)
        lat = float(np.array([-u[1], u[0]]) @ (np.asarray(pose[:2]) - p))
        if abs(lat) < 0.01:
            continue  # 옆으로 안 옮긴 자리
        d = float(r.get('length', far)) if r['event'] == 'peek_dwell' else far
        side, off, span = (1 if lat > 0 else -1), abs(lat), d + far
        name = 'left' if side > 0 else 'right'
        pts = points_at(ev, od, sensor_mount, t, pose)
        a0 = float(u @ (np.asarray(pose[:2]) - p))
        for extra in deeper:  # 띠 끝을 더 깊게 (비교용, 0 = 노드와 같음)
            band = (offset, off + reach + extra)
            gaps = side_gaps(pts, p, u, pose, side, band, span)
            blocked = span >= width and not bool(np.any(gaps >= width))
            k = int(np.argmax(gaps))
            a1 = a0 + float(np.sum(gaps[:k]))  # 가장 긴 틈 시작 (선 방향)
            x0, x1 = (float(p[0] + u[0] * v) for v in (a1, a1 + gaps[k]))  # 지도 x
            print(
                f'  {t:.2f} {st:7s} {r["event"]:10s} x {pose[0]:.3f} {name:5s} '
                f'띠 {band[0]:.3f}~{band[1]:.3f} 길이 {span:.3f} 가장 긴 틈 '
                f'{gaps.max():.3f} (x {x0:.3f}~{x1:.3f}) -> '
                + ('막힘 (건너뜀)' if blocked else '열림 (머묾)')
            )


def main():
    ap = argparse.ArgumentParser(description='녹화로 막힌 쪽 머무름 건너뛰기 다시 계산')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--perp', default='0.15,0.18', help='직각 칸 폭,깊이 m')
    ap.add_argument('--par', default='0.24,0.13', help='평행 칸 길이,폭 m')
    ap.add_argument('--laser-yaw', type=float, default=-2.2, help='라이다 yaw 보정 deg')
    ap.add_argument('--camera', default=CAM)
    ap.add_argument('--every', action='store_true', help='옆에 있는 엿보기 기록마다')
    ap.add_argument('--deeper', default='0', help='띠 끝 더하기 m 목록 (비교용)')
    a = ap.parse_args()
    width = min(float(a.perp.split(',')[0]), float(a.par.split(',')[0]))
    deeper = [float(v) for v in a.deeper.split(',')]
    for bag in a.bags:
        check(bag, width, a.laser_yaw, a.camera, deeper, a.every)


if __name__ == '__main__':
    main()
