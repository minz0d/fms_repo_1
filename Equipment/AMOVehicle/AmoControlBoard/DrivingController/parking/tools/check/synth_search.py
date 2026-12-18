#!/usr/bin/env python3
"""tools/check/synth_search.py

가상 탐색 주행: 그린 영상으로 탐색 계산 (SearchCore) 을 돌려 칸 확정과 위치 오차를 냄

역할: 실물 판 치수 (칸 240 x 130 mm, 선 폭 10 mm, 칸 3 개) 를 카메라 모델로 그린 영상을 탐색 계산에 넣고, 탐색이 내는
      회전 속도로 로봇을 움직여 (닫힌 고리) 칸을 확정하는지, 확정한 칸이 참 위치에서 얼마나 벗어나는지 잰다.
      "참 카메라" 를 보정 파일과 다르게 (기울기 dt, 옆 기울기 dr, 높이 dz, 좌우 방향 dyaw) 하거나 odom 눈금
      (odom_scale), 출발 자세 (start) 를 바꿔, 어느 입력 오차에 결과가 얼마나 움직이는지 본다 (regress.py 의 한 부분).
한계: 가림, 조명, 영상 잡음, 렌즈 왜곡이 없음 (실물보다 쉬운 조건). 찬 칸은 라이다 격자 점으로만 넣음.
실행: python3 tools/check/synth_search.py          (기준 1 회, 칸 C). 묶음은 regress.py 가 JOBS 를
        돌림
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import math
import os
import sys
import tempfile

# --- 외부 라이브러리 --------------------------------------------------------------
import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [
    os.path.join(REPO, 'src', p)
    for p in ('pinky_wall_parking_maneuver', 'pinky_wall_parking_vision')
]
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # noqa: E402
from pinky_wall_parking_maneuver.obstacles import ObsParams  # noqa: E402
from pinky_wall_parking_maneuver.search_core import SearchCore  # noqa: E402
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # noqa: E402
from pinky_wall_parking_vision.camera_model import (  # noqa: E402
    Camera,  # noqa: E402
    CamParams,  # noqa: E402
)
from synth_board import (  # noqa: E402  판, 영상, 찬 칸
    LEN,
    WID,
    X0,
    Still,
    board,
    render,
)

CAM_FILE = os.path.join(REPO, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
V, DT, EVERY = 0.03, 1 / 30, 6  # 속도 (m/s), 적분 간격 (s), 영상 = 6 걸음
ERRS = (
    [{'dt': d} for d in (0.25, -0.25, 0.5, -0.5)]
    + [{'dr': d} for d in (0.5, -0.5)]
    + [{'dyaw': d} for d in (1.0, -1.0)]
    + [{'dz': d} for d in (0.002, -0.002)]
    + [{'odom_scale': d} for d in (0.98, 1.02)]
)  # 입력 오차 조건 (순서 = 결과 표 순서)
STARTS = [
    {'start': s}
    for s in (
        (0.002, 0.0, 0.0),
        (0.004, 0.0, 0.0),
        (0.0, 0.03, -0.09),
        (0.0, -0.02, 0.09),
    )
]
JOBS = [
    (free, kw) for free in (0, 1, 2) for kw in [{}] + ERRS + STARTS
]  # 빈 칸 3 x 17 조건 = 51 회


def cameras(dt=0.0, dr=0.0, dz=0.0, dyaw=0.0):
    """Return (true camera, calibration file path without distortion) for the given
    true-camera errors.
    """
    with open(CAM_FILE) as f:
        c = yaml.safe_load(f)
    p = np.array(c['projection_matrix']['data'], float).reshape(3, 4)[:, :3]
    # 참 카메라 = 보정 파일 + 넣은 오차
    tilt = c['tilt_deg'] + dt
    roll = c['roll_deg'] + dr
    par = CamParams(
        width=640,
        height=480,
        tilt_deg=tilt,
        roll_deg=roll,
        cam_z=c['cam_z'] + dz,
        k=tuple(p.ravel()),
    )
    true = Camera(par)
    a = math.radians(dyaw)
    true.rot = (
        np.array(
            [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]]
        )
        @ true.rot
    )
    flat = {
        **c,
        'camera_matrix': {'data': p.ravel().tolist()},  # 보정 파일 (왜곡 없음)
        'distortion_coefficients': {'data': [0.0] * 5},
        'projection_matrix': {
            'data': np.hstack([p, np.zeros((3, 1))]).ravel().tolist()
        },
    }
    with tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(flat, f)
    return true, f.name


def run(free, start=(0.0, 0.0, 0.0), odom_scale=1.0, **err):
    """Drive one virtual search for free slot index (0 = A); return verdict, slot error
    (mm), candidate spread.
    """
    true, path = cameras(**err)
    core = SearchCore({**DEFAULTS, 'camera_file': path}, FusionParams(), ObsParams())
    os.unlink(path)
    core.track = Still(free)
    pose, step, spread, n = list(start), 0, [], 0
    want = (X0 + free * LEN + LEN / 2, board()[1] - WID / 2)
    while pose[0] < 1.0:  # max_dist 1.0 m (실물 launch)
        od = (pose[0] * odom_scale, pose[1] * odom_scale, pose[2])
        if step % EVERY == 0:  # 영상 한 장
            done = core.image(render(true, pose), od, step * DT)
            if core.last.get('spread') is not None:
                n, spread = n + 1, spread + [core.last['spread'] * 1000]
            if done:
                (cx, cy, _), _, _ = core.goal()
                return {
                    'verdict': 'DONE',
                    'x_mm': round((cx - want[0]) * 1000, 1),
                    'y_mm': round((cy - want[1]) * 1000, 1),
                    'info': f'cands {n}, max spread {max(spread):.1f} mm, robot x '
                    f'{pose[0] * 1000:.0f} mm',
                }
            if core.end:
                return {'verdict': 'FAIL', 'info': f'{core.end[:50]} | cands {n}'}
        pose[2] += core.keep.turn(od) * DT
        pose[0] = pose[0] + V * DT * math.cos(pose[2])
        pose[1] = pose[1] + V * DT * math.sin(pose[2])
        step += 1
    return {'verdict': 'FAIL', 'info': f'max_dist | cands {n}'}


def one(job):
    """Run JOBS entry (free, errors); return a result row for regress.py."""
    free, kw = job
    name = (
        'ABC'[free] + ' ' + (' '.join(f'{k}={v}' for k, v in kw.items()) or 'no error')
    )
    return {'kind': 'synth', 'name': name, **run(free, **kw)}


if __name__ == '__main__':
    print(one((2, {})))
