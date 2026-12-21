#!/usr/bin/env python3
"""tools/real/cam_tilt_check.py - bag 으로 카메라 기울기 (tilt) 보정값이 지금도 맞는지 확인

역할: 탐색 주행 bag 의 영상을 기울기 값을 바꿔 가며 바닥 지도에 쌓아, 선이 가장 또렷하게 겹치는 기울기를 찾는다.
      보정값이 맞으면 로봇이 움직여도 같은 선이 지도의 같은 자리에 쌓이고 (또렷), 틀리면 거리마다 다른 자리에 찍혀 번진다.
      보정 파일 값 (camera_pinky1.yaml tilt_deg) 과 가장 또렷한 값이 다르면 카메라가 보정 때와 다르게 기울어 있다는 뜻.
방법: 탐색 구간 (CRUISE ~ STOP/FAIL) 영상을 0.2 s 마다, 찍힌 시각의 odom (출발 기준) 으로 LineMap 에 쌓음 (가림
      없음). 또렷함 = 선으로 찍힌 지도 칸의 평균 겹침 수 (sum(hit^2) / sum(hit)). 기울기마다 한 줄, 끝에 가장 또렷한 값.
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      PYTHONNOUSERSITE=1 python3 tools/real/cam_tilt_check.py ~/bags/<bag 폴더> [<bag 폴더>
      ...]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import os  # 경로
import sys  # 인자, 같은 폴더 도구 경로
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 영상 풀기
import numpy as np  # 배열
import yaml  # 보정 파일

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bag_decode import load  # noqa: E402
from bag_msgs import dec_image  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import relative  # noqa: E402  출발 기준 자세
from pinky_wall_parking_vision.camera_model import (  # noqa: E402
    Camera,  # noqa: E402  카메라
    CamParams,  # noqa: E402  카메라 값
)
from pinky_wall_parking_vision.line_map import LineMap  # noqa: E402  선 지도
from pinky_wall_parking_vision.line_slot import LineParams  # noqa: E402  선 파라미터

STEPS = [
    -1.0,
    -0.75,
    -0.5,
    -0.25,
    0.0,
    0.25,
    0.5,
    0.75,
    1.0,
]  # 보정값에서 바꿔 볼 기울기 (deg)


def frames(bag):
    """Return [(robot pose in the start frame, rgb image)] of the search drive, one per
    0.2 s.
    """
    ev, _ = load(bag)
    od = np.array(ev['odom'])
    od[:, 3] = np.unwrap(od[:, 3])
    cruise = next((t for t, s in ev['search'] if s == 'CRUISE'), None)
    if cruise is None:
        return []
    stop = next(
        (t for t, s in ev['search'] if t > cruise and s in ('STOP', 'FAIL', 'END')),
        od[-1, 0],
    )

    def pose(t):
        return tuple(float(np.interp(t, od[:, 0], od[:, i])) for i in (1, 2, 3))

    out, last = [], -1e9
    for t, d in ev['img']:
        if cruise <= t <= stop and t - last >= 0.2:
            last = t
            st, jpg = dec_image(d)
            bgr = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if bgr is not None:
                out.append(
                    (
                        relative(pose(cruise), pose(st)),
                        cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB),
                    )
                )
    return out


def sharpness(seq, c, tilt):
    """Return the mean overlap of line cells when the images are stacked with camera
    tilt (deg).
    """
    cam = Camera(
        CamParams(
            width=int(c['image_width']),
            height=int(c['image_height']),
            tilt_deg=tilt,
            roll_deg=float(c.get('roll_deg', 0.0)),
            cam_z=float(c['cam_z']),
            k=tuple(c['camera_matrix']['data']),
            dist=tuple(c['distortion_coefficients']['data']),
            p=tuple(c['projection_matrix']['data']),
        )
    )
    lp = LineParams()
    lmap = LineMap(cam=cam, lp=replace(lp, far=cam.depth_range(0.005, lp.near, lp.far)))
    for pose, rgb in seq:
        lmap.add(rgb, pose, [])
    hit = lmap.hit.astype(float)
    return float((hit**2).sum() / max(hit.sum(), 1.0))


def main():
    repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    with open(
        os.path.join(repo, 'src/pinky_wall_parking_vision/config/camera_pinky1.yaml')
    ) as f:
        c = yaml.safe_load(f)
    base = float(c['tilt_deg'])
    for bag in sys.argv[1:]:
        bag = os.path.expanduser(bag).rstrip('/')
        try:
            seq = frames(bag)
        except SystemExit as exc:  # odom / mcap 없는 폴더 (녹화 실패) 는 건너뜀
            print(f'[tilt] {os.path.basename(bag)}: {exc}: 건너뜀', flush=True)
            continue
        if len(seq) < 10:
            print(
                f'[tilt] {os.path.basename(bag)}: 탐색 영상 {len(seq)} 장 (10 장 미만): 건너뜀',
                flush=True,
            )
            continue
        print(
            f'[tilt] {os.path.basename(bag)}: 영상 {len(seq)} 장, 이동 '
            f'{seq[-1][0][0] * 1000:.0f} mm',
            flush=True,
        )
        score = {}
        for d in STEPS:
            score[base + d] = sharpness(seq, c, base + d)
            print(
                f'[tilt]   기울기 {base + d:5.2f} deg  또렷함 {score[base + d]:6.2f}',
                flush=True,
            )
        best = max(score, key=score.get)
        print(
            f'[tilt]   가장 또렷한 기울기 {best:.2f} deg (보정 파일 {base:.2f} deg, 차이 '
            f'{best - base:+.2f})',
            flush=True,
        )


if __name__ == '__main__':
    main()
