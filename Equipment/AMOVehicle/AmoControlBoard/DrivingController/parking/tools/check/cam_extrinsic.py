#!/usr/bin/env python3
"""tools/check/cam_extrinsic.py - 바닥에 눕힌 체커보드로 카메라 높이·기울기·옆 기울기 재기 (bag 영상)

역할: 로봇이 선 바닥에 체커보드 (안쪽 모서리 8 x 6, 한 칸 30 mm) 를 평평하게 눕혀 찍은 영상에서 모서리를 찾고,
      체커보드 면에 대한 카메라 자세 (solvePnP) 로 보정 파일의 세 값 (cam_z, tilt_deg, roll_deg) 을 다시 잰다.
      보정 파일은 바꾸지 않고, 잰 값과 파일 값의 차이만 보여 준다 (11-30 의 runs/cam_extrinsic.py 와 같은 방법).
방법: 카메라가 낮아 체커보드가 납작하게 보이므로 영상을 세로로 2 ~ 8 배 늘린 사진마다 모서리를 찾고
      (findChessboardCornersSB), 배율별 좌표의 중앙값을 쓴다. 맞춘 뒤 2 px 넘게 어긋난 모서리는 하나씩 뺀다.
      높이 = 카메라 중심에서 체커보드 면까지 거리. 체커보드가 두꺼운 판에 붙어 있으면 그 두께만큼 --thick 로 더한다.
한계: 체커보드가 놓인 자리의 바닥 기준 값이다 (바닥이 평평하지 않으면 자리마다 조금 다를 수 있음).
실행: cd ~/pinky_wall_parking && source install/setup.bash &&
      timeout -s INT 5 ros2 bag record -o ~/bags/ext_a /camera/image_raw/compressed ;
      python3 tools/check/cam_extrinsic.py ~/bags/ext_a
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import argparse
import math
import os
import sys

# --- 외부 라이브러리 --------------------------------------------------------------
import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cam_check import (  # noqa: E402
    CAM,  # noqa: E402  보정 파일 경로
    images,  # noqa: E402  bag 영상 읽기
)

SCALES = np.arange(2.0, 8.01, 0.25)  # 세로로 늘리는 배율
MAX_PX = 2.0  # 이보다 어긋난 모서리는 뺌 (px)
MIN_PTS = 24  # 남겨야 하는 모서리 수


def corners(gray, size=(8, 6)):
    """Return the inner chessboard corners as pixel coords (N, 2), median over stretch
    scales, or None.
    """
    found = []
    for s in SCALES:
        big = cv2.resize(gray, None, fx=1.0, fy=float(s), interpolation=cv2.INTER_CUBIC)
        ok, pts = cv2.findChessboardCornersSB(
            big, size, flags=cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_ACCURACY
        )
        if not ok:
            continue
        pts = pts.reshape(-1, 2).astype(float)
        pts[:, 1] = (pts[:, 1] + 0.5) / s - 0.5  # 늘린 좌표 -> 원래 좌표
        if pts[0, 1] > pts[-1, 1]:  # 먼 줄부터 세도록 순서 통일
            pts = pts[::-1]
        if pts[0, 0] > pts[size[0] - 1, 0]:  # 줄 안에서는 왼쪽부터
            pts = pts.reshape(size[1], size[0], 2)[:, ::-1].reshape(-1, 2)
        found.append(pts)
    if len(found) < 3:
        return None
    return np.median(np.array(found), axis=0)


def pose(pix, k, dist, square=0.030, size=(8, 6)):
    """Return (height m, tilt deg, roll deg, reprojection px, used corners) of the
    camera over the board plane.
    """
    obj = np.array(
        [[i * square, j * square, 0.0] for j in range(size[1]) for i in range(size[0])]
    )
    keep = np.arange(len(obj))
    while True:
        _, rv, tv = cv2.solvePnP(
            obj[keep], pix[keep], k, dist, flags=cv2.SOLVEPNP_ITERATIVE
        )
        proj = cv2.projectPoints(obj[keep], rv, tv, k, dist)[0].reshape(-1, 2)
        err = np.linalg.norm(proj - pix[keep], axis=1)
        if err.max() <= MAX_PX or len(keep) <= MIN_PTS:
            break
        keep = np.delete(keep, int(np.argmax(err)))  # 가장 어긋난 모서리 하나 뺌
    rot = cv2.Rodrigues(rv)[0]
    up = (
        rot[:, 2] if float(rot[:, 2] @ tv.ravel()) < 0 else -rot[:, 2]
    )  # 바닥 -> 카메라 방향 (카메라 좌표)
    height = abs(float(rot[:, 2] @ tv.ravel()))
    tilt = math.degrees(math.asin(-up[2]))  # 아래로 +
    roll = math.degrees(math.atan2(up[0], -up[1]))  # 카메라 오른쪽 위로 +
    return height, tilt, roll, float(np.sqrt(np.mean(err**2))), len(keep)


def draw(gray, pix, path):
    """Save the image with the found corners marked (first corner red) for a visual
    check.
    """
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    for i, (u, v) in enumerate(pix):
        cv2.circle(
            img,
            (int(round(u)), int(round(v))),
            3,
            (0, 0, 255) if i == 0 else (0, 255, 0),
            -1,
        )
    cv2.imwrite(path, img)


def main():
    ap = argparse.ArgumentParser(
        description='바닥 체커보드로 카메라 높이·기울기·옆 기울기 재기'
    )
    ap.add_argument('bag')
    ap.add_argument('--camera', default=CAM, help='카메라 보정 파일 (내부 값을 읽음)')
    ap.add_argument('--square', type=float, default=30.0, help='체커보드 한 칸 (mm)')
    ap.add_argument('--cols', type=int, default=8, help='안쪽 모서리 수 (긴 변)')
    ap.add_argument('--rows', type=int, default=6, help='안쪽 모서리 수 (짧은 변)')
    ap.add_argument(
        '--thick', type=float, default=0.0, help='체커보드 판 두께 (mm, 높이에 더함)'
    )
    a = ap.parse_args()
    bag = os.path.expanduser(a.bag).rstrip('/')
    with open(a.camera) as f:
        c = yaml.safe_load(f)
    k = np.array(c['camera_matrix']['data'], float).reshape(3, 3)
    dist = np.array(c['distortion_coefficients']['data'], float)
    rgbs = images(bag, 10)
    print(
        f'[ext] 영상 {len(rgbs)} 장, 체커보드 {a.cols} x {a.rows}, 한 칸 {a.square:.0f} mm',
        flush=True,
    )
    out = []
    for i, rgb in enumerate(rgbs):
        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        pix = corners(gray, (a.cols, a.rows))
        if pix is None:
            print(f'[ext]   {i + 1:2d} 번째: 체커보드를 못 찾음', flush=True)
            continue
        h, t, r, e, n = pose(pix, k, dist, a.square / 1000, (a.cols, a.rows))
        out.append((h * 1000 + a.thick, t, r, e))
        print(
            f'[ext]   {i + 1:2d} 번째: 높이 {out[-1][0]:5.1f} mm  기울기 {t:5.2f}  옆 기울기 '
            f'{r:+5.2f}  '
            f'어긋남 {e:.2f} px  모서리 {n}',
            flush=True,
        )
        if len(out) == 1:
            draw(gray, pix, os.path.join(bag, 'ext_corners.png'))
    if not out:
        raise SystemExit(
            '[ext] 체커보드를 한 장도 못 찾음: 전체가 화면 안에 있는지, 빛 반사가 없는지 확인'
        )
    m, s = np.median(out, axis=0), np.std(out, axis=0)
    print(
        f'[ext] 중앙값 ({len(out)} 장): 높이 {m[0]:.1f} mm (흩어짐 {s[0]:.1f})  기울기 '
        f'{m[1]:.2f} deg ({s[1]:.2f})  '
        f'옆 기울기 {m[2]:+.2f} deg ({s[2]:.2f})  어긋남 {m[3]:.2f} px'
    )
    print(
        f'[ext] 보정 파일: 높이 {float(c["cam_z"]) * 1000:.1f} mm  기울기 '
        f'{float(c["tilt_deg"]):.2f} deg  '
        f'옆 기울기 {float(c.get("roll_deg", 0.0)):+.2f} deg'
    )
    print(
        f'[ext] 차이 (잰 값 - 파일): 높이 {m[0] - float(c["cam_z"]) * 1000:+.1f} mm  '
        f'기울기 {m[1] - float(c["tilt_deg"]):+.2f} deg  옆 기울기 '
        f'{m[2] - float(c.get("roll_deg", 0.0)):+.2f} deg'
    )
    print(f'[ext] 찾은 모서리 그림: {os.path.join(bag, "ext_corners.png")}')


if __name__ == '__main__':
    main()
