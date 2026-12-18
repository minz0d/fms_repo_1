"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/map_math.py

선 지도 계산 (파라미터, 자세 곱, 격자 변환, 선 좌표 바꾸기, 자세 보정)

역할: 선 지도 파라미터 (MapParams), 자세 곱 (compose), 로봇 좌표 선 -> 지도 좌표 (to_map), 선 방향 맞추기 (align),
      이번 영상의 차선 고르기 (lane_of), 차선 관측으로 odom -> 지도 보정 갱신 (corrected) 을 계산한다. (line_map.py
      에서 나눔, 파일 200 줄 규칙)
"""

import math  # 각도
from dataclasses import dataclass  # 파라미터 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열


@dataclass
class MapParams:
    bounds: tuple = (-0.2, 1.6, -0.6, 0.6)  # 지도 x0, x1, y0, y1 (m)
    min_seen: int = 2  # 칸을 본 최소 횟수
    min_ratio: float = 0.5  # 선으로 보인 비율 최소
    gain: float = 0.5  # 보정 갱신 비율
    max_deg: float = 3.0  # 한 번 보정 방향 한도 (deg)
    max_d: float = 0.015  # 한 번 보정 옆 위치 한도 (m)
    ref_frames: int = 2  # 기준 선을 정하는 장 수
    correct: bool = False  # 자세 보정 사용 (기본 끔, 아래 참고)


def compose(a, b):
    """Return pose a o b (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def grid_affine(pose, lp, bounds):
    """Return the 2x3 float32 matrix taking robot ground-grid cells (top_view) of an
    image taken at map pose (x, y, yaw) to map-grid cells (lp = LineParams).
    """
    c, s = math.cos(pose[2]), math.sin(pose[2])
    t = (
        np.array([[c, -s], [s, c]]) @ [0.0, -lp.side] + pose[:2] - np.array(bounds[::2])
    ) / lp.res
    return np.array([[c, -s, t[0]], [s, c, t[1]]], np.float32)


def to_map(line, pose):
    """Return a robot-frame line (theta, d) in the map frame given the robot pose."""
    th = line[0] + pose[2]
    return th, line[1] + (-math.sin(th) * pose[0] + math.cos(th) * pose[1])


def align(line, ref):
    """Return (theta, d) flipped by pi if needed so that theta is within pi/2 of ref
    theta.
    """
    th, d = line
    if abs(math.remainder(th - ref[0], 2 * math.pi)) > math.pi / 2:
        th, d = th + math.pi, -d
    return ref[0] + math.remainder(
        th - ref[0], 2 * math.pi
    ), d  # ref 근처 각도로 (평균용)


def corrected(corr, ref, obs, odom, mp):
    """Return the new odom -> map correction (corr) after from a lane-line observation
    made at pose corr o odom.
    """
    pose = compose(corr, odom)
    dth = math.remainder(ref[0] - obs[0], 2 * math.pi)
    a = mp.gain * max(-math.radians(mp.max_deg), min(math.radians(mp.max_deg), dth))
    c, s = math.cos(a), math.sin(a)
    n = np.array([-math.sin(obs[0] + a), math.cos(obs[0] + a)])  # 돌린 뒤 선 법선
    q = (
        np.array([-math.sin(obs[0]), math.cos(obs[0])]) * obs[1] - pose[:2]
    )  # 로봇 -> 선 위 한 점
    d_new = n @ (np.array([[c, -s], [s, c]]) @ q + pose[:2])  # 로봇 둘레로 돌린 뒤 거리
    dd = mp.gain * max(-mp.max_d, min(mp.max_d, ref[1] - d_new))
    t = np.array(pose[:2]) - np.array([[c, -s], [s, c]]) @ pose[:2] + dd * n
    return compose((float(t[0]), float(t[1]), a), corr)


def lane_of(lines, pose, ref):
    """Return the lane-side line (map frame) seen in this image, or None (longest fitted
    line near the ref).
    """
    cands = [
        align(to_map(ln[:2], pose), ref or (to_map(ln[:2], pose)[0], 0))
        + (ln[3] - ln[2],)
        for ln in lines
    ]
    if ref:
        cands = [
            c
            for c in cands
            if abs(math.remainder(c[0] - ref[0], 2 * math.pi)) < math.radians(10)
            and abs(c[1] - ref[1]) < 0.06
        ]
    return (
        max(cands, key=lambda c: c[2])[:2] if cands else None
    )  # 방향·위치는 line_fit 이 맞춘 값
