"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/astar_motion.py

Hybrid A* 파라미터와 움직임 조각 (노드, 호, 기어 나누기)

역할: Hybrid A* 파라미터 (HaParams), 탐색 노드 (Node), 곡률이 일정한 호의 점 (arc), 점 목록을 기어별로 나누기
      (gears_of) 를 맡는다. (hybrid_astar.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수
from dataclasses import dataclass  # 파라미터 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import wrap  # 각도 정리


@dataclass
class Node:
    pose: tuple  # (x, y, yaw)
    g: float  # 지나온 비용
    d: int  # 방향 (+1, -1, 0 = 시작)
    k: float  # 곡률 계수
    pts: list  # 이 노드까지 점 [(x, y, yaw, d)]
    parent: object  # 부모 노드


def arc(pose, d, kappa, length, ds):
    """Return poses every ds along a constant-curvature path (direction d, curvature
    kappa).
    """
    x, y, yaw = pose  # 시작 자세
    out = []  # 결과
    n = max(1, int(round(length / ds)))  # 점 수
    for i in range(1, n + 1):
        s = d * length * i / n  # 부호 있는 호 길이
        if abs(kappa) < 1e-9:
            out.append((x + s * math.cos(yaw), y + s * math.sin(yaw), yaw))
        else:
            th = yaw + kappa * s  # 끝 방향
            out.append(
                (
                    x + (math.sin(th) - math.sin(yaw)) / kappa,
                    y - (math.cos(th) - math.cos(yaw)) / kappa,
                    wrap(th),
                )
            )
    return out


def gears_of(points, min_gear=0.001):
    """Group [(x, y, yaw, d)] into [(points (N, 3), d), ...] by direction."""
    gears = []  # 기어 목록
    for x, y, yaw, d in points:
        if not gears or gears[-1][1] != d:
            start = [gears[-1][0][-1]] if gears else []  # 전환점 이어 붙임
            gears.append((start, d))
        gears[-1][0].append((x, y, yaw))
    out = []  # 결과
    for pts, d in gears:
        pts = np.array(pts, dtype=float)  # 점 배열
        if len(pts) >= 2 and np.hypot(*np.diff(pts[:, :2], axis=0).T).sum() >= min_gear:
            out.append((pts, d))
    return out


# ==================================================================================
# 파라미터
# ==================================================================================
@dataclass
class HaParams:
    xy_res: float = 0.02  # 격자 x, y (m)
    yaw_bins: int = 72  # 격자 yaw 칸 수 (5 deg)
    step: float = 0.05  # 펼치기 호 길이 (m)
    sample: float = 0.01  # 충돌 검사 / 경로 점 간격 (m)
    steer: tuple = (-1.0, -0.5, 0.0, 0.5, 1.0)  # 곡률 / (1 / R_plan)
    rev_cost: float = 1.5  # 후진 거리 가중
    switch_cost: float = 0.05  # 기어 전환 비용 (m)
    steer_cost: float = 0.005  # 조향 변화 비용 (m)
    shot_every: int = 10  # 분석적 확장 주기 (노드)
    max_nodes: int = 8000  # 펼칠 노드 한도 (PC 속도 무관, 3981 x 2)
    timeout: float = 60.0  # 안전 시간 한도 (s, 보통은 max_nodes 가 먼저)
