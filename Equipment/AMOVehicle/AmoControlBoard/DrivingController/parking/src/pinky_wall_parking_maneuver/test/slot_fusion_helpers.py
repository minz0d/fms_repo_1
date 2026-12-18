"""src/pinky_wall_parking_maneuver/test/slot_fusion_helpers.py - 칸 융합 시험 장면

역할: slot_fusion 시험의 장면 (20 deg 돌린 지도, 빈 칸·이웃 차·차선·연석 선) 과 도우미 (to_map, seg, div, cells,
      run, err). 이웃 차 = 라이다 물체 칸 (차체 크기 안 1 cm 격자 점, 모양 무관 규칙).
      (test_slot_fusion.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 칸 규격
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 시험 대상

# 장면 -> 지도
ROT = math.radians(20)


OFF = (0.3, -0.1)


# 빈 칸 중심, 차 중심 (장면)
EMPTY = (0.600, -0.200)


CARS = [(0.370, -0.200), (0.830, -0.200)]


FP = FusionParams(length=0.230, width=0.120)  # 이 장면의 칸 (선 가운데 간격)


def to_map(p):
    c, s = math.cos(ROT), math.sin(ROT)
    return (OFF[0] + c * p[0] - s * p[1], OFF[1] + s * p[0] + c * p[1])


def seg(a, b):
    """Return the (theta, d, s0, s1) map line of scene segment a-b."""
    a, b = to_map(a), to_map(b)
    th = math.atan2(b[1] - a[1], b[0] - a[0]) % math.pi
    e, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    sa, sb = sorted((a[0] * e[0] + a[1] * e[1], b[0] * e[0] + b[1] * e[1]))
    return th, a[0] * n[0] + a[1] * n[1], sa, sb


LANE = seg((0.255, -0.14), (0.945, -0.14))


CURB = seg((0.255, -0.26), (0.945, -0.26))


def div(x):
    return seg((x, -0.26), (x, -0.14))


def cells(cars, hl=0.05, hw=0.045):
    """Return the 1 cm grid points (map) the lidar sees on cars (scene centers)."""
    k = [i / 100 for i in range(-5, 6)]  # 격자 (m)
    return [
        to_map((x + a, y + b))
        for x, y in cars
        for a in k
        for b in k
        if abs(a) <= hl and abs(b) <= hw
    ]


def run(lines, cars=CARS, x=0.3, diag=None):
    return fuse(
        lines, to_map((x, 0.0)) + (ROT,), FP, diag=diag, occ=cells(cars)
    )  # 로봇: 차선 위, 칸 쪽


def err(f):
    x, y = to_map(EMPTY)
    return math.hypot(f.cx - x, f.cy - y), abs(
        math.degrees(math.remainder(f.yaw - ROT, 2 * math.pi))
    )
