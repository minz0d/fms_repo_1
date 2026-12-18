"""src/pinky_wall_parking_maneuver/test/lane_ref_helpers.py

LaneRef 시험 공용 장면 (test_lane_ref, test_lane_ref_occ)

역할: 지도 선 (차선, 연석, 반사 조각, 나눔 선, 기운 조각) 과 로봇 자세, 같은 선을 여러 장 넣기 (feed), 차선을 고른 LaneRef
      (ready), 라이다 물체 점 (핑키 라이다 원통 puck, 종이 블럭 면 block, 이웃 핑키 2 대 CARS).
실행: 라이브러리 (시험에서 import).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 칸 규격
from pinky_wall_parking_maneuver.lane_ref import LaneRef  # 시험 대상

FP, ROBOT = FusionParams(), (0.59, 0.0, 0.0)  # 로봇: 칸 줄 옆, +x 진행
LANE = (0.0, -0.100, 0.34, 1.03)  # 차선 쪽 선 y -0.100 (theta, d, s0, s1)
CURB = (0.0, -0.230, 0.34, 1.03)  # 연석 선 (칸 쪽)
GHOST = (0.0, -0.067, 0.34, 0.81)  # 차선보다 33 mm 로봇 쪽 반사 조각
DIVIDER = (math.pi / 2, 0.58, -0.23, -0.10)  # 나눔 선 x 0.58 (y -0.23 ~ -0.10)


def seg(a, b):
    """Return the map line (theta, d, s0, s1) through points a and b."""
    th = math.atan2(b[1] - a[1], b[0] - a[0])
    u, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
    return (
        th,
        n[0] * a[0] + n[1] * a[1],
        u[0] * a[0] + u[1] * a[1],
        u[0] * b[0] + u[1] * b[1],
    )


TILTED = seg((0.335, -0.105), (0.812, -0.067))  # 실물 20.2 s 처럼 4.5 deg 기운 조각


def feed(ref, lines, occ=None, n=None):
    """Give the same lines n times (default = the images needed to fix a first
    reference); return the last result.
    """
    for _ in range(n or FP.ref_bad):
        out = ref.clean(lines, ROBOT, occ)
    return out


def ready():
    """Return a LaneRef that has picked the lane from clean first images."""
    ref = LaneRef(FP)
    feed(ref, [LANE, CURB])
    return ref


def puck(cx, cy):
    """Return lidar points on the robot-facing arc of a Pinky lidar unit, radius 25
    mm.
    """
    arc = [math.radians(a) for a in range(30, 151, 20)]
    return [(cx + 0.025 * math.cos(a), cy + 0.025 * math.sin(a)) for a in arc]


def block(x0, x1, y):
    """Return lidar points on the robot-facing face (y) of a paper block from x0 to
    x1.
    """
    return [(x0 + 0.01 * k, y) for k in range(int(round((x1 - x0) / 0.01)) + 1)]


CARS = puck(0.45, -0.165) + puck(0.95, -0.165)  # 이웃 핑키 2 대 (차선에서 칸 쪽 65 mm)
