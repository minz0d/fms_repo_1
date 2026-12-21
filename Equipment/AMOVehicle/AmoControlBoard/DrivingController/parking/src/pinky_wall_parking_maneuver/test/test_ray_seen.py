"""src/pinky_wall_parking_maneuver/test/test_ray_seen.py

빛이 지나간 곳 (ray_seen) 과 직각 칸 빈 칸 판단 시험

역할: 1. 라이다 -> 벽 빛이 지나간 격자는 세고, 맞은 격자·빛 뒤·max_range 밖은 세지 않음
      2. 칸 앞 기둥이 칸 안 원통 (핑키) 을 가리면 칸 안에 물체 점이 없어도 빈 칸이 아님 (12-10 P3_f),
         기둥이 없으면 원통이 보여 찬 칸, 원통이 없고 빛이 지나가면 빈 칸
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_ray_seen.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.occupancy import LidarView  # 물체 격자
from pinky_wall_parking_maneuver.perp_find import find_perp  # 시험 대상
from pinky_wall_parking_maneuver.ray_seen import RaySeen  # 시험 대상
from test_perp_search import DEPTH, FP, Q0, W, across  # 오른쪽 칸 줄 선

WALL = -(Q0 + DEPTH + 0.03)  # 칸 뒤 벽 y
PUCK = (0.575, -(Q0 + DEPTH / 2), 0.025)  # 칸 가운데 원통 (x, y, 반지름)
PILLAR = (0.44, -0.20, 0.03)  # 칸 앞 왼쪽 기둥 (원으로 근사, 칸 밖, 출발 -> 원통 선 위)


def cast(sensor, circles, n=720):
    """Return scan points (Nx2) from sensor to the nearest circle or the wall."""
    out = []
    for a in np.linspace(-math.pi, 0.0, n, endpoint=False):
        d = np.array([math.cos(a), math.sin(a)])
        best = (WALL - sensor[1]) / d[1] if d[1] < -1e-9 else math.inf
        for cx, cy, r in circles:
            f = np.asarray(sensor) - (cx, cy)
            b, c = f @ d, f @ f - r * r
            if b * b - c >= 0.0 and (t := -b - math.sqrt(b * b - c)) > 0.0:
                best = min(best, t)
        if best < 3.0:
            out.append(np.asarray(sensor) + d * best)
    return np.array(out)


def view(circles, xs):
    lv, rs = LidarView(), RaySeen()
    for x in xs:
        pts, s = cast((x, 0.0), circles), (x, 0.0)
        lv.update(pts, s)
        rs.update(pts, s)
    lines = [across(0.50), across(0.65)]
    (c,) = find_perp(
        lines, 1, W, DEPTH, FP, lv.occupied(), lambda xy: rs.seen(xy) >= lv.min_hits
    )
    return c, rs


def test_rays_count_cells_before_the_hit_only():
    rs = RaySeen(max_range=1.2)
    for _ in range(2):
        rs.update([[0.5, 0.0], [0.0, 3.0]], (0.0, 0.0))
    assert rs.seen((0.25, 0.0)) == 2 and rs.seen((0.0, 1.1)) == 2
    assert rs.seen((0.505, 0.0)) == 0 and rs.seen((0.7, 0.0)) == 0  # 맞은 격자, 그 뒤
    assert rs.seen((0.0, 1.25)) == 0  # max_range 밖
    assert rs.seen((0.25, 0.05)) == 0  # 빛 옆


def test_hidden_slot_waits_until_seen():
    far = np.arange(0.0, 0.07, 0.03)  # 칸 앞 기둥이 칸 가운데를 가리는 자리
    for circles in ([PUCK, PILLAR], [PILLAR]):  # 원통 (핑키) 있음 / 빈 칸
        c, rs = view(circles, far)
        assert rs.seen((c.cx, c.cy)) < 3 and not c.free  # 못 봄 = 빈 칸 아님
    near = np.arange(0.0, 0.61, 0.03)  # 칸 옆까지 오면 기둥에 안 가림
    assert not view([PUCK, PILLAR], near)[0].free  # 원통 보임 = 찬 칸
    c, rs = view([PILLAR], near)
    assert rs.seen((c.cx, c.cy)) >= 3 and c.free  # 빛이 지나감 = 빈 칸
