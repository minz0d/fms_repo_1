"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/free_rows.py

지도 없이 본 바닥 선으로 차로 옆 칸 줄 알아내기 (엿보기, 2 단계 2a)

역할: lot_free_peek 이 쓰는 순수 계산 (odom 좌표, 지도 안 씀, ROS 미사용). 사용자 12-16 결정: 곧은 구간
      앞에서 좌우 엿보기 -> 본 선으로 줄 종류·입구.
방법: 따라가는 선 (점 p, 방향 u) 기준으로 영상 한 장의 바닥 직선마다 앞 거리·옆 거리 (왼쪽 +).
      - 그쪽 (side +1 왼쪽 / -1 오른쪽) 선 = 두 끝 모두 그쪽으로 탐색 선 옆 거리 (offset = 몸 반폭 + 여유 +
        선 반폭) 넘게 떨어진 선. 그보다 가까운 선 (화살표, 몸 자리) 은 칸 선이 아님
      - 나란한 선 (진행 방향과 gate 각 안) / 직각 선 (그 밖). 직각 선의 가까운 끝 = 칸 입구 후보, 단 그 끝이
        진짜 선 끝일 때만 (floor_lines: 화면 끝·가림·믿을 거리에서 잘린 끝은 아님, 12-16 실물에서 잘린 끝이
        입구로 읽혀 0.128~0.185 m 로 흩어짐). 끝 표시가 없는 선 = 두 끝 모두 진짜로 봄
      - 한 장의 판단: 입구 (가장 가까운 직각 끝에서 tol 안 끝들의 평균) 에 나란한 선이 있으면 (tol 안, 또는
        직각 선 없이 나란한 선만) 평행 줄 (그 나란한 선 = 차로 선), 직각 끝만 = 직각 줄. 입구보다 먼 나란한
        선 (직각 줄 뒤 선) 은 무시
      - 확정 = 같은 종류 중 옆 거리가 서로 tol 안에 모인 장이 k 장 (화살표 확정과 같은 규칙, agreeing)
      - 직각으로 확정한 뒤 입구 - tol ~ 입구 + 몸 길이 반 에 나란한 선이 k 장 모이면 평행 줄로 바로잡음
        (row_fix). 평행 줄 차로 선 끝의 직각 선 하나가 먼저 보여 직각으로 읽힘 (12-16 실물 3·6 회차·모의).
        차로 선은 입구 자리 (0), 직각 줄 칸 뒤 선은 몸 길이보다 뒤 (로봇이 들어갈 칸) -> 둘을 가르는 가운데
        = 몸 길이 반. 몸 길이까지 받으면 본 화살표 선이 2.5 도 넘게 돌았을 때 1 m 앞 N 칸 뒤 선이 들어옴
        (모의 49 가지 중 2). 직각 끝 = 차로 선 안쪽 가장자리, 나란한 선 = 선 가운데라 차로 선은 늘 입구보다
        선 폭 반쯤 멀게 잼 (6 회차 3~10 mm, tol 5 mm 로는 장마다 갈림)
      - 그쪽 물체 수 = 라이다 점 중 입구에서 몸 길이만큼 안쪽 띠, 로봇보다 앞 (빈칸이 많은 쪽 고르기용 기록)
      - 다 찬 줄 (row_full, 2b): 칸 깊이 띠 (칸 안 물체 = 찬 칸, 12-08 규칙) 의 라이다 점을 선 방향으로 늘어놓아,
        로봇부터 reach 앞까지 칸 폭 이상 점이 없는 틈이 하나도 없을 때만. 약한 반사·라이다 거리 밖 = 틈 =
        카메라가 판단. reach 가 칸 폭보다 짧으면 모름 (찬 줄 아님). 본 선이 돌아 뒷줄 물체가 들어와 빈 칸을 찬
        칸으로 읽는 것은 사용자 12-16 규칙 (못 찾는 자리 = 찬 자리, 화살표 주행이 먼저) 으로 받아들임
실행: 라이브러리 (lot_free_peek, test_free_rows)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import agreeing  # 맞는 장 묶음

SIDES = (1, -1)  # 왼쪽, 오른쪽


def row_marks(segs, p, u, offset, gate, tol):
    """Return {side: (kind 'par' | 'perp', distance m)} of one image's floor lines segs
    [((x0, y0), (x1, y1)[, (end0, end1)])] (odom) beside the line (p, u): the row kind
    and how far to that side its entrance (parallel = lane line) is.
    """
    p, u = np.asarray(p, float), np.asarray(u, float)
    left, out = np.array([-u[1], u[0]]), {}
    for side in SIDES:
        ends, pars = [], []
        for a, b, *real in segs:
            real = real[0] if real else (True, True)
            a, b = np.asarray(a, float) - p, np.asarray(b, float) - p
            sa, sb = side * float(a @ left), side * float(b @ left)
            if min(sa, sb) <= offset:
                continue
            d = b - a
            if abs(float(d @ u)) >= math.cos(gate) * float(np.linalg.norm(d)):
                pars.append((sa + sb) / 2)
            elif real[0 if sa <= sb else 1]:  # 가까운 끝이 진짜 선 끝
                ends.append(min(sa, sb))
        ent = None
        if ends:
            near = np.array(ends)[np.array(ends) <= min(ends) + tol]
            ent = float(near.mean())
        if pars and (ent is None or min(pars) <= ent + tol):
            out[side] = ('par', min(pars))
        elif ent is not None:
            out[side] = ('perp', ent)
    return out


def row_found(marks, k, tol):
    """Return (kind, distance) once k marks [(kind, distance)] of one side agree, else
    None.
    """
    for kind in ('par', 'perp'):
        g = agreeing([(s, 0.0) for m, s in marks if m == kind], tol)
        if len(g) >= k:
            return kind, float(g[:, 0].mean())
    return None


def row_fix(marks, found, k, tol, depth):
    """Return ('par', distance) once k parallel marks agree from tol before to half of
    depth (the shallowest slot = the body length) past the entrance of the row found as
    perpendicular, else None: nearer the entrance than a slot back line could be, so
    that line was the lane line.
    """
    if found is None or found[0] != 'perp':
        return None
    ent, mid = found[1], depth / 2.0  # 차로 선 (0) 과 칸 뒤 선 (depth 이상) 의 가운데
    at = [(s, 0.0) for m, s in marks if m == 'par' and ent - tol <= s <= ent + mid]
    g = agreeing(at, tol)
    return ('par', float(g[:, 0].mean())) if len(g) >= k else None


def row_objects(pts, p, u, robot, side, dist, op):
    """Return how many lidar points (pts Nx2, odom) lie ahead of robot on side, from
    the entrance dist to one body length inside.
    """
    if pts is None or not len(pts):
        return 0
    d = np.asarray(pts, float)[:, :2] - np.asarray(p, float)
    left = np.array([-u[1], u[0]])
    along, off = d @ np.asarray(u, float), side * (d @ left)
    ahead = float(np.asarray(u) @ (np.asarray(robot[:2], float) - p))
    depth = op.body_x[1] - op.body_x[0]
    return int(np.sum((along > ahead) & (off >= dist) & (off <= dist + depth)))


def row_full(pts, p, u, robot, side, dist, size, reach):
    """Return True if every stretch of the slot width along the line (p, u) on side,
    from robot to reach ahead, holds a lidar point (pts Nx2, odom) in the slot band
    from the entrance dist to the slot depth; size = (width along, depth).
    """
    if pts is None or not len(pts) or reach < size[0]:
        return False
    p, u = np.asarray(p, float), np.asarray(u, float)
    d = np.asarray(pts, float)[:, :2] - p
    along, off = d @ u, side * (d @ np.array([-u[1], u[0]]))
    a0 = float(u @ (np.asarray(robot[:2], float) - p))
    inside = (off >= dist) & (off <= dist + size[1])
    band = inside & (along >= a0) & (along <= a0 + reach)
    edges = np.r_[a0, np.sort(along[band]), a0 + reach]
    return not bool(np.any(np.diff(edges) >= size[0]))
