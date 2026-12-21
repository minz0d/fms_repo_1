"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/free_geom.py

지도 없이 화살표 따라 달릴 때의 계산 (라이다 빈 거리, 본 화살표 확정, 꺾는 길의 차체 검사)

역할: lot_free 가 쓰는 순수 계산. 모두 odom 좌표 (지도 안 씀). ROS 미사용.
방법: - clear: 지금 자리에서 방향 u 로 차체 폭 (반폭 + 여유) 띠 안의 라이다 점 중 가장 가까운 앞 거리에서
        차체 앞끝과 여유를 뺀 거리 = 그만큼 곧게 가도 닿지 않음. 점이 없으면 inf
      - arrow_hit: 본 화살표 한 장 -> (머리 x, 머리 y, 방향 cos, sin, 몸통 길이). 방향을 각 대신 단위
        벡터로 두어 +-180 deg 에서 평균이 깨지지 않음
      - agreeing: 모은 장 중 머리가 서로의 평균에서 tol 안에 모인 가장 큰 묶음 (확정 = k 장 이상, 튄 장
        빼기, 사용자 12-16 승인; 12-16 arrowchk_free_x2_2 첫 U 턴 8 장 중 한 장이 7~10 mm 튀어 "마지막 k 장
        모두 tol 안" 이 세 번 다 실패). 장마다 그 둘레 tol 안 장 -> 평균 -> 평균 tol 안 장 을 안 바뀔 때까지
        되풀이, 마지막에 모두 평균 tol 안인지 확인
      - arrow_line: 확정된 장들의 평균 -> (꼬리, 머리, 방향 u) (머리 + 몸통 길이로 꼬리)
      - body_hits: 경로의 자세마다 차체 사각형 (여유 포함) 안에 라이다 점이 있는지 (꺾는 길 검사, 지도의
        줄 경계 선 대신 본 물체). 출발 자세에서 이미 차체 안인 점 = 자기 몸·근거리 잡음이라 뺌
실행: 라이브러리 (lot_free, test_lot_free)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def unit(yaw):
    return np.array([math.cos(yaw), math.sin(yaw)])


def clear(pts, p, u, op):
    """Return how far (m) the body can go straight from p (2,) along unit u before a
    lidar point (pts Nx2, odom) comes within the margin, inf if none is in the way.
    """
    if pts is None or not len(pts):
        return math.inf
    d = np.asarray(pts, float)[:, :2] - p
    along, side = d @ u, u[0] * d[:, 1] - u[1] * d[:, 0]
    ahead = along[(along > 0.0) & (np.abs(side) <= op.body_w + op.margin)]
    if not len(ahead):
        return math.inf
    return max(0.0, float(ahead.min()) - op.body_x[1] - op.margin)


def arrow_hit(tail, head):
    """Return one sighting (head x, head y, cos, sin, shaft length) of an arrow."""
    t, h = np.asarray(tail, float), np.asarray(head, float)
    n = float(np.linalg.norm(h - t))
    u = (h - t) / n
    return float(h[0]), float(h[1]), float(u[0]), float(u[1]), n


def agreeing(hits, tol):
    """Return the largest group (M rows, M may be 0) of the sightings hits (rows whose
    first two values are the place, e.g. the head) whose places all lie within tol of
    the group mean place.
    """
    h = np.asarray(hits, float)
    h = h.reshape(len(h), -1) if len(h) else h.reshape(0, 2)  # 앞 두 값 = 모을 자리
    best = h[:0]
    for seed in h:
        near = np.hypot(*(h[:, :2] - seed[:2]).T) <= tol
        for _ in range(len(h)):  # 묶음이 안 바뀔 때까지
            m = h[near, :2].mean(0)
            now = np.hypot(*(h[:, :2] - m).T) <= tol
            if not now.any() or (now == near).all():
                break
            near = now
        g = h[near]
        ok = len(g) and np.hypot(*(g[:, :2] - g[:, :2].mean(0)).T).max() <= tol
        if ok and len(g) > len(best):
            best = g
    return best


def arrow_line(mean):
    """Return (tail (2,), head (2,), unit u (2,)) of the mean sighting mean."""
    h, u = np.array(mean[:2], float), np.array(mean[2:4], float)
    u = u / np.linalg.norm(u)
    return h - u * mean[4], h, u


def inside(pts, pose, op):
    """Return the mask of the points (Nx2) inside the body (with the margin) at pose."""
    (r, f), w, m = op.body_x, op.body_w, op.margin
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = pts[:, 0] - pose[0], pts[:, 1] - pose[1]
    bx, by = c * dx + s * dy, -s * dx + c * dy  # 차체 좌표
    return (bx > r - m) & (bx < f + m) & (np.abs(by) < w + m)


def body_hits(gears, pts, op):
    """Return True if a lidar point (pts Nx2, odom) lies inside the body (with the
    margin) at a pose of gears (odom frame paths). Points inside the body at the first
    pose are the robot itself (or near-range noise) and are left out.
    """
    if pts is None or not len(pts) or not gears:
        return False
    pts = np.asarray(pts, float)[:, :2]
    pts = pts[~inside(pts, gears[0][0][0], op)]
    return any(np.any(inside(pts, q, op)) for g, _ in gears for q in g)
