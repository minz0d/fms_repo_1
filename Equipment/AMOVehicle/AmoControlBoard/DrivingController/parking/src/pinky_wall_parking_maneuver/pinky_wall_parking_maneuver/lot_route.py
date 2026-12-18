"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_route.py

주차장 지도 길 계산 (차선 바꿈, U 턴, 출구)

역할: 지도로 달리는 구간의 목표 자세와 경로를 정한다 (lot_drive 가 부름). 모두 전진만 (차로 주행), 장애물은 보지 않음
      (지도 길, 앞 물체는 노드의 라이다 감시가 멈춤). ROS 미사용.
- 차선 바꿈 (lane_change): 평행 줄 탐색 시작 (첫 나눔 선 lead 앞) 중 lead_max 이하로 가장 큰 lead
- 화살표 따라가기 (join_line): 화살표 선 (p0 -> p1 방향) 위에서 p0 부터 다음 화살표 쪽으로 가며 전진만으로 닿는
  가장 가까운 점. 도면의 화살표 모서리 (반경 120 mm) 가 로봇 최소 회전 반경 (150 mm) 보다 작아 꺾는 곳에 딱 맞출 수
  없으므로 선 위 어디든 그 방향으로 올라타면 됨. 경로는 한쪽으로만 꺾음: 화살표 선이나 지금 달리는 선 (로봇 방향) 을
  반대쪽으로 넘는 경로 (반대로 크게 돌아 들어오는 S 자, 벽·주차 칸 쪽) 는 버림. 허용 = 경로 점 간격 (CarParams.step)
- 출구 (exit_goal): 출구 화살표 머리 (p1), 방향 p0 -> p1
- 후보 간격 = 경로 점 간격 (CarParams.step)
실행: 라이브러리 (lot_drive, test_lot_route)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향
from dataclasses import replace  # 속도 바꾼 차량 파라미터

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import plan  # Reeds-Shepp 경로
from pinky_wall_parking_maneuver.lot_map import (
    search_start,  # 탐색 시작 자세
    stations,  # 나눔 선 위치
    travel,  # 진행 방향
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 크기
from pinky_wall_parking_maneuver.pose_math import relative  # 출발 기준 목표

NOISE = 1e-9  # 부동소수 잡음 (m, rad): 이보다 작은 옆·각도 차이는 0 (forward)


def forward(odom, goal, cp):
    """Return the gears from odom to goal (both odom frame) if all go forward, else
    None.

    Planned from odom as the origin: rsplan tests its straight candidate with t >= 0
    and v >= 0 and no slack, so a goal straight ahead lost it to float noise (about 3 %
    of straight goals: a 5 piece back-and-forth path, 12-15 center_weak N7_exit_2,
    P1_f_1). Side and angle offsets below NOISE are that noise and set to zero.
    """
    x, y, a = relative(odom, goal)
    a = math.remainder(a, 2 * math.pi)
    if abs(y) < NOISE and abs(a) < NOISE:  # 똑바로 앞 = 잡음 지움
        y = a = 0.0
    gears = plan((0.0, 0.0, 0.0), (x, y, a), cp, final_dir=1)
    if not gears or any(d != 1 for _, d in gears):
        return None
    c, s = math.cos(odom[2]), math.sin(odom[2])
    return [
        (
            np.column_stack(
                (
                    odom[0] + c * g[:, 0] - s * g[:, 1],
                    odom[1] + s * g[:, 0] + c * g[:, 1],
                    odom[2] + g[:, 2],
                )
            ),
            d,
        )
        for g, d in gears
    ]


def at_speed(cp, v):
    """Return CarParams cp driving at most v (m/s): the search speed of the lanes."""
    return replace(cp, v_max=v, v_slow=min(cp.v_slow, v))


def length(gears):
    """Return the total path distance (m) of gears."""
    return float(sum(np.hypot(*np.diff(g[:, :2], axis=0).T).sum() for g, _ in gears))


def lane_change(odom, pose, to_odom, row, offset, lead_max, cp, at=None):
    """Return (gears, lead, goal map pose) to the search start of row (before the
    divider at station at, None = the first), the largest lead <= lead_max reachable
    forward only, or (None, 0.0, None).

    pose: robot map pose, to_odom: map pose -> odom pose.
    """
    u = travel(row, pose[2])
    at = stations(row, u)[0] if at is None else at
    ahead = at - float(u @ (np.array(pose[:2]) - row.lane[0]))  # 그 나눔 선까지 (m)
    for lead in np.arange(min(lead_max, ahead), 0.0, -cp.step):
        goal = search_start(row, pose[2], offset, lead, at)
        if gears := forward(odom, to_odom(goal), cp):
            return gears, float(lead), goal
    return None, 0.0, None


def heading(line):
    """Return (unit direction (2,), yaw) of an arrow line p0 -> p1."""
    d = line[1] - line[0]
    u = d / np.linalg.norm(d)
    return u, math.atan2(u[1], u[0])


def side_of(p, u, q):
    """Return +1 if point q is left of the line through p along unit u, else -1."""
    d = np.asarray(q[:2], float) - p
    return 1.0 if u[0] * d[1] - u[1] * d[0] >= 0 else -1.0


def crosses(pts, p, u, side, tol):
    """Return True if a point of pts (Nx2, map) lies beyond the line through p along u
    on the side opposite to side by more than tol.
    """
    d = pts - p
    return bool(np.any(side * (u[0] * d[:, 1] - u[1] * d[:, 0]) < -tol))


def body_corners(gears, to_map, op):
    """Return the body corners (Nx2, map) at every pose of gears (odom frame)."""
    (r, f), w = op.body_x, op.body_w
    out = []
    for g, _ in gears:
        for q in g:
            x, y, a = to_map(q)
            c, s = math.cos(a), math.sin(a)
            out += [
                (x + c * bx - s * by, y + s * bx + c * by)
                for bx in (r, f)
                for by in (-w, w)
            ]
    return np.array(out)


def enters(pts, line, side, tol):
    """Return True if a point of pts lies beyond the segment line (2, 2) on the side
    opposite to side by more than tol, within the segment's extent.
    """
    u, _ = heading(line)
    d = pts - line[0]
    along = d @ u
    inside = (along >= 0.0) & (along <= float(u @ (line[1] - line[0])))
    return crosses(pts[inside], line[0], u, side, tol)


def join_line(odom, pose, maps, line, toward, cp, keep_out=()):
    """Return (gears, goal map pose) to the nearest point on the arrow line (heading
    p0 -> p1) reachable forward only, searched from p0 up to the point next to toward
    (the next arrow tail), or (None, None).

    The path turns one way only: it must not cross the arrow line, nor the line the
    robot is on now (its heading), to the far side. The body (rear corner swings out in
    a turn) must not cross a keep_out line (row lane lines: parked cars beyond) away
    from the robot's side. pose: robot map pose, maps: (to_odom, to_map).
    """
    to_odom, to_map = maps
    op = ObsParams()  # 차체 크기
    u, yaw = heading(line)
    r0 = np.array(pose[:2], float)
    ru = np.array([math.cos(pose[2]), math.sin(pose[2])])  # 지금 진행 방향
    turn = 1.0 if math.remainder(yaw - pose[2], 2 * math.pi) >= 0 else -1.0  # 왼 +1
    for s in np.arange(0.0, float(u @ (toward - line[0])) + 1e-9, cp.step):
        p = line[0] + u * s
        goal = (float(p[0]), float(p[1]), yaw)
        if not (gears := forward(odom, to_odom(goal), cp)):
            continue
        pts = np.array([to_map(q)[:2] for g, _ in gears for q in g])
        if not crosses(
            pts, line[0], u, side_of(line[0], u, r0), cp.step
        ) and not crosses(pts, r0, ru, turn, cp.step):
            body = body_corners(gears, to_map, op)
            if not any(
                enters(body, k, side_of(k[0], heading(k)[0], r0), cp.step)
                for k in keep_out
            ):
                return gears, goal
    return None, None


def exit_goal(line):
    """Return the exit pose (map): the arrow head p1, heading p0 -> p1."""
    _, yaw = heading(line)
    return float(line[1][0]), float(line[1][1]), yaw


def legs(lot):
    """Return the route after a full row: [(arrow line, next arrow tail), ...] for the
    U-turn arrows, then the exit arrow line (None if the map has no exit).
    """
    if lot.out is None:
        return [], None
    nxt = [ln[0] for ln in lot.uturn[1:]] + [lot.out[0]]  # 다음 화살표 꼬리
    return list(zip(lot.uturn, nxt, strict=True)), lot.out
