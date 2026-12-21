"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/guard_swept.py

지도 길 앞 감시의 도는 동안 차체 자리 (라이다)

역할: lot_guard 가 search_guard.guard_hit 에 더해 씀. ROS 미사용.
배경: 앞 감시 상자는 차체 폭 (+ 여유) 앞만 봄. 최대 곡률 (R 0.15 m) 로 돌면 뒤 바깥 모서리가 옆으로 약
      11 mm 나가는데 그 자리는 안 봄 (12-15 실물 충돌 검토).
방법: swept_hit: 지금 명령 (v, w) 의 원호로 guard_gap 만큼 간 자세의 차체 사각형 안에 든 점 (지금 차체 안
      점 = 자기 몸은 뺌) 이 min_pts 개 이상이면 멈출 이유. 똑바로 갈 때는 그 자리가 앞 상자 안이라
      guard_hit 와 같음 (돌 때만 더 봄).
      (12-15 처음 안의 "앞 상자를 지나는 빔이 모두 상자 너머에서 돌아와야 풂" 은 뺌: 실물 라이다는 물체가
      없어도 상자를 지나는 빔 약 200 개 중 값 없는 빔이 늘 있어 오늘 녹화 4 개에서 한 번도 안 맞음)
실행: 라이브러리 (lot_guard, test_guard_swept)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import compose  # 자세 곱


def arc_pose(pose, v, w, dist):
    """Return the pose after driving dist (m) along the arc of command (v, w)."""
    s = math.copysign(dist, v)  # 진행 방향 (뒤로 = -)
    k = w / v  # 곡률
    if abs(k * s) < 1e-9:
        return compose(pose, (s, 0.0, 0.0))
    a = k * s
    return compose(pose, (math.sin(a) / k, (1.0 - math.cos(a)) / k, a))


def in_body(pts, pose, op):
    """Return a mask of the points (Nx2) inside the body rectangle at pose."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = pts - np.asarray(pose[:2], float)
    x, y = d @ [c, s], d @ [-s, c]
    return (x >= op.body_x[0]) & (x <= op.body_x[1]) & (np.abs(y) <= op.body_w)


def swept_hit(pts, pose, op, v, w, gap, min_pts=2):
    """Return a log text if lidar points (Nx2, odom) lie in the body at the pose gap
    (m) ahead along the arc of command (v, w) and not in the body now.
    """
    pts = np.asarray(pts, float).reshape(-1, 2)
    if not v or len(pts) == 0:
        return None
    hit = in_body(pts, arc_pose(pose, v, w, gap), op) & ~in_body(pts, pose, op)
    if hit.sum() < min_pts:
        return None
    return (
        f'guard: object in the body swept {gap * 1000:.0f} mm along the turn '
        f'({int(hit.sum())} lidar points), stop'
    )
