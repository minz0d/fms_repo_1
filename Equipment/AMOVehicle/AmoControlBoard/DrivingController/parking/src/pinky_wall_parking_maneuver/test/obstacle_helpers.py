"""src/pinky_wall_parking_maneuver/test/obstacle_helpers.py - 시험 장면의 세워 둔 차 상자

역할: 시험 장면에 위치·방향을 아는 차 (핑키 크기) 를 장애물 상자로 둔다 (장면을 만드는 쪽이 아는 값, 인식 아님).
      예전 obstacles.pinky_obstacle (라이다 원통 -> 핑키 상자) 를 없애면서 시험에서 쓰던 상자만 여기로 옮김 (12-13).
실행: 시험 도우미 (test_hybrid_astar, test_lot_route, test_obstacles)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import Obb, body_half  # 상자, 차체 치수


def parked_box(center, yaw, p):
    """Return the box (with the obstacle margin) of a car of Pinky size whose body
    center is at center (x, y), facing yaw.
    """
    hl, hw, _ = body_half(p)  # 차체 반치수
    return Obb(center[0], center[1], yaw, hl + p.margin, hw + p.margin)
