"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_gentle.py

줄 옮김 길을 닿는 가장 완만한 반경으로 짜기

역할: lot_drive 가 평행 줄 탐색 시작으로 옮길 때 (lane_enter) 부름. ROS 미사용.
배경: 최단 경로 (lot_route.forward) 는 옆으로 조금 옮길 때도 계획 반경 (최소 반경 x plan_margin) 으로 꺾고
      나머지를 곧게 감. 2 배 속도에서는 추종기가 한도까지 돌아도 못 따라가 넘침 (12-15 실물
      arrowchk_uturn_x2_1: 0.37 m 앞 0.11 m 옆 S 자 끝이 19 deg). 같은 출발·목표에서 꺾음을 고르게 펴면
      필요한 회전이 줄어 추종 여유가 생김 (늦은 odom 은 lot_predict 가 따로 앞당김).
방법: 반경을 지금 계획 반경과 위 한계 (끝 직진 runway 앞까지를 다 쓰는 같은 두 호, 곧은 구간 없음:
      R = (x^2 + y^2) / 4|y|) 사이에서 반씩 줄여 (경로 점 간격까지) 닿는 가장 큰 값. 새 숫자 없음.
한계: 목표가 정해진 길만 (가장 가까운 점을 고르는 직각 탐색 선 올라타기, U 턴 화살표 올라타기는 그 점이
      최소 반경으로 겨우 닿는 점이라 펼 여유가 없어 그대로).
실행: 라이브러리 (lot_drive, test_lot_gentle)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from dataclasses import replace  # 반경 바꾼 차량 파라미터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_route import NOISE, forward  # 전진만 경로
from pinky_wall_parking_maneuver.pose_math import relative  # 출발 기준 목표


def gentle(odom, goal, cp):
    """Return forward gears from odom to goal (odom frame) planned with the largest
    turning radius that still reaches it (forward with cp if none larger does), or
    None.

    The shortest path turns at the planning radius (R x plan_margin) even for a small
    side step; at 2x speed the follower then turns at its limit and cannot catch up
    (file header). Upper bound = two equal arcs that use the whole way: R = (x^2 +
    y^2) / 4|y| (x ahead before the runway, y to the side), halved down to the path
    point spacing.
    """
    x, y, _ = relative(odom, goal)
    lo = cp.turn_radius * cp.plan_margin  # 지금 계획 반경
    hi = ((x - cp.runway) ** 2 + y * y) / (4.0 * abs(y)) if abs(y) > NOISE else lo
    best = None
    while hi - lo > cp.step:
        mid = (lo + hi) / 2.0
        gears = forward(odom, goal, replace(cp, plan_margin=mid / cp.turn_radius))
        if gears:
            best, lo = gears, mid
        else:
            hi = mid
    return best or forward(odom, goal, cp)
