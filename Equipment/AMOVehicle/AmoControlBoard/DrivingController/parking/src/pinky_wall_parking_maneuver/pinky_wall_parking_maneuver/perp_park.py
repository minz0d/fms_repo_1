"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_park.py

직각 주차 칸 경로 (Hybrid A*) 와 칸 선 계산

역할: 직각 칸 (입구가 차로 쪽, 양옆 나눔 선, 안쪽 뒤 선 / 벽) 에 전방 (entry_gear +1) 또는 후방 (-1) 으로 들어가는
      경로와 칸 안 판정, 칸 선 침범 깊이를 계산한다. ROS 미사용.
칸 좌표: 평행 칸과 같은 Slot / SlotParams 를 씀. x = 칸 방향 (입구 -> 안쪽), length = 깊이 (나눔 선 길이),
      width = 폭 (나눔 선 간격). 입구 = x -length/2 (이웃 칸 없음 = 평행의 open end -1), 안쪽 뒤 =
      +length/2.
방법: 평행 칸 계산을 90 도 돌린 칸 (turned) 에 그대로 씀 (새 숫자 없음):
      - 양옆 이웃 칸 상자 = 돌린 칸의 앞뒤 이웃 칸 상자 (slot_lines.line_boxes, keep_lines + line_margin)
      - 안쪽 뒤 상자 = 칸의 앞쪽 (+1) 이웃 상자 (입구 -1 은 open end)
      - 칸 선 침범 (intrusion) = 돌린 칸의 line_intrusion (깊이 띠 안에서 나눔 선 밖으로 나간 깊이)
      - 뒤 선 넘침 (overshoot) = 칸의 line_intrusion (입구는 open end)
      - 라이다 물체 격자 (모양 무관, 기둥·핑키·벽) = 점 장애물 (Obstacles.points, 장애물 여유 margin)
      목표 = 차체 중심이 칸 중심, 방향 = 칸 방향 (전방) / 반대 (후방). 끝은 그 기어로 직진 (runway, car_path 와 같음).
      칸 안 (inside) = 차체 네 모서리가 칸 선에서 line_margin 안쪽 (정렬이 필요한지 판정)
실행: 라이브러리 (perp_steps, test_perp_park)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.hybrid_astar import HybridAStar  # 경로 계획
from pinky_wall_parking_maneuver.obstacles import (
    Obstacles,  # 장애물 묶음
    robot_obb,  # 내 차체
)
from pinky_wall_parking_maneuver.slot_lines import (
    line_boxes,  # 이웃 칸 상자
    line_intrusion,  # 칸 선 침범 깊이
)
from pinky_wall_parking_maneuver.slot_parallel import Slot  # 칸 좌표
from pinky_wall_parking_maneuver.slot_skip import plan_why  # 실패 이유

MOUTH = (-1,)  # 입구 쪽 끝 (이웃 칸 없음)


def turned(slot, sp):
    """Return (slot, sp) turned 90 deg: its along axis runs across the row, so the
    parallel front / rear neighbor logic covers the side neighbors.
    """
    return (
        Slot(slot.cx, slot.cy, slot.yaw + math.pi / 2, 1),
        replace(sp, length=sp.width, width=sp.length, open_ends=()),
    )


def perp_boxes(slot, sp):
    """Return the keep-out boxes: side neighbor slots and the zone behind the back
    line (keep_lines, line_margin).
    """
    side = line_boxes(*turned(slot, sp))
    return side + line_boxes(slot, replace(sp, open_ends=MOUTH))


def intrusion(pose, slot, sp, op):
    """Return how far (m) the body enters the side neighbor slots (within the slot
    depth band).
    """
    return line_intrusion(pose, *turned(slot, sp), op)


def overshoot(pose, slot, sp, op):
    """Return how far (m) the body crosses the back line (the entrance is open)."""
    return line_intrusion(pose, slot, replace(sp, open_ends=MOUTH), op)


def inside(pose, slot, sp, op):
    """Return True if all body corners are line_margin inside the slot lines."""
    m = sp.line_margin
    for x, y in robot_obb(pose, op).corners():
        sx, sy, _ = slot.to_slot((x, y, 0.0))
        if abs(sx) > sp.length / 2 - m or abs(sy) > sp.width / 2 - m:
            return False
    return True


def perp_goal(slot, op, gear):
    """Return the goal base pose: body center on the slot center, facing in (gear +1,
    front entry) or out (-1, rear entry).
    """
    yaw = slot.yaw if gear > 0 else slot.yaw + math.pi
    c = (op.body_x[0] + op.body_x[1]) / 2  # base -> 차체 중심 (앞 +)
    x, y = slot.cx - c * math.cos(yaw), slot.cy - c * math.sin(yaw)
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


def perp_area(start, slot, sp):
    """Return the search bounds (x0, x1, y0, y1, world): the slot, area x depth in front
    of its entrance and to its sides, and the start +- one depth.
    """
    a, d, w = sp.area * sp.length, sp.length, sp.width
    pts = [
        slot.to_world((x, y, 0.0))[:2]
        for x in (-d / 2 - a, d / 2)
        for y in (-w / 2 - a, w / 2 + a)
    ]
    pts += [(start[0] + dx, start[1] + dy) for dx in (-d, d) for dy in (-d, d)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def plan_perp(start, slot, cells, car, op, sp, hp=None, why=None):
    """Return gears from start into the slot (Hybrid A*), or None.

    cells: lidar occupied cells (world, Nx2). why (dict): why["reason"] on return.
    """
    why = why if why is not None else {}
    obs = Obstacles(
        boxes=perp_boxes(slot, sp), points=np.asarray(cells, float).reshape(-1, 2)
    )
    goal = perp_goal(slot, op, sp.entry_gear)
    planner = HybridAStar(obs, perp_area(start, slot, sp), car, op, hp)
    gears = planner.plan(start, goal, sp.entry_gear)
    why['reason'] = 'ok' if gears else plan_why(planner, start)  # slot_skip
    return gears
