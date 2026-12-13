"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_parallel.py

평행 주차 칸 경로 (칸 밖 Hybrid A* + 칸 안 탐색)

역할: 앞뒤에 차가 선 평행 칸 (핑키 170 x 120 mm = 실제 6.0 x 2.0 m 칸을 중형 세단 비율로, 또는 230 mm 칸) 에
      차량식으로 들어가는 경로와, 들어간 뒤 마무리 정렬 경로를 만든다. ROS 미사용.
방법: 칸 안 = slot_search.InSlot (출차 역순, style multi = 다점 왕복 / video = 후진 S 자 + 짧은 전진).
      칸 밖 = 지금 자세 -> 칸 안 경로 시작 자세까지 hybrid_astar (이웃 상자 + 연석, 칸 안과 같은 여유).
      둘을 이어 car_path 기어 목록으로 낸다 (PathFollower 로 추종). 정렬 = InSlot.align (지금 자세 -> 허용 범위,
      추종 오차로 연석 여유 안쪽에 서도 빠져나오도록 정렬만 연석 여유 0).
      정렬 시작 자세가 칸 선을 이미 넘어 있으면 그 선만 넘은 만큼 물리고 찾는다 (slot_free.free_lines).
      연석 = 선에서 curb_margin 안쪽까지 (칸 폭 120 mm - 차체 110 mm = 양쪽 5 mm 라 이웃 여유 8 mm 와 따로).
      칸 안 반경 = R x 1.2 (0.18 m): R 그대로면 추종이 더 꺾을 여유가 없어 끝 방향 오차 약 8 deg (이상 기구학 시험).
      keep_lines = 앞뒤 이웃 칸 사각형 (나눔 선 중심부터, 연석 선 ~ 차선 쪽 선) 도 장애물 (칸 선 넘지 않기).
        line_margin = 그 사각형을 칸 쪽으로 늘린 여유 (인식·추종 오차 흡수, 장애물 부풀리기). line_intrusion 은 원래 선
        기준
      line_intrusion = 차체가 이웃 칸 안으로 들어간 깊이 (칸 띠로 자른 차체 다각형, 주행 감시용).
      side_overshoot = 차체가 칸 폭 방향 선 (차선 쪽 / 연석 쪽) 을 넘은 깊이 (끝 자세 평가용).
      이웃 칸 상자 (neighbor_boxes, object_box) 는 slot_neighbors.py
      plan_inside = 칸 안 경로만 먼저 (출발 자세와 무관: 로봇이 멈추는 동안 계산해 plan_slot_parallel 의 inside 로
      넘김). plan_area = 칸 밖 계획 범위 (칸과 출발 자세 둘레, 칸 길이의 area 배). 판·주차장 크기는 쓰지 않음.
      max_gears = 전체 기어 수 상한. 넘으면 못 들어가는 칸 (짧은 왕복 수십 번은 추종기가 따라가지 못함:
        170 mm 칸 + keep_lines 는 칸 안 85 번, 끝 위치 폭 방향 약 40 mm 어긋남). why (dict) 에 실패 이유.
실행: 라이브러리 (주차 노드, 단위 시험에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import (
    dataclass,  # 파라미터 묶음
    replace,  # 파라미터 일부 바꾸기
)

from pinky_wall_parking_maneuver.astar_motion import gears_of  # 기어 나누기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.hybrid_astar import HybridAStar  # 칸 밖 계획
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    Obstacles,  # 장애물 묶음
)
from pinky_wall_parking_maneuver.slot_free import free_lines  # 넘은 칸 선 물리기
from pinky_wall_parking_maneuver.slot_lines import line_boxes
from pinky_wall_parking_maneuver.slot_search import InSlot  # 칸 안 탐색


@dataclass
class SlotParams:
    length: float = 0.170  # 칸 길이 (m, 차체 1.44 배)
    width: float = 0.120  # 칸 폭 (m, 차체 1.09 배)
    margin: float = 0.008  # 이웃 차 여유 (m, 시뮬 추종 오차 약 9 mm)
    curb_margin: float = 0.003  # 연석 선 안쪽 여유 (m, 칸 폭 여유 5 mm 안)
    radius: float = 0.18  # 칸 안 계획 반경 (m, R 0.15 x 1.2)
    ds: float = 0.001  # 움직임 검사 간격 (m)
    reach: float = 0.25  # 한 번 움직임 최대 길이 (m)
    key_xy: float = 0.002  # 같은 상태 판정 x, y (m)
    key_deg: float = 1.0  # 같은 상태 판정 yaw (deg)
    timeout: float = 300.0  # 출차 탐색 안전 시간 한도 (s)
    max_nodes: int = 60000  # 출차 탐색 노드 한도 (PC 무관, 31740 x 1.9)
    max_yaw: float = math.radians(45.0)  # 칸 방향과의 최대 각도 (rad)
    entry_gear: int = -1  # 칸에 처음 들어가는 기어
    style: str = 'multi'  # multi / video
    max_changes: int = 1  # video: 칸 안 기어 전환 한도
    tol_yaw: float = math.radians(1.0)  # 정렬 허용 방향 (rad)
    tol_y: float = 0.004  # 정렬 허용 옆 (m)
    tol_x: float = 0.015  # 정렬 허용 길이 방향 (m)
    align_timeout: float = 60.0  # 정렬 탐색 안전 시간 한도 (s)
    align_max_nodes: int = 10000  # 정렬 탐색 노드 한도 (기준 장면 1~2 개)
    align_min: float = 0.012  # 정렬 한 번 움직임 최소 길이 (m)
    keep_lines: bool = False  # True: 앞뒤 이웃 칸도 장애물 (칸 선 넘지 않기)
    line_margin: float = 0.0  # keep_lines 칸 선 여유 (m, 칸 쪽으로)
    open_ends: tuple = ()  # 이웃 칸이 없는 끝 (-1 뒤 / +1 앞, 칸 방향): 상자 없음
    unseen_ends: tuple = ()  # 끝 너머를 덜 본 끝: 계획 실패 때만 상자 없이 다시
    max_gears: int = 30  # 전체 기어 수 상한 (230 칸 13, 170 칸 23~24)
    area: float = 2.0  # 칸 밖 계획 범위 = 칸 길이의 이 배수


@dataclass
class Slot:
    cx: float  # 칸 중심 x (world, m)
    cy: float  # 칸 중심 y (world, m)
    yaw: float  # 칸 길이 방향 (world, rad)
    side: int = 1  # 차선 쪽 = 칸 왼쪽 (+1) / 오른쪽 (-1)

    def to_world(self, p):
        """Convert a slot-frame pose (x, y, yaw) to world."""
        x, y, a = p[0], self.side * p[1], self.side * p[2]  # 오른쪽 칸은 y 뒤집기
        c, s = math.cos(self.yaw), math.sin(self.yaw)  # 칸 방향
        return (
            self.cx + c * x - s * y,
            self.cy + s * x + c * y,
            math.atan2(math.sin(a + self.yaw), math.cos(a + self.yaw)),
        )

    def to_slot(self, p):
        """Convert a world pose (x, y, yaw) to the slot frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)  # 칸 방향
        dx, dy = p[0] - self.cx, p[1] - self.cy  # 칸 중심 기준
        a = math.atan2(
            math.sin(p[2] - self.yaw), math.cos(p[2] - self.yaw)
        )  # 칸 기준 방향
        return (c * dx + s * dy, self.side * (-s * dx + c * dy), self.side * a)


def plan_area(start, slot, sp):
    """Return the outside search bounds (x0, x1, y0, y1, world) around the slot and the
    start, in slot lengths.

    Slot frame: along +-area x length, from the curb side half a slot width beyond the
    curb line to area x length beyond the lane line; plus the start +- one slot length.
    No board or lot size is assumed.
    """
    a, w = sp.area * sp.length, sp.width
    pts = [slot.to_world((x, y, 0.0))[:2] for x in (-a, a) for y in (-w, w / 2 + a)]
    pts += [
        (start[0] + dx, start[1] + dy)
        for dx in (-sp.length, sp.length)
        for dy in (-sp.length, sp.length)
    ]
    return (
        min(p[0] for p in pts),
        max(p[0] for p in pts),
        min(p[1] for p in pts),
        max(p[1] for p in pts),
    )


def plan_inside(slot, neighbors, op, sp=None):
    """Return the in-slot park moves (world, reversed unpark) or None; they do not
    depend on the start pose.
    """
    return InSlot(slot, neighbors, op, sp or SlotParams()).park()


def plan_slot_parallel(
    start, slot, neighbors, bounds, car, op, sp=None, hp=None, why=None, inside=()
):
    """Return gears from start into a parallel slot (outside: Hybrid A*, inside:
    reversed unpark), or None.

    If why (dict) is given, why["reason"] says why None was returned (or "ok").
    inside: the result of plan_inside computed earlier (moves or None); () = compute it
            here.
    """
    sp, why = (
        sp or SlotParams(),
        why if why is not None else {},
    )  # 칸 파라미터, 실패 이유
    inside = (
        plan_inside(slot, neighbors, op, sp) if inside == () else inside
    )  # 칸 안 경로
    if (
        inside is None or len(inside) > sp.max_gears
    ):  # 칸 안만으로 상한을 넘으면 칸 밖은 안 봄
        why['reason'] = (
            'in-slot not found'
            if inside is None
            else f'too many gears (in-slot {len(inside)})'
        )
        return None
    entry = inside[0][0][0]  # 칸 안 경로 시작 자세
    curb = slot.to_world(
        (0.0, -sp.width / 2 + sp.curb_margin - 0.5, 0.0)
    )  # 연석 상자 (선 안쪽 여유)
    boxes = [
        Obb(b.cx, b.cy, b.yaw, b.hl + sp.margin, b.hw + sp.margin) for b in neighbors
    ]
    boxes += line_boxes(slot, sp)  # 칸 선 넘지 않기 (keep_lines)
    obs = Obstacles(
        boxes=boxes + [Obb(curb[0], curb[1], slot.yaw, 2.0, 0.5)]
    )  # 칸 밖 장애물
    outside = HybridAStar(obs, bounds, car, op, hp).plan(start, entry, inside[0][1])
    if outside is None:
        why['reason'] = 'outside not found'
        return None
    pts = [(x, y, a, d) for g, d in outside for x, y, a in g]  # 칸 밖 점
    pts += [(x, y, a, d) for g, d in inside for x, y, a in g[1:]]  # 칸 안 점
    gears = gears_of(pts, car.min_gear)
    why['reason'] = (
        'ok' if len(gears) <= sp.max_gears else f'too many gears ({len(gears)})'
    )
    return gears if len(gears) <= sp.max_gears else None


def plan_align(pose, slot, neighbors, car, op, sp=None):
    """Return alignment gears from pose (inside the slot), [] if aligned, or None if not
    found.
    """
    sp = replace(
        sp or SlotParams(), curb_margin=0.0, style='multi'
    )  # 정렬: 연석 선까지, 기어 번갈아
    ins = InSlot(slot, neighbors, op, sp)
    free_lines(ins, slot.to_slot(pose), len(neighbors))  # 이미 넘은 칸 선은 그만큼 물림
    moves = ins.align(pose)  # 정렬 움직임
    if not moves:
        return moves
    pts = [(x, y, a, d) for g, d in moves for x, y, a in g]  # 점 (기어 포함)
    return gears_of(pts, car.min_gear)
