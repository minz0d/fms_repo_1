"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_neighbors.py

평행 주차 칸 둘레의 물체를 경로 계획용 상자로

역할: 주차할 칸 둘레에서 라이다가 본 물체 격자 (occupancy.LidarView.occupied, 지도 좌표) 를 경로 계획용 상자 (Obb) 로
      만든다. 물체 종류 (핑키, 종이 블럭, 둥근 물체 ...) 를 묻지 않는 규칙 하나. ROS 미사용.
방법: (12-08 실물: 종이 블럭 일부를 핑키 원통으로 보고 핑키 차체 크기 상자를 놓아 계획 실패 -> 짐작을 없앰)
      - 찬 칸: 같은 줄의 칸 자리 (우리 칸에서 앞뒤로 1, 2 칸) 사각형 (선 중심) 안에 격자가 min_cells 개 이상이면 그 칸은
        찬 칸 = 사각형 전체가 장애물. 주차된 물체는 그 칸을 차지한다고 봄 (라이다는 차선 쪽 면, 바닥에서 약 125 mm 높이의
        한 줄만 봄: 안 보이는 뒤쪽·아래쪽도 그 칸 안에 있다고 봄)
      - 찬 칸 사각형 밖의 격자 (선을 넘어 나온 부분, 우리 칸으로 들어온 부분, 차로 위 물체) 는 잰 그대로 격자 크기 상자
      - 연석 선보다 바깥 (칸 줄 뒤) 과 우리 칸 중심에서 reach 밖의 격자는 안 봄 (경로가 가지 않는 곳)
한계: 라이다 높이보다 낮은 물체, 그 높이 아래에서 칸 선 밖으로 나온 부분은 보이지 않음 (plans/future_considerations.md 5)
실행: 라이브러리 (slot_parallel_node, 단위 시험에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 거리

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import Obb  # 상자


def neighbor_boxes(occ, slot, sp, cell=0.01, min_cells=2, reach=None):
    """Return (boxes, notes) for occupied lidar cells occ (world) around slot: occupied
    slots and loose cells.

    boxes: one rectangle (slot yaw, line centers) per occupied slot position 1 or 2
           slots before / after ours, then a
    cell-size box for every other cell on the lane side of the curb line within reach
    (default 2 slot lengths + 50 mm).
    notes: one text per front / rear neighbor slot (cells seen there), then the number
           of loose cells.
    """
    reach, hw = (2.0 * sp.length + 0.05 if reach is None else reach), sp.width / 2
    pts = [slot.to_slot((x, y, 0.0))[:2] for x, y in occ]
    pts = [
        (x, y) for x, y in pts if y >= -hw and math.hypot(x, y) <= reach
    ]  # 연석 선 안쪽, 칸 둘레
    count = {
        k: sum(abs(x - k * sp.length) <= sp.length / 2 and y <= hw for x, y in pts)
        for k in (-2, -1, 1, 2)
    }
    full = [
        k for k, n in count.items() if n >= min_cells
    ]  # 찬 칸 (우리 칸 기준 몇 칸 옆)
    boxes = [
        Obb(*slot.to_world((k * sp.length, 0.0, 0.0)), sp.length / 2, hw) for k in full
    ]
    loose = [
        (x, y)
        for x, y in pts
        if not any(abs(x - k * sp.length) <= sp.length / 2 and y <= hw for k in full)
    ]
    boxes += [Obb(*slot.to_world((x, y, 0.0)), cell / 2, cell / 2) for x, y in loose]
    notes = []
    for k in (-1, 1):
        ex, ey, _ = slot.to_world((k * sp.length, 0.0, 0.0))  # 이웃 칸 중심
        notes.append(
            f'slot ({ex:.3f}, {ey:.3f}): '
            + (f'occupied ({count[k]} cells)' if k in full else 'empty')
        )
    return boxes, notes + [f'{len(loose)} loose cells']
