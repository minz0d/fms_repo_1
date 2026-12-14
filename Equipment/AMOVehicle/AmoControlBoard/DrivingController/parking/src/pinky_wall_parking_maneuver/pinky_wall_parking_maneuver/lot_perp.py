"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_perp.py

주차장 지도의 직각 칸 줄 (N, M, P) 계산

역할: 직각 줄 (kind perp) 의 칸 중심·방향·크기와 시험 출발 자세를 지도 (장면 선) 에서 계산한다 (lot_map 이 읽고, lot_sim
      launch 와 lot_drive 가 씀). ROS 미사용.
- 지도 줄 항목: dividers (나눔 선 이름 앞부분), drive (그 줄 앞 차로를 달리는 화살표 선 이름: 차로 가운데 = 선 위치,
      진행 방향 = 화살표 방향), slots (칸 이름, 진행 순서, '-' = 칸이 아닌 나눔 선 사이 (기둥 틈))
- 칸: 진행 방향으로 이웃한 나눔 선 둘 사이. 폭 = 두 나눔 선 간격, 깊이 = 나눔 선 길이. 칸 입구 = 나눔 선의 차로 쪽 끝
      (직각 칸 앞에는 선이 없음), 칸 방향 (yaw) = 입구 -> 안쪽 (뒤 선 / 벽 쪽)
- 시험 출발 (3a): 차로 가운데 (drive 선 위) 에서 칸 중심과 나란한 자리, 진행 방향 (탐색이 칸을 확정하고 멈출 자리로 봄,
      3b 에서 탐색으로 바뀜)
좌표: 지도 좌표 m, 각도 rad
실행: 라이브러리 (lot_map, lot_sim.launch.py, test_lot_perp)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import dataclass  # 줄 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


@dataclass
class PerpRow:
    name: str  # 줄 이름 (N, M, P)
    divs: list  # 나눔 선 양 끝 [(2, 2), ...], 진행 방향 순서
    slots: list  # 칸 이름 (진행 순서, '-' = 칸 아님)
    drive: np.ndarray  # 차로 화살표 선 양 끝 (2, 2)


def drive_dir(row):
    """Return the unit drive direction (2,) of the row lane (arrow p0 -> p1)."""
    d = row.drive[1] - row.drive[0]
    return d / np.linalg.norm(d)


def load_perp(name, spec, lines, ends):
    """Return a PerpRow from its map entry spec; lines = scene lines by name, ends =
    lot_map.ends.
    """
    drive = ends(lines[spec['drive']])
    u = (drive[1] - drive[0]) / np.linalg.norm(drive[1] - drive[0])
    divs = [ends(ln) for n, ln in lines.items() if n.startswith(spec['dividers'])]
    divs.sort(key=lambda d: float(u @ d.mean(0)))  # 진행 방향 순서
    if len(divs) != len(spec['slots']) + 1:  # 칸 n 개 = 나눔 선 n + 1 개
        raise ValueError(
            f'row {name}: {len(divs)} dividers for {len(spec["slots"])} slots'
        )
    return PerpRow(name, divs, [str(s) for s in spec['slots']], drive)


def perp_slot(row, name):
    """Return (x, y, yaw, depth, width) of slot name: center, direction entrance ->
    inside, divider length and spacing (line centers).
    """
    k = row.slots.index(name)
    a, b = row.divs[k], row.divs[k + 1]
    near = [d[np.argmin([abs(drive_dist(row, q)) for q in d])] for d in (a, b)]
    far = [d[np.argmax([abs(drive_dist(row, q)) for q in d])] for d in (a, b)]
    mouth, back = (near[0] + near[1]) / 2, (far[0] + far[1]) / 2  # 입구, 안쪽 가운데
    c = (mouth + back) / 2
    v = back - mouth
    width = float(abs(drive_dir(row) @ (a.mean(0) - b.mean(0))))
    return (
        float(c[0]),
        float(c[1]),
        math.atan2(v[1], v[0]),
        float(np.linalg.norm(v)),
        width,
    )


def drive_dist(row, q):
    """Return the distance (m) of point q from the drive line (across the lane)."""
    u = drive_dir(row)
    d = np.asarray(q, float) - row.drive[0]
    return float(u[0] * d[1] - u[1] * d[0])


def perp_start(row, name):
    """Return the 3a start pose (x, y, yaw): on the drive line, abreast of the slot
    center, heading the drive direction.
    """
    x, y = perp_slot(row, name)[:2]
    u = drive_dir(row)
    p = row.drive[0] + u * float(u @ (np.array([x, y]) - row.drive[0]))
    return float(p[0]), float(p[1]), math.atan2(u[1], u[0])


def perp_side(row, name):
    """Return the slot side seen from the drive lane: +1 right, -1 left."""
    x, y = perp_slot(row, name)[:2]
    return 1 if drive_dist(row, (x, y)) < 0 else -1  # 진행 오른쪽 = 음수


def row_of(perp, slot):
    """Return the name of the perpendicular row (in perp dict) that has the slot."""
    rows = [n for n, r in perp.items() if slot in r.slots and slot != '-']
    if len(rows) != 1:
        raise ValueError(f'slot {slot!r} is not in one perpendicular row: {rows}')
    return rows[0]
