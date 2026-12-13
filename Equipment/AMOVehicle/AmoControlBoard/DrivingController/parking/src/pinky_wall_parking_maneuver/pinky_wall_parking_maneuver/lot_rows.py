"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_rows.py

주차장 줄 선택 룰 (어느 줄을 볼지) 계산

역할: 실행 인자 rows (예 N,PAR,P = 볼 줄과 순서) 를 주행 길 순서의 차로 묶음으로 나누고 (plan_rows),
      출발 자리에서 라이다로 직각 칸이 비었는지 미리 본다 (RowLook). LotDrive 가 차로마다 줄을 고름:
      그 차로의 줄을 적힌 순서로 보되, 마지막 줄이 아니면 출발 때 라이다가 빈 칸을 본 줄만 고르고
      (가까운 줄 먼저), 마지막 줄은 그대로 고름 (그 줄 탐색이 판단). ROS 미사용.
- 차로: 0 = 입구 차로 (평행 줄, 탐색 길이 지도 출발에서 시작하는 직각 줄), 1 = U 턴 뒤 차로
- 한 방향 길이라 되돌아가지 못함 -> 순서가 길과 안 맞으면 시작 때 오류 (조용히 건너뛰지 않음)
- 빈 칸 = 칸 입구 쪽 절반을 라이다 빛이 min_hits 장 이상 지나갔고 칸 안 (fusion_params.inside_slot:
  옆·뒤는 occ_margin 안쪽, 입구 쪽은 여유 없음) 에 물체 격자가 없음. 못 본 칸 (거리 밖) 은 빈 칸으로 치지 않음
- 한계: 출발 자리 믿음 오차 (놓은 자리 ±20 mm, ±3 deg) 로 1 m 앞 칸은 깊이 쪽 약 75 mm 까지 어긋나
  보임 -> 한 점이 아니라 칸 넓이로 판정
실행: 라이브러리 (lot_base, lot_guard, test_lot_rows)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import (
    FusionParams,
    inside_slot,
)  # occ_margin, 칸 안 규칙
from pinky_wall_parking_maneuver.lot_perp import (
    perp_slot,  # 직각 칸 중심·크기
    search_line,  # 직각 탐색 길
)
from pinky_wall_parking_maneuver.occupancy import LidarView  # 물체 격자 누적
from pinky_wall_parking_maneuver.pose_math import relative  # 상대 자세
from pinky_wall_parking_maneuver.ray_seen import RaySeen  # 빛이 지나간 곳


def lane_of(lot, name):
    """Return the lane index of row name: 0 = entry lane, 1 = after the U-turn."""
    if name in lot.rows:  # 평행 줄 = 입구에서 차선 바꿈으로 감
        return 0
    if name not in lot.perp:
        known = sorted(lot.rows) + sorted(lot.perp)
        raise ValueError(f'rows: unknown row {name!r} (map rows: {known})')
    start = search_line(lot, lot.perp[name], 0.0)[0]
    return 0 if np.allclose(start[:2], lot.start[:2]) else 1


def plan_rows(lot, names):
    """Return [entry lane rows, U-turn lane rows] of names in the given order, or raise
    ValueError when the order cannot be driven (one-way route, no going back).
    """
    names = [n for n in names if n]
    if len(set(names)) != len(names):
        raise ValueError(f'rows: a row is listed twice: {names}')
    lanes = [lane_of(lot, n) for n in names]
    if lanes != sorted(lanes):
        raise ValueError(f'rows: entry lane rows must come first: {names}')
    plan = [[n for n, k in zip(names, lanes, strict=True) if k == i] for i in (0, 1)]
    for i, group in enumerate(plan):
        for n in group[:-1]:  # 마지막이 아닌 줄 = 출발 때 라이다로 미리 봐야 함
            if i or n not in lot.perp:
                raise ValueError(
                    f'rows: {n} before {group[-1]} on one lane needs the start look '
                    '(only perpendicular rows on the entry lane)'
                )
    return plan


def pick_row(names, look):
    """Return the decision record of one lane (names in the listed order): choice =
    the first row whose slots the start look saw free (look: row name -> free slot
    names, None = no look), else the last row (its own search decides).
    """
    seen = {n: list(look(n)) if look else [] for n in names[:-1]}
    return {
        'name': 'row',
        'options': list(names),
        'choice': next((n for n in names[:-1] if seen[n]), names[-1]),
        'rule': 'first listed row with a free slot in the start look, else last',
        'look': seen,
    }


def onto_search(lot, name, offset, line):
    """Return the U-turn arrow line (2, 2) moved sideways onto the 3b search line of
    perpendicular row name: the last U-turn leg then ends on the search line, as far
    before the first slot as a start on that lane (a later side step would pass it).
    """
    end = search_line(lot, lot.perp[name], offset)[1]
    n = np.array([-np.sin(end[2]), np.cos(end[2])])  # 탐색 선 법선
    return line + n * float(n @ (np.array(end[:2]) - line[0]))


class RowLook:
    """Lidar look at the perpendicular slots while the robot stands at the start.
    op = ObsParams. Scans are kept in odom; a moved robot starts the look again.
    """

    def __init__(self, op):
        self.op, self.margin = op, FusionParams().occ_margin
        self.reset(None)

    def reset(self, robot):
        self.view = LidarView()
        self.rays = RaySeen(self.view.cell, self.view.max_range)  # 같은 격자·거리
        self.at, self.scans = robot, 0

    def update(self, pts, robot, sensor_xy, step):
        """Add one scan: pts (Nx2, odom) from the lidar at sensor_xy, robot = odom
        pose at the scan time, step = angle between two rays (rad).
        """
        if self.at is None or not self.still(robot):
            self.reset(robot)  # 옮겨 놓음 -> 앞 스캔은 다른 자리
        self.view.update(pts, sensor_xy)
        self.rays.update(pts, sensor_xy)
        self.sensor, self.step = np.asarray(sensor_xy, float), abs(step)
        self.scans += 1

    def looked(self, c, depth, half):
        """Return True if rays passed into the slot at c (odom pose, x = entrance ->
        inside) in min_hits scans: some cell of its entrance half (depth / 2 deep,
        half each way across). Seen at a low angle from the lane, everything past the
        parked objects of the nearer slots is in their shadow, and the believed slot
        is off by the start placement error, so one point at the center is too strict.
        """
        cell = self.view.cell
        u, n = (np.cos(c[2]), np.sin(c[2])), (-np.sin(c[2]), np.cos(c[2]))
        return any(
            self.rays.seen((c[0] + u[0] * a + n[0] * b, c[1] + u[1] * a + n[1] * b))
            >= self.view.min_hits
            for a in np.arange(-depth / 2, cell / 2, cell)
            for b in np.arange(-half, half + cell / 2, cell)
        )

    def still(self, robot):
        """Return True while the robot is within one grid cell of the look pose."""
        d = relative(self.at, robot)
        return float(np.hypot(d[0], d[1])) < self.view.cell and abs(d[2]) < np.arctan(
            self.view.cell / self.view.max_range
        )  # 방향 = 가장 먼 곳에서 격자 하나

    def free(self, row, to_odom, robot):
        """Return the slot names of perpendicular row (lot_perp.PerpRow) seen free
        from here; to_odom = map pose -> odom pose. [] if the robot moved or no scan.
        """
        if self.at is None or not self.still(robot):
            return []
        occ, out = self.view.occupied(), []
        for name in (s for s in row.slots if s != '-'):
            x, y, yaw, depth, width = perp_slot(row, name)
            c = to_odom((x, y, yaw))  # 칸 중심 (x = 입구 -> 안쪽)
            d = occ - np.array(c[:2])
            lx = d @ (np.cos(c[2]), np.sin(c[2]))
            ly = d @ (-np.sin(c[2]), np.cos(c[2]))
            half = width / 2 - self.margin  # 옆은 안쪽 폭 (이웃 물체 가장자리 봐줌)
            inside = inside_slot(
                ly + width / 2, lx + depth / 2, (0, width), depth, self.margin
            )
            if self.looked(c, depth, half) and not np.any(inside):
                out.append(name)
        return out
