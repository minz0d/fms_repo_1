"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_look.py

라이다로 칸 보기: 출발 전 서서 (RowLook), 달리면서 (LaneLook, 직각·평행 줄 모두)

역할: 출발 전에 서서 보는 RowLook 은 로봇이 움직이면 본 것을 버린다. 입구 밖에서 출발하면 직각 칸이
      라이다 거리 (1.2 m) 밖이라, 차로를 달리는 동안에도 같은 격자 (odom 좌표) 에 스캔을 계속 쌓아 칸마다
      free / taken / unseen 을 낸다 (판정 규칙은 서서 볼 때와 같음). 평행 줄 칸도 같은 규칙: 입구 = 차선 쪽
      선, 안쪽 = 연석 쪽. ROS 미사용.
- 판정 규칙 (RowLook.state):
  빈 칸 = 칸 입구 쪽 절반을 라이다 빛이 min_hits 장 이상 지나갔고 칸 안 (fusion_params.inside_slot:
  옆·뒤는 occ_margin 안쪽, 입구 쪽은 여유 없음) 에 물체 격자가 없음. 못 본 칸 (거리 밖) 은 빈 칸으로 치지 않음.
  칸 네 모서리가 모두 라이다 거리 (max_range) 안인 스캔도 min_hits 장 있어야 함: 물체 격자는 거리 안 점만
  쌓아서, 입구만 거리 안이고 칸 안 차가 거리 밖이면 차가 있어도 빈 칸으로 보였음 (12-14 center full: N2).
  칸 안에 min_hits 장 미만 맞은 격자 (약한 반사) 가 있으면 모름: 실물 C1 은 스침 각 빛이 잘 안 돌아와 먼 차
  앞면이 1~2 장만 맞음 (12-15 P3_r: 차로에서 13 deg 로 본 N2)
- 쓰는 곳: lot_center (차로 가운데 주행 중 줄 고르기), lot_guard (스캔 넣기), lot_rows (출발 전 줄 고르기)
- 한계: 출발 자리 믿음 오차 (±20 mm, ±3 deg) 로 1 m 앞 칸은 깊이 쪽 약 75 mm 까지 어긋나 보임 (-> 칸 넓이로
  판정), odom 밀림만큼 칸 자리가 어긋나 보임 (입구 화살표로 고친 뒤에는 작음), 라이다 높이보다 낮은 물체는 안 보임
실행: 라이브러리 (lot_center, lot_guard, test_lot_center, test_lot_rows)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

from pinky_wall_parking_maneuver.fusion_params import (
    FusionParams,
    inside_slot,
)  # occ_margin, 칸 안 규칙

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_map import (
    normal_to_curb,  # 차선 -> 연석 쪽
    slot_center,  # 평행 칸 중심
    slot_size,  # 평행 칸 길이·폭
    travel,  # 진행 방향
)
from pinky_wall_parking_maneuver.lot_perp import perp_slot  # 직각 칸 중심·크기
from pinky_wall_parking_maneuver.occupancy import LidarView  # 물체 격자 누적
from pinky_wall_parking_maneuver.pose_math import relative  # 상대 자세
from pinky_wall_parking_maneuver.ray_seen import RaySeen  # 빛이 지나간 곳


def slot_boxes(lot, name, yaw):
    """Return [(slot, (x, y, yaw, depth, width))] of row name in map coordinates: yaw
    = entrance -> inside, depth = entrance to back, width = along the row. yaw =
    heading of the drive (parallel rows: which way the lane is driven).
    """
    if name in lot.perp:
        row = lot.perp[name]
        return [(s, perp_slot(row, s)) for s in row.slots if s != '-']
    row = lot.rows[name]
    u = travel(row, yaw)
    n = normal_to_curb(row, u)
    length, depth = slot_size(row, u)
    inward = float(np.arctan2(n[1], n[0]))
    return [
        (s, (*slot_center(row, yaw, s)[:2], inward, depth, length)) for s in row.slots
    ]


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
        self.at, self.scans, self.sensors = robot, 0, []  # 스캔마다 라이다 자리

    def update(self, pts, robot, sensor_xy, step):
        """Add one scan: pts (Nx2, odom) from the lidar at sensor_xy, robot = odom
        pose at the scan time, step = angle between two rays (rad).
        """
        if self.at is None or not self.still(robot):
            self.reset(robot)  # 옮겨 놓음 -> 앞 스캔은 다른 자리
        self.view.update(pts, sensor_xy)
        self.rays.update(pts, sensor_xy)
        self.sensor, self.step = np.asarray(sensor_xy, float), abs(step)
        self.sensors.append(self.sensor)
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

    def in_range(self, c, depth, width):
        """Return True if all four corners of the slot at c (odom pose, x = entrance
        -> inside) were within the lidar range in min_hits scans: only then an object
        anywhere in it would be in the object grid (LidarView keeps in-range points).
        """
        if len(self.sensors) < self.view.min_hits:
            return False
        u, n = (
            np.array((np.cos(c[2]), np.sin(c[2]))),
            np.array((-np.sin(c[2]), np.cos(c[2]))),
        )
        corners = np.array(
            [
                c[:2] + u * a + n * b
                for a in (-depth / 2, depth / 2)
                for b in (-width / 2, width / 2)
            ]
        )
        s = np.asarray(self.sensors)
        far = np.linalg.norm(s[:, None, :] - corners[None], axis=2).max(axis=1)
        return int(np.sum(far <= self.view.max_range)) >= self.view.min_hits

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
        occ, out = self.cells(), []
        for name in (s for s in row.slots if s != '-'):
            x, y, yaw, depth, width = perp_slot(row, name)
            if self.state(occ, to_odom((x, y, yaw)), depth, width) == 'free':
                out.append(name)
        return out

    def cells(self):
        """Return (object cells, weak cells): centers of cells hit in at least
        min_hits scans, and in fewer (one or two grazing returns).
        """
        count = self.view.count
        keys = (
            np.array(list(count), dtype=float).reshape(-1, 2) + 0.5
        ) * self.view.cell
        strong = np.array(list(count.values())) >= self.view.min_hits
        return keys[strong], keys[~strong]

    def state(self, cells, c, depth, width):
        """Return 'free', 'taken' (objects inside) or 'unseen' (rays did not reach it,
        or weak returns inside) for the slot at c (odom pose, x = entrance -> inside),
        depth x width (m); cells = self.cells().
        """
        u, n = (np.cos(c[2]), np.sin(c[2])), (-np.sin(c[2]), np.cos(c[2]))

        def inside(pts):
            d = pts - np.array(c[:2])
            return np.any(
                inside_slot(
                    d @ n + width / 2, d @ u + depth / 2, (0, width), depth, self.margin
                )
            )

        if inside(cells[0]):
            return 'taken'
        if inside(cells[1]) or not self.in_range(
            c, depth, width
        ):  # 약한 반사 / 거리 밖
            return 'unseen'
        half = width / 2 - self.margin  # 옆은 안쪽 폭 (이웃 물체 가장자리 봐줌)
        return 'free' if self.looked(c, depth, half) else 'unseen'


class LaneLook(RowLook):
    """Lidar look at the slots kept while the robot drives (scans stay in odom)."""

    def still(self, robot):
        """Never start again: a moving robot keeps adding to the same odom grid."""
        return True

    def states(self, lot, name, to_odom, yaw):
        """Return {slot: 'free' | 'taken' | 'unseen'} of row name; to_odom = map pose
        -> odom pose (the map pose believed now), yaw = drive heading (map).
        """
        if self.at is None:
            return {s: 'unseen' for s, _ in slot_boxes(lot, name, yaw)}
        occ = self.cells()
        return {
            s: self.state(occ, to_odom(b[:3]), b[3], b[4])
            for s, b in slot_boxes(lot, name, yaw)
        }
