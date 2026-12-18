"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_reach.py

차로 가운데 (또는 U 턴 끝) 에서 칸 줄의 탐색에 칸보다 먼저 닿는지 경로로 계산

역할: LotCenter (lot_center.py) 와 LotLower (lot_lower.py) 가 쓰는 계산 (lot_center.py 에서 나눔,
      파일 200 줄 규칙). 새 숫자 없음: 닿음 = 전진만 경로 (lot_route.forward, CarParams 회전 반경)
      가 있음. ROS 미사용.
      - 닿음 = 그 칸 앞 선 (나눔 선) 보다 lead_min (카메라 믿을 거리: 그 선이 믿는 시야 밖에서 들어오며
        보임) 앞의 탐색 선 자리까지 전진 경로 (직각 = 탐색 선 위, 평행 = 그 칸 앞 나눔 선 앞의 탐색 시작).
        12-15: 평행을 첫 나눔 선 앞으로만 하면 세 칸 모두 x 1.42 에서 정해져 먼 칸 C 는 라이다 거리 밖
      - join_search: 가운데에서 고른 직각 줄의 탐색 선에 올라서는 경로 (올라선 자세를 탐색 기준으로 남김).
        lot_seen.search_path 와 같은 고리지만 그 함수는 탐색 선 끝까지 이은 경로를 돌려줘 start_search 의
        join 인자로 못 씀 (lot_seen 은 메인 PC 브랜치 파일이라 고치지 않음)
실행: 라이브러리 (lot_center, lot_lower, test_lot_center, test_lot_lower)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_look import slot_boxes  # 칸 자리
from pinky_wall_parking_maneuver.lot_map import search_start, travel  # 평행 탐색
from pinky_wall_parking_maneuver.lot_perp import search_line  # 직각 탐색 길
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도
    forward,  # 전진만 경로
)


class LotReach:
    """Reach checks of the lane-center drives (mixin of LotDrive)."""

    lead_min = 0.0  # 평행 탐색 시작 최소 앞 거리 (m, lot_center.use_center)

    def reach(self, name, slot, odom):
        """Return how far ahead (m) slot of row name starts if its row search can be
        reached forward from odom before it, else None (self.yaw = lane heading).
        """
        box = dict(slot_boxes(self.lot, name, self.yaw))[slot]
        u = np.array([np.cos(self.yaw), np.sin(self.yaw)])
        pose = self.to_map(odom)
        ahead = float(u @ (np.array(box[:2]) - pose[:2])) - box[4] / 2  # 칸 앞 선
        lead = max(self.lead_min, self.cp.step)  # 탐색 시작 = 칸 앞 선보다 lead 앞
        if name in self.lot.perp:
            end = search_line(self.lot, self.lot.perp[name], self.offset)[1]
            q = np.array(end[:2]) + u * (
                ahead - lead - float(u @ (np.array(end[:2]) - pose[:2]))
            )
            goal = (float(q[0]), float(q[1]), end[2])
        else:  # 평행: 그 칸 앞 나눔 선 앞
            row, at = self.lot.rows[name], self.front_at(name, slot)
            goal = search_start(row, self.yaw, self.offset, lead, at)
        if ahead <= lead or not forward(odom, self.to_odom(goal), self.cp):
            return None
        return ahead

    def front_at(self, name, slot):
        """Return the station (m along parallel row name, lot_map.stations) of the
        divider in front of slot (heading self.yaw).
        """
        box, row = dict(slot_boxes(self.lot, name, self.yaw))[slot], self.lot.rows[name]
        u = travel(row, self.yaw)
        return float(u @ (np.array(box[:2]) - row.lane[0])) - box[4] / 2

    def join_search(self, odom):
        """Return (gears, map pose) onto the row search line at the nearest point
        reachable forward (the join pose = search frame, see the file header).
        """
        end = self.line[1]
        u = np.array([np.cos(end[2]), np.sin(end[2])])
        back = float(u @ (np.array(end[:2]) - self.to_map(odom)[:2]))
        slow = at_speed(self.cp, self.cruise)
        for k in np.arange(back, 0.0, -self.cp.step):
            p = np.array(end[:2]) - u * k
            goal = (float(p[0]), float(p[1]), end[2])
            if gears := forward(odom, self.to_odom(goal), slow):
                return gears, goal
        return None, end
