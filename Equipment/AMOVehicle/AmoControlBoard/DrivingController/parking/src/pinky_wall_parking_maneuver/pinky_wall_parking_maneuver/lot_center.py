"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_center.py

차로 가운데를 달리며 라이다로 양쪽 칸을 보고, 빈 칸이 보이면 그 줄로 옮겨 붙기

역할: LotDrive (lot_drive.py) 가 상속하는 부분 (use_center 로 켬, 줄 선택 룰 rows 와 함께). ROS 미사용.
      켜면 차로의 줄 (입구 차로 예 N, PAR / U 턴 뒤 차로 예 P, M) 을 미리 고르지 않고, 차로 가운데를 탐색
      속도로 달리며 라이다 (lot_look.LaneLook, 노드가 넣음) 가 본 칸으로 고른다:
      0. 입구 차로 = 입구 화살표 선, 끝 = 첫 U 턴 화살표에 전진으로 올라탈 수 있는 마지막 자리 (lane_end).
         U 턴 뒤 차로 = 출구 화살표 선, 끝 = 출구 화살표 머리 (lot_lower 가 시작, 돌아 올라선 뒤부터 판단)
      1. 차지 않은 칸마다 "지금 전진으로 그 줄 탐색에 칸보다 먼저 닿는가" 를 경로로 계산 (lot_reach)
      2. 판단은 그 칸에 닿을 마지막 자리 (지난 보기 사이 움직인 거리의 두 배 더 가면 못 닿음) 에서: 가까울수록 물체에 맞는
         빛이 많음 (12-15 실물: 1.05 m 의 핑키에 1 장 -> 빈 칸으로 잘못 봄). 그때 빈 칸 (free) 이면 (여럿이면
         빈 칸, 가장 먼저 닿는 칸, 직각, rows 순서) 그 줄로 옮겨 붙음 = 카메라 탐색·주차 (직각 = 탐색 선에
         올라서는 경로 + 탐색 선 끝까지, 평행 = 그 칸 앞 탐색 선으로 차선 바꿈 ENTER) -> 그 줄로 차로 끝까지
      3. 못 닿는 빈 칸 = "지나감" 기록 (slot_passed, 한 번). 지나친 칸은 다시 보지 않음 (후진 없음)
      4. 모르는 칸 (unseen, 가려 판단 못 함) 도 마지막 자리에서 그 줄로 옮겨 카메라 탐색이 판단 (빈 칸이
         먼저). 예전에는 마지막 줄을 출발 직후 카메라로 넘겼는데,
         그러면 평행 선 위에서 줄 끝을 맞아 첫 꺾음 화살표 머리가 카메라 밖 (12-15 실물) -> 다 찬 차로는
         가운데로 끝까지 가서 화살표를 봄 (사용자 12-15)
      5. 차로 끝까지 고르지 못함 = 이 차로에 빈 칸 없음 -> 입구 차로는 U 턴 (after_row), 출구 차로는 EXITED
      판단은 로봇이 라이다 격자 하나 (lot_look) 만큼 움직일 때마다. 상태 이름은 지도 길 그대로 (입구 차로
      ENTER, 출구 차로 TO_EXIT).
실행: 라이브러리 (lot_drive, lot_lower, test_lot_center, test_lot_lower)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_reach import LotReach  # 닿는지 계산
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도
    forward,  # 전진만 경로
    heading,  # 화살표 방향
    join_line,  # U 턴 화살표 올라타기
    legs,  # U 턴 화살표 순서
)


class LotCenter(LotReach):
    """Lane-center drive that picks the row from the lidar look (mixin of LotDrive)."""

    eye = None  # (줄 이름, 진행 yaw) -> {칸: free / taken / unseen}, None = 끔
    lane = None  # 가운데 주행 중인 차로의 줄 이름들 (None = 가운데 주행 아님)
    lane_out, lane_after = False, None  # 출구 차로인지, 판단 시작 자세 (lane_go)

    def use_center(self, eye, cell, lead_min=0.0):
        """Drive the lane centers and pick the row from eye (see the header);
        cell = how far the robot moves between two looks (m, the lidar grid), lead_min =
        how far before the picked parallel slot its search starts (m, lot_reach).
        """
        self.eye, self.cell, self.lead_min = eye, float(cell), float(lead_min)

    def center_start(self, odom, names):
        """Start along the entry lane center to the first U-turn arrow tail. Return
        False if the map has no such lane (no entry or U-turn arrow).
        """
        if self.lot.entry is None or not self.lot.uturn:
            return False
        yaw = heading(self.lot.entry)[1]
        end = self.lane_end(yaw)
        gears = end and forward(odom, self.to_odom(end), at_speed(self.cp, self.cruise))
        if not gears:
            return False
        self.passed = set()
        self.lane_go(names, yaw, ('ENTER', gears, end), False, None)
        return True

    def lane_go(self, names, yaw, way, out, after):
        """Drive way = (state, gears, end map pose) along a lane center looking at the
        rows names (heading yaw); out = the exit lane (its end = EXITED); after = map
        pose the robot must pass before it picks (None = now).
        """
        self.lane, self.yaw, self.at = list(names), yaw, None
        self.lane_out, self.lane_after = out, after
        self.record('start', rule='center: pick the row from the lidar look')
        state, gears, end = way
        self.drive(state, 'center', gears, end, at_speed(self.cp, self.cruise))

    def lane_end(self, yaw):
        """Return the last map pose on the lane center (entry arrow line) from which
        the first U-turn arrow can be joined forward (lot_uturn.next_leg), or None.
        """
        return self.last_join(np.asarray(self.lot.entry[1], float), yaw)

    def last_join(self, p, yaw, i=0):
        """Return the farthest map pose on the line through p (2,) heading yaw from
        which U-turn arrow i (0 = the first) can be joined forward, or None (lane_end,
        the row-end approach of lot_arrow_turn, the fallback limit of lot_free).
        """
        route = legs(self.lot)[0]
        if len(route) <= i:
            return None
        line, toward = route[i]
        u, p = np.array([np.cos(yaw), np.sin(yaw)]), np.asarray(p, float)
        tail = p + u * float(u @ (np.asarray(line[0], float) - p))  # 이 선 위 꼬리 옆
        lanes = [r.lane for r in self.lot.rows.values()]  # 칸 줄 경계 (lot_uturn)
        for k in np.arange(self.cp.turn_radius, float(u @ (tail - p)), self.cp.step):
            q = tail - u * k  # 꼬리 옆에서 뒤로
            end = (float(q[0]), float(q[1]), yaw)
            o = self.to_odom(end)
            if join_line(
                o, end, (self.to_odom, self.to_map), line, toward, self.cp, lanes
            )[0]:
                return end
        return None

    def center_step(self, odom):
        """Look and maybe move onto a row; at the lane end without one, U-turn (or
        EXITED on the exit lane).
        Return True when the lane center drive ended this tick.
        """
        if self.follow.done:  # 차로 끝: 고른 줄 없음
            self.lane, why = None, 'center: no reachable free slot on the lane'
            if self.lane_out:
                self.go('EXITED', 'exited', reason=f'row full ({why})')
            else:
                self.after_row(why, odom)
            return True
        if not self.passed_pose(odom, self.lane_after) or (
            self.at is not None
            and np.hypot(*np.subtract(odom[:2], self.at)) < self.cell
        ):
            return False
        moved = self.cell if self.at is None else float(np.hypot(*(odom[:2] - self.at)))
        self.at, nxt = np.asarray(odom[:2], float), self.one_more(odom, 2 * moved)
        looks = {n: self.eye(n, self.yaw) for n in self.lane}
        last = []
        for name, states in looks.items():
            for slot, state in states.items():
                if (name, slot) in self.passed or state == 'taken':
                    continue
                ahead = self.reach(name, slot, odom)
                if ahead is None:
                    self.passed.add((name, slot))
                    if state == 'free':
                        self.record('slot_passed', row=name, slot=slot)
                elif self.reach(name, slot, nxt) is None:  # 마지막 자리
                    order = (name not in self.lot.perp, self.lane.index(name))
                    last.append((state != 'free', ahead, order, name, slot))
        if not last:
            return False
        unseen, _, _, name, slot = min(last)
        why = 'unseen, camera decides' if unseen else 'free'
        rule = f'slot {slot} {why} at its last reach point'
        return self.center_pick(odom, (name, slot), looks, rule)

    def one_more(self, odom, k):
        """Return odom moved k (m) straight ahead. The last reach point = not
        reachable two look moves on: a look comes every move of at least one cell, so
        checking one move on can step over it (12-15 main PC: moved 10.5 mm, cell 10).
        """
        x, y, a = odom
        return (x + k * np.cos(a), y + k * np.sin(a), a)

    def center_pick(self, odom, pick, looks, rule):
        """Leave the lane center onto the row of pick = (row, slot): its search
        before that slot (record the decision and the look).
        """
        (name, slot), self.lane = pick, None
        self.set_row(name)
        self.record(
            'row_pick',
            decision={
                'name': 'row',
                'options': list(looks),
                'choice': name,
                'rule': f'center: {rule}',
                'look': looks,
                'passed': sorted(f'{n}:{s}' for n, s in self.passed),
            },
        )
        if self.search:  # 직각: 탐색 선에 올라서서 끝까지 (lot_seen)
            return self.start_search(odom, self.join_search(odom)) or True
        self.lane_enter(odom, self.front_at(name, slot))
        return True

    def passed_pose(self, odom, pose):
        """Return True once the robot is past the map pose (None: always)."""
        if pose is None:
            return True
        p = self.to_odom(pose)
        return bool((np.array(odom[:2]) - p[:2]) @ (np.cos(p[2]), np.sin(p[2])) >= 0)
