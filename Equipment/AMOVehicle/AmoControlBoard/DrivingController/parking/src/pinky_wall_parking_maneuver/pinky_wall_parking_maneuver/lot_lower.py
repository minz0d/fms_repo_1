"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_lower.py

U 턴 마지막 구간에서 U 턴 뒤 차로 (출구 차로) 를 어떻게 달릴지 라이다로 고르기

역할: LotDrive (lot_drive.py) 가 상속하는 부분, 차로 가운데 주행 (use_center) 을 켰을 때만. ROS 미사용.
      U 턴 마지막 구간을 계획하는 순간 (세로로 내려오는 중) 라이다 보기 (lot_look.LaneLook) 로 그 차로 줄
      (rows 의 U 턴 뒤 줄, 예 P, M) 을 본다. 회전 반경 때문에 가운데 선 (출구 화살표 선) 에 올라선 뒤 옆으로
      옮기면 첫 칸 몇 개 (v28: P1 P2 M1 M2, 칸 이름이 아니라 경로 계산으로 정함) 는 못 닿고, 그 줄 탐색 선에
      바로 올라서야만 닿는다 (12-15 계산: 가운데 x 0.495, P 선 0.78 / M 선 0.86 부터, 칸 앞 선 0.60 / 0.75).
      1. 그런 "바로 올라서야만 닿는 칸" 중 빈 칸 (free) 이 있으면 가장 앞 칸 (같으면 rows 순서) 의 줄 탐색 선으로
         바로 올라섬 (지금의 U 턴 -> 탐색 선, 카메라 탐색이 칸 확정)
      2. 빈 칸은 없고 모르는 칸 (unseen) 이 있으면 같은 규칙으로 그 줄로 바로 (카메라가 판단)
      3. 모두 찬 칸이면 가운데 선에 올라서서 출구 화살표 머리까지 가운데 주행 (lot_center, TO_EXIT). 그 칸들은
         지나감. 돌아서 선에 올라서기 전에는 줄을 고르지 않음 (도는 중 주차 없음)
      한계: 한 줄로 붙으면 그 줄 끝까지 (다른 줄 뒤쪽 빈 칸은 못 봄, 입구 차로와 같음)
실행: 라이브러리 (lot_uturn, test_lot_lower)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_look import slot_boxes  # 칸 자리
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도
    exit_goal,  # 출구 화살표 머리
    forward,  # 전진만 경로
    heading,  # 화살표 방향
    join_line,  # 화살표 선 올라타기
)
from pinky_wall_parking_maneuver.lot_rows import onto_search  # U 턴 -> 탐색 선


class LotLower:
    """Exit lane choice at the last U-turn leg (mixin of LotDrive)."""

    def lower_leg(self, odom, names, line, toward):
        """Plan the last U-turn leg (arrow line, next arrow tail) with the exit lane
        rows names (see the file header). Return False to keep the old way (no look).
        """
        if self.eye is None or self.lot.out is None:
            return False
        maps = (self.to_odom, self.to_map)
        keep = [r.lane for r in self.lot.rows.values()]  # 칸 줄 경계 (lot_uturn)
        pose = self.to_map(odom)
        center = join_line(odom, pose, maps, line, toward, self.cp, keep)
        joins = {  # 줄마다 탐색 선에 바로 올라서기
            n: join_line(
                odom,
                pose,
                maps,
                onto_search(self.lot, n, self.offset, line),
                toward,
                self.cp,
                keep,
            )
            for n in names
        }
        self.yaw, self.passed = heading(self.lot.out)[1], set()
        looks = {n: self.eye(n, self.yaw) for n in names}
        early = self.early(names, looks, center[1], joins)
        if early:
            unseen, _, _, name, slot = min(early)  # 빈 칸 먼저, 그다음 가까운 칸
            rule = 'unseen slot: camera decides' if unseen else f'free slot {slot}'
            self.set_row(name)
            rec = self.lower_rec(names, looks, name, f'{rule}, only from the U-turn')
            self.record('row_pick', decision=rec)  # lot_center.center_pick 과 같은 기록
            return self.start_search(odom, joins[name]) or True
        if center[0] is None:
            return False
        end = exit_goal(self.lot.out)
        slow = at_speed(self.cp, self.cruise)
        rest = forward(self.to_odom(center[1]), self.to_odom(end), slow)
        gears = center[0] + rest if rest else None
        self.lane_go(names, self.yaw, ('TO_EXIT', gears, end), True, center[1])
        return True

    def early(self, names, looks, center, joins):
        """Return [(unseen, ahead, rows order, row, slot)] of the open slots that only
        a straight join onto their row search line reaches (the lane center join at
        map pose center does not); slots neither reaches are passed.
        """
        u = np.array([np.cos(self.yaw), np.sin(self.yaw)])
        at = None if center is None else self.to_odom(center)
        out = []
        for i, name in enumerate(names):
            goal = joins[name][1]
            for slot, box in slot_boxes(self.lot, name, self.yaw):
                state = looks[name][slot]
                if state == 'taken' or (at is not None and self.reach(name, slot, at)):
                    continue
                near = float(u @ np.array(box[:2])) - box[4] / 2  # 칸 앞 선
                ahead = None if goal is None else near - float(u @ np.array(goal[:2]))
                if ahead is not None and ahead > 0:
                    out.append((state != 'free', ahead, i, name, slot))
                    continue
                self.passed.add((name, slot))
                if state == 'free':
                    self.record('slot_passed', row=name, slot=slot)
        return out

    def lower_rec(self, names, looks, choice, rule):
        """Return the row decision record of the exit lane (as lot_center)."""
        return {
            'name': 'row',
            'options': list(names),
            'choice': choice,
            'rule': f'lower: {rule}',
            'look': looks,
            'passed': sorted(f'{n}:{s}' for n, s in self.passed),
        }
