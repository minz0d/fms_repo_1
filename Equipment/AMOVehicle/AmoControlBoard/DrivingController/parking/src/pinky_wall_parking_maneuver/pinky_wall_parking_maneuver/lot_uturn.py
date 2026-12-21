"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_uturn.py

주차장 주행 순서 가운데 줄 끝 -> U 턴 화살표 따라가기

역할: LotDrive (lot_drive.py) 가 상속하는 부분. 줄에 빈 칸이 없을 때 출구 차로면 끝 (EXITED), 아니면 지도의
      U 턴 화살표 선을 차례로 올라탄다 (UTURN). U 턴 뒤에 볼 줄이 있으면 마지막 화살표 대신 그 줄의 탐색 선에
      올라서며 탐색을 시작. 차로 가운데 주행 (use_center) 이면 마지막 구간을 라이다로 고름 (lot_lower).
      화살표 고치기 (use_arrows) 를 켜면 줄 끝에서 첫 꺾음 화살표를 보며 더 감 (lot_arrow_turn).
      (lot_drive.py 에서 나눔, 파일 200 줄 규칙) ROS 미사용.
실행: 라이브러리 (lot_drive)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_route import (
    join_line,  # 화살표 선 올라타기
    legs,  # U 턴 화살표 순서
)
from pinky_wall_parking_maneuver.lot_rows import onto_search  # U 턴 -> 탐색 선


class LotUturn:
    """Row end and U-turn legs (mixin of LotDrive, uses its attributes)."""

    def after_row(self, reason, odom):
        """Row full: on the exit lane = EXITED (search drove to the exit arrow head),
        else follow the U-turn arrows (PAR_FULL / PERP_FULL if no way out).
        """
        if self.line is not None and self.line[2]:
            return self.go('EXITED', 'exited', reason=f'row full ({reason})')
        self.route, _ = legs(self.lot)
        way = bool(self.route) and odom is not None
        if way:
            self.anchor(odom)  # 방금 따라간 선으로 지도 자세 다시 맞춤
        self.go(
            'PERP_FULL' if self.search else 'PAR_FULL',
            'row_full',
            reason=reason,
            decision={
                'name': 'after_row',
                'options': ['uturn', 'stop'],
                'choice': 'uturn' if way else 'stop',
                'rule': 'row full -> map exit route' if way else 'no exit route',
            },
        )
        if way and not self.turn_approach(odom):  # 첫 꺾음 화살표를 보며 더 감
            self.next_leg(odom)

    def next_leg(self, odom):
        """Drive onto the next U-turn arrow line. The last one, with a row to search
        after the U-turn: onto that row's search line, searching from now (lot_seen).
        """
        line, toward = self.route.pop(0)
        names = [] if self.route or not self.plan else self.plan.pop(0)  # U 턴 뒤 줄
        if names and self.lower_leg(odom, names, line, toward):  # 라이다로 고름
            return None
        if names:
            line = onto_search(self.lot, names[-1], self.offset, line)
        maps = (self.to_odom, self.to_map)
        lanes = [r.lane for r in self.lot.rows.values()]  # 칸 줄 경계 (차체 안 넘음)
        gears, goal = join_line(
            odom, self.to_map(odom), maps, line, toward, self.cp, lanes
        )
        if names:
            rec = self.choose(names, None)
            return self.start_search(odom, (gears, goal), decision=rec)
        self.drive('UTURN', 'uturn_leg', gears, goal or self.pose, left=len(self.route))
