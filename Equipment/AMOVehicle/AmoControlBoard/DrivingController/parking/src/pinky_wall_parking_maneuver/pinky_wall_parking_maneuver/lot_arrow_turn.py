"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_arrow_turn.py

U 턴·출구 화살표를 보고 지도 자세를 고친 뒤 남은 길을 다시 내기

역할: LotDrive 가 상속하는 부분 (use_arrows 로 켬, 입구 화살표 고치기와 같은 스위치). ROS 미사용.
      입구에서만 고치면 U 턴까지 약 1.5 m 동안 odom 오차가 다시 쌓임. 꺾음·출구 화살표는 머리 끝이 있는
      지도 표지라서, 지나는 길에서 본 화살표로 자세를 고치고 그 자세에서 남은 길을 다시 내면 길이 바닥에 맞음
      (사용자 12-15: 주행은 바닥 화살표·주차선을 보고, 못 보면 지도 길).
방법: (lot_arrow 의 짝짓기·확정·고치기 규칙 그대로: match, settled (탐색 칸 확정과 같은 k 장, tol), refit)
      1. 고치는 화살표 = 길 순서대로 첫 꺾음 (uturn_0), 둘째 꺾음 (uturn_1), 출구 (exit) (turn_next). 앞
         화살표를 고치거나 지나야 다음 화살표의 장을 모음.
      2. 줄 탐색 중 (PERP_SEARCH, PAR_SEARCH) 에는 모으기만 하고 고치지 않음 (탐색 중 자세가 바뀌면 탐색 끝·선
         따라가기가 흔들림). 둘째·출구는 그 구간이면 기록만 (arrow_fix arrow=None).
      3. uturn_0: 차로 가운데 주행 (ENTER) 중 확정 = 고치고 남은 차로를 고친 자세 기준의 차로 끝 (첫 U 턴에
         전진으로 올라탈 수 있는 마지막 자리, lot_center.last_join) 까지 다시 냄. 줄 끝 (after_row) 에서 아직
         못 고쳤으면 곧게 그 마지막 자리까지 탐색 속도로 가며 봄 (turn_approach).
      4. uturn_1: 기둥 쪽 세로로 내려가는 마지막 U 턴 구간의 곧은 부분 (12-15 계산 y 0.72~0.62) 에서 보임.
         확정 = 고치고 지금 자리에서 그 화살표 선에 다시 올라타는 길을 냄 (세로 y 0.76~0.56 어디서든 됨, 계산).
         출구 차로 가운데 주행 (TO_EXIT, lot_lower) 이면 그 길 + 출구 머리까지, 판단 시작 자세도 새로.
      5. exit: 출구 차로 (TO_EXIT) 확정 = 고치고 출구 머리까지 다시 냄.
      그 구간 길이 끝나면 (못 고친 채 지남) 기록 arrow_fix arrow=None (입구와 같음) = 지도 길로 감.
실행: 라이브러리 (lot_drive, test_lot_arrow_turn, test_lot_arrow_legs)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import PathFollower  # 경로 추종
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도
    exit_goal,  # 출구 화살표 머리
    forward,  # 전진만 경로
    join_line,  # 화살표 선 올라타기
)

TURNS = (
    'uturn_0',
    'uturn_1',
    'exit',
)  # 고치는 화살표 (lot_arrow.known_arrows), 길 순서
SEARCHING = ('PERP_SEARCH', 'PAR_SEARCH')  # 모으기만 하는 상태
FIXES = {'uturn_0': ('ENTER',), 'uturn_1': ('UTURN', 'TO_EXIT'), 'exit': ('TO_EXIT',)}


class LotArrowTurn:
    """U-turn and exit arrow fixes (mixin of LotDrive, uses its attributes and
    LotArrow).
    """

    done_turns = ()  # 고쳤거나 못 고친 채 지난 화살표
    approach = False  # 줄 끝 뒤 첫 화살표 쪽으로 곧게 가는 중
    replan = None  # 고친 화살표: 다음 주기에 남은 길 다시 냄

    def turn_next(self):
        """Return the arrow name to fix next, or None (file header 1)."""
        if self.fix is None or not self.lot.uturn:
            return None
        names = {f'uturn_{i}' for i in range(min(len(self.lot.uturn), 2))}
        names |= {'exit'} if self.lot.out is not None else set()
        return next((n for n in TURNS if n in names - set(self.done_turns)), None)

    def turn_on(self, name, err):
        """Arrow name seen err off the map: collect it; fix once settled when the
        drive allows it (file header 2-5). Return True if fixed.
        """
        if name != self.turn_next():
            return False
        self.turn_hits = getattr(self, 'turn_hits', []) + [err]
        return self.state not in SEARCHING and self.turn_fix(name)

    def turn_fix(self, name):
        """Fix the map anchor on arrow name if its hits settled."""
        mean = self.settle_fix(name, getattr(self, 'turn_hits', []))
        if mean is None:
            return False
        self.done_turns, self.turn_hits = (*self.done_turns, name), []
        self.replan = name if self.state in FIXES[name] else None
        return True

    def turn_pass(self, name, why='not confirmed'):
        """Record that arrow name is passed without a fix (the map way goes on)."""
        if name in self.done_turns:
            return
        self.done_turns, self.turn_hits = (*self.done_turns, name), []
        self.record('arrow_fix', arrow=None, rule=f'{name} arrow {why}')

    def turn_approach(self, odom):
        """Row end: drive straight on to the last pose the first U-turn can be joined
        from, watching its arrow (file header 3). Return False if not used.
        """
        if self.turn_next() != 'uturn_0':
            return False
        if self.turn_fix('uturn_0'):  # 탐색 중 모은 장으로 이미 확정
            return False
        pose = self.to_map(odom)
        end = self.last_join(pose[:2], pose[2])
        slow = at_speed(self.cp, self.cruise)
        gears = end and forward(odom, self.to_odom(end), slow)
        if not gears:
            self.turn_pass('uturn_0')
            return False
        self.approach = True
        self.drive('UTURN', 'arrow_approach', gears, end, slow, arrow='uturn_0')
        return True

    def turn_step(self, odom):
        """Per tick: re-plan the rest of the way after a fix, record arrows passed
        unfixed, end the row-end approach once fixed or at its end (then turn).
        Return True when this tick ended.
        """
        if self.replan:
            name, self.replan = self.replan, None
            self.replan_after(name, odom)
        self.turn_passed(odom)
        if not self.approach or not ('uturn_0' in self.done_turns or self.follow.done):
            return False
        self.approach = False
        self.turn_pass('uturn_0')  # 못 고쳤으면 기록 (고쳤으면 그대로)
        self.next_leg(odom)
        return True

    def turn_passed(self, odom):
        """Record the next arrow (uturn_1, exit) as passed once the leg that can fix
        it is over (uturn_0: the row end and the approach decide).
        """
        name = self.turn_next()
        if name in ('uturn_0', None) or not self.lower_way():
            return None
        if self.state in SEARCHING:  # U 턴에서 아래 줄 탐색 선으로 바로 (lot_lower)
            return self.turn_pass(name, 'seen only while searching (map way)')
        if self.state == 'UTURN' and name == 'exit':
            return None  # 출구 전 마지막 U 턴 구간
        over = self.follow.done or (
            name == 'uturn_1'
            and self.state == 'TO_EXIT'
            and self.passed_pose(odom, self.lane_after)
        )
        if over:
            self.turn_pass(name)
        return None

    def lower_way(self):
        """Return True on the way the second U-turn arrow and the exit arrow lie on:
        the last U-turn leg, the exit lane, or a row search after the U-turn.
        """
        if self.state == 'UTURN':
            return not self.route and not self.approach
        if self.state in SEARCHING:
            return self.line is not None and bool(self.line[2])  # 출구 차로 줄
        return self.state == 'TO_EXIT'

    def replan_after(self, name, odom):
        """Plan the rest of the way again from the pose fixed on arrow name."""
        if name == 'uturn_0':
            if self.lane is not None:  # 차로 가운데: 남은 차로를 고친 끝까지
                end = self.last_join(self.to_map(odom)[:2], self.yaw)
                self.refollow(end and forward(odom, self.to_odom(end), self.slow()))
            return None
        end = exit_goal(self.lot.out)
        if name == 'exit':
            return self.refollow(forward(odom, self.to_odom(end), self.slow()))
        maps = (self.to_odom, self.to_map)
        line, toward = self.lot.uturn[1], self.lot.out[0]
        lanes = [r.lane for r in self.lot.rows.values()]  # 칸 줄 경계 (lot_uturn)
        gears, goal = join_line(
            odom, self.to_map(odom), maps, line, toward, self.slow(), lanes
        )
        if gears and self.state == 'TO_EXIT':  # 출구 차로 가운데 (lot_lower)
            rest = forward(self.to_odom(goal), self.to_odom(end), self.slow())
            gears = gears + rest if rest else None
            self.lane_after = goal if gears else self.lane_after
        return self.refollow(gears)

    def slow(self):
        """Return the follow parameters of the drive now: search speed on a lane
        center (lot_center), else the map way speed.
        """
        return at_speed(self.cp, self.cruise) if self.lane is not None else self.cp

    def refollow(self, gears):
        """Follow gears from now (None = keep the old way, record it)."""
        if gears:
            self.follow = PathFollower(gears, self.slow())
        else:
            self.record('replan_failed', rule='kept the map way')
