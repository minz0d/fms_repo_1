"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_park.py

화살표 한 바퀴 (lot_free) 의 엿보기 (lot_free_peek) 가 찾은 줄을 탐색·주차 노드에 잇기 (2 단계 2b)

역할: LotDrive 가 상속 (use_park 로 켬, 실물 launch arrows:=free peek:=true park:=true). ROS 미사용.
      사용자 12-16 승인 (plans/free_park_design_2026-12-16.md 5 장): 있는 기능을 잇기만 함. 탐색·주차 노드,
      직각 탐색 주행 (lot_seen.start_search, 본 입구 선 따라가기), 계획 실패 다시 찾기 (slot_skip) 는 그대로.
방법: 모두 odom 좌표 (탐색 길만 lot_seen 이 쓰는 지도 꼴로 바꿔 넣음 = 같은 변환, 지도 선은 안 씀).
      1. 판단 때 = 한쪽으로 옮긴 엿보기 (또는 그쪽 곧게 더 보기) 가 끝났을 때, 그쪽 줄이 확정돼 있으면 (사용자
         12-16: 확정 순간이 아님, 평행 줄이 먼저 직각으로 읽혔다가 0.5~2.3 s 뒤 바로잡힘 = 실물 8·9 회차)
      2. 라이다로 그 줄이 분명히 다 찼으면 (free_rows.row_full: 칸 폭 틈이 하나도 없음) 건너뜀 (park_skip),
         엿보기를 이어 감. 아니면 탐색 선 = 화살표 선에서 그쪽으로 (입구 - offset) 떨어진 선 (본 입구로 정함)
      3. 탐색 끝 = 탐색 선 위 남은 길 (라이다 빈 거리, 안전 한도) 끝. 직각 줄 (마지막 차로가 아니면) 은 far 를
         남김 = 그 선에서 다음 화살표를 볼 곧은 길 (엿보기 옮김 규칙과 같음). 평행은 탐색 노드가 차선 끝까지 감.
         (돌아오기는 실물 x 1.37 판단에서 N 탐색 길이 0 이 됨, 12-16 실물 final_N3_x2_1). 못 찾는 자리 =
         찬 칸 (사용자 12-16). 올라탄 뒤 남은 선 >= 계획기 runway (짧으면 앞으로 못 감 = 실물 FAIL)
      4. 탐색 선 올라타기 = 엿보기의 가장 가까운 닿는 자리 (near_join). 직각은 올라타는 길에서 탐색 노드를 켬
         (지도 모드 U 턴 올라타기와 같음), 평행은 올라탄 뒤 slot_search 를 켬 (지도 모드 ENTER 끝과 같음)
      5. 빈 칸 없이 줄 끝 (after_row): 반대쪽을 아직 판단 안 한 직각 줄 = 후진해 반대쪽 줄 (lot_free_back),
         평행 줄 = 후진하며 U 턴 화살표를 봄 (못 보면 지도 길, lot_free_back), 마지막 차로 = 그 자리 EXITED,
         그 밖의 직각 = 그 탐색 선을 따라갈 선으로 삼아 U 턴 화살표를 보며 이어 감
실행: 라이브러리 (lot_drive, test_free_park)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import clear  # 길 검사
from pinky_wall_parking_maneuver.free_rows import row_full  # 다 찬 줄
from pinky_wall_parking_maneuver.lot_base import SEARCH_NODE, rnd  # 탐색 노드, 기록
from pinky_wall_parking_maneuver.lot_free import STATES  # 꺾음 횟수 -> 상태 이름
from pinky_wall_parking_maneuver.lot_free_back import LotFreeBack  # 줄 끝 후진
from pinky_wall_parking_maneuver.lot_peek_moves import MOVE, NAMES  # 쪽 이름


class LotFreePark(LotFreeBack):
    """Search and park in the rows the peek found (mixin of LotDrive)."""

    fpark = None  # {'perp': (폭, 깊이), 'par': (길이, 폭)} 표준 칸 (탐색 노드와 같음), None = 끔
    fdone_line, fdone = None, ()  # 판단한 선, 판단한 (쪽, 줄 종류)

    def use_park(self, perp_type, perp, par):
        """Search the found rows; perp_type = perpendicular entry (front / rear),
        perp = (width, depth), par = (length, width) of the standard slots (m).
        """
        self.perp_type = perp_type
        self.fpark = {'perp': tuple(map(float, perp)), 'par': tuple(map(float, par))}

    def park_try(self, odom):
        """At the end of a peek move: search a row found beside the line (the side
        just moved to first) unless it is full. Return True if the way onto its search
        line drives now.
        """
        if self.fpark is None or not self.ffound:
            return False
        if self.fdone_line is not self.fline:  # 새 차로
            self.fdone_line, self.fdone = self.fline, set()
        if self.flook and self.fside not in self.ffound:
            return False  # 후진해 온 쪽을 곧게 다시 볼 차례 (look_back)
        first = self.fside or 1
        todo = {(k, v[0]) for k, v in self.ffound.items()} - self.fdone
        if todo and self.look_back(odom):  # 엿본 쪽이 못 정해졌으면 탐색 전에 다시 봄
            return True
        for side in (first, -first):
            kind = self.ffound.get(side, (None,))[0]  # 바로잡은 줄 (평행) 은 다시 판단
            if kind and (side, kind) not in self.fdone:
                self.fdone.add((side, kind))
                if self.park_side(odom, side, *self.ffound[side]):
                    return True
        return False

    def park_side(self, odom, side, kind, dist):
        """Start onto the search line of the row on side (kind, entrance dist), or
        record why not. Return True if it drives now.
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        at = p + np.array([-u[1], u[0]]) * side * (dist - self.offset)
        if kind == 'par':  # 노드가 몰고, 끝나면 지도 길: 화살표 선의 남은 길
            room = end = self.peek_room(odom)
        else:  # 탐색 선을 따라 이어 감: 마지막 차로가 아니면 다음 화살표 볼 far 남김
            room = min(clear(self.points, r, u, self.op), self.free_cap(at, u, r))
            end = room if self.fturns >= 2 else room - self.fpeek[0]
        if row_full(self.points, p, u, r, side, dist, self.fpark[kind], room):
            self.record('park_skip', side=NAMES[side], kind=kind, rule='lidar: full')
            return False
        line = end - self.cp.runway  # 올라탄 뒤 남은 선 >= 계획기 끝 곧은 길
        best = line > self.cp.step and self.near_join(odom, at, u, line)
        if not best:
            self.record('park_way', side=NAMES[side], kind=kind, end=rnd(end))
            return False
        self.record('park_row', side=NAMES[side], kind=kind, entrance=rnd(dist))
        self.fmode, self.row, self.seen, self.search = 'park', NAMES[side], [], False
        gears, goal = best
        if kind == 'par':  # 올라탄 뒤 slot_search (park_step)
            self.fstep, self.park_type = 'park_join', 'parallel'
            self.drive(
                self.state, 'park_join', gears, self.to_map(goal), self.free_slow()
            )
            return True
        self.fstep, self.park_type, self.search = 'search', self.perp_type, True
        self.fstart = (tuple(map(float, odom)), side)  # 빈 칸 없으면 돌아올 자리
        self.search_node = f'{SEARCH_NODE}_{NAMES[side]}'
        q = at + u * (float(u @ (r - p)) + end)
        stop = self.to_map((float(q[0]), float(q[1]), goal[2]))
        self.line = (self.to_map(goal), stop, self.fturns >= 2)
        self.keep, self.join, self.asked = None, None, False
        self.start_search(odom, (gears, self.to_map(goal)))
        return True

    def park_step(self, odom):
        """Return True when the way onto a parallel search line ended (start the
        parallel search, slot_search drives the row) or the back drive ended (go on
        with the peek moves left: the other side).
        """
        if self.fpark is None or not self.follow.done:
            return False
        if self.fstep == 'back':  # 반대쪽 옮김 자리로 왔으면 그 옮김은 함
            self.fmode, self.fstep = 'arrow', 'peek'
            done = (self.fside, MOVE) if self.fside else None
            self.fmoves = [m for m in self.fmoves if m[1:] != done]
            self.peek_step(odom) or self.free_leg(odom, 'free_leg')
            return True
        if self.fstep != 'park_join':
            return False
        self.fstep, self.fpar = 'search', tuple(map(float, odom))  # 후진 한도
        self.calls.append('slot_search/start')
        self.go('PAR_SEARCH', 'search_start')
        return True

    def after_row(self, reason, odom):
        """Row searched to its end without a free slot (file header 5, 6)."""
        if self.fpark is None or self.fmode != 'park':
            return super().after_row(reason, odom)
        self.record('park_row_end', reason=reason)
        if self.park_back(reason, odom):
            return None
        if self.fturns >= 2:
            return self.go('EXITED', 'exited', reason=f'free: last row end ({reason})')
        if not self.search:  # 평행: 탐색 선 따라 후진하며 U 턴 화살표 (못 보면 지도 길)
            return self.turn_back(reason, odom)
        p = np.asarray(self.to_odom(self.line[1])[:2], float)  # 탐색 선을 따라갈 선으로
        self.state, self.search, self.line = STATES[min(self.fturns, 2)], False, None
        self.fmode, self.fline = 'arrow', (p, self.fline[1])
        self.fpeeked = self.fline  # 이 선은 다시 엿보지 않음
        self.fstep, self.fmoves, self.fside = 'leg', (), 0
        self.free_leg(odom, 'free_leg')
