"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_back.py

찾은 줄을 빈 칸 없이 끝까지 탐색한 뒤 후진 (lot_free_park 의 줄 끝, 2 단계 2b)

역할: LotFreePark 가 상속. ROS 미사용. 사용자 12-17 카드 ("N 끝에서 후진", "남은 엿보기", "비스듬히 후진")
      와 12-17 10:55 말 ("위 차로에서도 평행 주차 체크 후 자리가 없으면 후진 해서 바닥의 좌회전 화살표를
      봐야 함", "N 과 평행을 모두 체크하고 화살표까지 체크"). 화살표를 보고 주행이 기본 (사용자 방침).
방법: 모두 odom 좌표, 화살표 선 (fline) 방향 u 를 따라 뒤로. 후진 길이 = 그 탐색을 시작한 자리까지 (한도).
      1. 직각 줄 끝 (park_back): 반대쪽을 아직 판단 안 했으면 탐색 시작 자리의 반대쪽 엿보기 자리 (화살표
         선에서 반대쪽으로 옮김 폭) 까지 비스듬히 후진, 후진 중 반대쪽 줄을 모음 (카메라가 앞 바닥을 봄) ->
         남은 엿보기 (lot_free_park.park_step). 위·아래 차로 같음 (위 = N 끝 -> 평행 줄)
      2. 평행 줄 끝 (turn_back): 탐색 노드가 끝난 자리는 U 턴 화살표를 지났을 수도 (실물 final_B_x2_2 끝
         x 0.14, 화살표 0.25), 앞일 수도 있음 (final_P5_x2_5 끝 0.568, 평행 선에선 화살표 꼬리가 시야 밖)
         -> 평행 탐색 시작 자리의 화살표 선 (차로 가운데) 위로 비스듬히 후진하며 화살표를 모음
         (lot_free_map.free_gather) -> 확정하면 화살표로 꺾음 (lot_free.free_take), 못 보고 끝나면 화살표
         선을 따라 앞으로 (free_leg = 한 바퀴 직진, 사용자 12-17 카드 "이 설계로 진행") -> 거기서도 못 보면
         지도 길 U 턴 (lot_free.free_step 대비책, free_map)
      3. 엿보기 끝 (look_back, 사용자 12-17 12:29 "하단에서도 적용"): 선 판단은 났는데 확정 못 한 쪽
         (실물 final_P5_x2_8: P1~P4 물체, 오른쪽에 붙어 달린 길 0.18 m, 판단 4 장 < 6) 은 그쪽 판단이
         처음 난 자리까지 그쪽 엿보기 선으로 비스듬히 후진, 후진한 길만큼 그쪽에 붙어 곧게 다시 봄
         (lot_peek_moves.peek_dwell). 쪽마다 한 번. 선이 전혀 안 보인 쪽은 안 함. 위·아래 차로 같음
         다시 볼 선 = 그쪽에서 본 판단들이 가리키는 탐색 선 (입구 가운데값 - offset, 엿보기 선보다 멀
         때만; 사용자 12-17 14:30 카드, 실물 final_M6_x2_1: M 입구가 엿보기 선에서 옆 0.21 m = 시야 밖,
         곧게 0.72 m 다시 봐도 0 장). 후진으로 가므로 한 번에 건너는 옮김 폭 제한이 없음
         그 줄이 다시 볼 자리부터 남은 길 끝까지 라이다로 다 찼으면 (row_full, 입구 = 본 판단) 다시
         안 봄 (사용자 12-17 15:01 카드; 실물 final_M6_x2_2: 다 찬 P 줄을 다시 봐 15 s 낭비. 다시 볼
         구간만 보면 P5 배치 (P3·P4 물체, 그 앞 P5 빔) 도 다 찬 줄로 읽히므로 반드시 끝까지)
         찾은 줄 탐색 전 (lot_free_park.park_try, 사용자 12-17 13:41 카드) 에도 같음: 이미 엿본 쪽이
         못 정해졌으면 먼저 다시 봄 (실물 final_B_x2_5: N 미확정 + 평행 줄 늦게 확정 -> B 지나침)
      4. 길 = 거꾸로 따라가는 가장 완만한 길 (lot_gentle), 차체가 라이다 점에 닿으면 곧게 후진.
         후진 길이는 기록 (park_back length) 으로 실물에서 다시 판단
실행: 라이브러리 (lot_free_park)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import body_hits  # 길 검사
from pinky_wall_parking_maneuver.free_rows import row_full  # 다 찬 줄
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록
from pinky_wall_parking_maneuver.lot_free import STATES  # 꺾음 횟수 -> 상태 이름
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 완만한 길
from pinky_wall_parking_maneuver.lot_peek_moves import DWELL, MOVE, NAMES  # 엿보기

WHY = 'peek: row not settled'  # 다시 보러 후진하는 기록의 이유


class LotFreeBack:
    """Back along the arrow line after a row searched with no free slot."""

    fstart = None  # 직각 탐색 시작 (odom 자세, 쪽): 빈 칸 없으면 돌아올 자리
    fpar = None  # 평행 탐색 시작 (odom 자세): 후진 한도
    flooked_line, flooked = None, ()  # 다시 본 선, 그 선에서 다시 본 쪽

    def park_back(self, reason, odom):
        """Perp row searched to its end with no free slot: if the other side was not
        judged yet, back to where the search began, onto the other side's peek line
        (gathering its row on the way). Return True if it drives now.
        """
        if not self.search or self.fstart is None:
            return False
        (start, side), self.fstart = self.fstart, None
        back = self.back_len(odom, start)
        if any(k == -side for k, _ in self.fdone) or back <= self.cp.step:
            return False
        self.fstep, self.search, self.line = 'back', False, None
        q = self.peek_spot(odom, back, -side)
        onto = self.back_drive(odom, q, back, reason, side=NAMES[-side])
        self.fside = -side if onto else self.fside
        return True  # fmode 'park' 그대로 = 화살표는 안 봄, 줄은 모음 (see_lines)

    def look_back(self, odom):
        """Peek ended with a row seen on a side (a mark) but not settled: back onto
        that side's peek line to where its first mark came, then look straight along
        it again (once per side and line). Return True if it drives now.
        """
        if self.fpark is None:
            return False
        if self.flooked_line is not self.fline:  # 새 차로
            self.flooked_line, self.flooked = self.fline, set()
        first = self.fside or 1
        for side in (first, -first):
            start = self.ffirst.get(side)
            if start is None or side in self.ffound or side in self.flooked:
                continue
            if any(m[1:] == (side, MOVE) for m in self.fmoves):
                continue  # 아직 안 엿본 쪽: 그 옮김이 먼저
            self.flooked.add(side)
            back = self.back_len(odom, start)
            if back <= self.cp.step:
                continue
            kind, dist = self.seen_row(side)
            if self.back_full(odom, back, side, kind, dist):
                self.record(
                    'look_skip', side=NAMES[side], kind=kind, rule='lidar: full'
                )
                continue
            self.fmode, self.fstep = 'park', 'back'  # 끝 = lot_free_park.park_step
            self.fmoves, self.flook = [(0.0, side, DWELL)], back
            shift, why = max(self.peek_shift(), dist - self.offset), WHY
            q = self.peek_spot(odom, back, side, shift)  # 본 입구 쪽으로 붙어 다시 봄
            note = {'side': NAMES[side], 'shift': rnd(shift)}
            onto = self.back_drive(odom, q, back, why, **note)
            self.fside = side if onto else self.fside
            return True
        return False

    def seen_row(self, side):
        """Return (kind, entrance m) the marks of side point to: the kind most of
        them give and the median distance of those.
        """
        kinds = [k for k, _ in self.frows[side]]
        kind = max(sorted(set(kinds)), key=kinds.count)
        return kind, float(np.median([d for k, d in self.frows[side] if k == kind]))

    def back_full(self, odom, back, side, kind, dist):
        """Return True if the lidar shows no slot-wide gap in that row from back (m)
        behind odom to the end of the way ahead (free_rows.row_full).
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        reach = back + self.peek_room(odom)
        return row_full(
            self.points, p, u, r - u * back, side, dist, self.fpark[kind], reach
        )

    def peek_spot(self, odom, back, side, shift=None):
        """Return the point back (m) behind odom beside the line on side: on its
        peek line, or shift (m) off the line when given.
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        left, off = np.array([-u[1], u[0]]), shift or self.peek_shift()
        return p + u * float(u @ (r - p) - back) + left * side * off

    def turn_back(self, reason, odom):
        """Parallel row searched to its end with no free slot: back onto the arrow
        line where the search began, gathering the turn arrow; no arrow by then =
        straight on along the arrow line (free_step).
        """
        start, self.fpar = self.fpar, None
        back = 0.0 if start is None else self.back_len(odom, start)
        if back <= self.cp.step:
            return self.free_map(odom, f'parallel row end ({reason})')
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        self.fmode, self.fstep, self.fhits = 'arrow', 'turn_back', []
        self.back_drive(odom, p + u * float(u @ (r - p) - back), back, reason)
        return None

    def free_step(self, odom):
        """Go on along the arrow line watching the arrows (lot_free.free_leg) when
        the back after a parallel row ended with no arrow. Return True if taken.
        """
        on = self.free is not None and self.fmode == 'arrow'  # 한 바퀴 켬
        if on and self.fstep == 'turn_back' and self.follow.done:
            self.free_leg(odom, 'free_leg')
            return True
        return super().free_step(odom)

    def back_len(self, odom, start):
        """Return how far odom is ahead of start along the arrow line (m)."""
        u = self.fline[1]
        return float(u @ (np.asarray(odom[:2], float) - np.asarray(start[:2], float)))

    def back_drive(self, odom, q, back, reason, **note):
        """Back to q (heading = the arrow line), the gentlest way reversed, straight
        back along the line if the body would touch a lidar point. Return True if the
        gentle way (onto q) drives.
        """
        u = self.fline[1]
        r, yaw = np.asarray(odom[:2], float), float(np.arctan2(u[1], u[0]))
        goal = (float(q[0]), float(q[1]), yaw)
        ahead = gentle(goal, tuple(map(float, odom)), self.free_slow())  # 거꾸로 = 후진
        onto = bool(ahead) and not body_hits(ahead, self.points, self.op)
        if onto:
            gears = [(pts[::-1], -1) for pts, _ in ahead[::-1]]
        else:  # 곧게 후진 (지금 선 위)
            s = np.arange(0.0, back + self.cp.step / 2, self.cp.step)
            pts = np.column_stack([r - np.outer(s, u), np.full(len(s), yaw)])
            gears, goal = [(pts, -1)], (*map(float, pts[-1, :2]), yaw)
        self.drive(
            STATES[min(self.fturns, 2)],
            'park_back',
            gears,
            self.to_map(goal),
            self.free_slow(),
            onto=onto,
            reason=reason,
            **note,
        )
        return onto
