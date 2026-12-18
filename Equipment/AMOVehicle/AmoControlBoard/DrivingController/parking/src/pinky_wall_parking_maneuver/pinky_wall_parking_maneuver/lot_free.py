"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free.py

지도 없이 바닥 화살표만 보고 주차장 한 바퀴 (1 단계, 주차 없음)

역할: LotDrive 가 상속하는 부분 (use_free 로 켬, 실물 launch arrows:=free). ROS 미사용.
      길은 본 화살표가 정함 (사용자 12-15: 지도는 모르는 것이 처음 컨셉). 지도는 못 볼 때 대비책 (지도 길),
      그 대비책으로 넘어갈 마지막 자리 (안전 한도), 기록 (본 화살표가 지도와 얼마나 다른지) 에만 씀.
방법: 모두 odom 좌표.
      1. 따라갈 선 = 마지막으로 확정한 화살표의 몸통 선 (처음 = 출발 자세의 방향). 곧은 구간 (free_leg) =
         그 선 위로 min(라이다 빈 거리, 안전 한도) 까지 탐색 속도로 전진.
      2. 곧은 구간에서 본 화살표만 모음 (꺾는 중 = 기록만: 비스듬히 본 화살표를 잘못 읽지 않게). 확정 = 입구
         고치기와 같은 k 장, 머리 tol 안 (튄 장은 뺀 묶음, free_geom.agreeing). 쓴 화살표 (머리가
         몸통 반 길이 안) 는 다시 안 씀.
      3. 확정한 화살표 선에 전진으로 올라탐 (lot_route.join_line, 좌표 변환 없음, 줄 경계 대신 라이다 점에
         차체가 닿는지 검사, 올라탈 점은 그 선 위 라이다 빈 거리까지). 방향이 지금 선과 짝 범위 (lot_arrow.gates
         의 각) 를 넘게 다르면 꺾음 = 횟수 셈. 꺾음 두 번 뒤의 곧은 화살표 = 출구: 그 머리까지 가서 EXITED.
      4. 대비책 (기록 free_map): 곧은 구간이 끝났는데 확정 못 함, 길이 없음, 라이다 점 없음 -> 지도 길
         (남은 U 턴 화살표 lot_uturn.next_leg, 꺾음 두 번 뒤면 출구 머리까지).
      5. 지도를 쓰는 곳 (대비책, 안전 한도, 기록) 은 모두 lot_free_map 한 파일.
실행: 라이브러리 (lot_drive, test_lot_free)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import (
    agreeing,  # 머리가 맞는 장 묶음
    arrow_hit,  # 본 화살표 한 장
    arrow_line,  # 확정 화살표 선
    body_hits,  # 꺾는 길 차체 검사
    clear,  # 라이다 빈 거리
    unit,  # 방향 벡터
)
from pinky_wall_parking_maneuver.lot_arrow import (
    gates,  # 짝 범위 (거리, 각)
    known_arrows,  # 지도 화살표
)
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록 반올림
from pinky_wall_parking_maneuver.lot_free_corner import LotFreeCorner  # 모서리
from pinky_wall_parking_maneuver.lot_free_map import LotFreeMap  # 지도 쓰는 곳
from pinky_wall_parking_maneuver.lot_free_peek import LotFreePeek  # 칸 줄 엿보기
from pinky_wall_parking_maneuver.lot_free_slow import LotFreeSlow  # 보면 느리게
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도
    forward,  # 전진만 경로
    join_line,  # 선 올라타기
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체, 여유

STATES = ('ENTER', 'UTURN', 'TO_EXIT')  # 꺾음 0 / 1 / 2 번 뒤 (기록용 상태 이름)
SAME = (lambda q: q, lambda q: q)  # odom 그대로 (join_line 의 지도 변환 자리)


class LotFree(LotFreeSlow, LotFreeCorner, LotFreePeek, LotFreeMap):
    """Arrow-only lap (mixin of LotDrive, uses its attributes)."""

    free = None  # (k, tol): 켜짐, None = 끔
    points = None  # 마지막 라이다 점 (Nx2, odom), 노드가 넣음

    def use_free(self, k, tol):
        """Drive the lap by the floor arrows alone (no rows: stage 1 has no parking)."""
        if self.plan is not None:
            raise ValueError('arrows free: no rows (the arrow lap does not park)')
        self.free, self.op = (int(k), float(tol)), ObsParams()
        self.fmode, self.fturns, self.fhits, self.fused = 'arrow', 0, [], []
        self.fstep, self.fend = None, False  # 'leg' 곧은 구간 / 'join' 올라타기

    def free_begin(self, odom):
        """Start the lap along the start heading. Return False if switched off."""
        if self.free is None:
            return False
        self.fline = (np.asarray(odom[:2], float), unit(odom[2]))
        self.free_leg(odom, 'free_start')
        return True

    def free_slow(self):
        return at_speed(self.cp, self.cruise)

    def free_leg(self, odom, event):
        """Straight along the line in use up to the lidar clear distance or the map
        safety point, watching the arrows.
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        cap, room = self.free_cap(p, u, r), clear(self.points, r, u, self.op)
        far = min(cap, room)
        if not math.isfinite(far) or far < self.cp.step:
            return self.free_map(
                odom, f'no way ahead (clear {room:.3f}, cap {cap:.3f})'
            )
        q = p + u * (float(u @ (r - p)) + far)
        goal = (float(q[0]), float(q[1]), math.atan2(u[1], u[0]))
        gears = forward(odom, goal, self.free_slow())
        if not gears:
            return self.free_map(odom, 'no forward path along the arrow line')
        if self.fstep != 'peek':  # 엿보기 (같은 선) 에서 이어지면 모은 화살표 장 유지
            self.fhits = []
            self.slow_clear()
        self.fstep = 'leg'
        state = STATES[min(self.fturns, 2)]
        self.drive(
            state,
            event,
            gears,
            self.to_map(goal),
            self.free_slow(),
            clear=rnd(min(room, 9.0)),
            cap=rnd(min(cap, 9.0)),
        )

    def free_on(self, tail, head, odom, t=None, left=None):
        """One arrow seen (odom) at image time t, view left ahead (m): gather it on
        a straight (the map way's straight to the exit too); confirmed = join its line.
        """
        if self.free is None or not self.free_gather():
            return
        hit = arrow_hit(tail, head)
        if any(np.hypot(hit[0] - x, hit[1] - y) < hit[4] / 2 for x, y in self.fused):
            return  # 이미 쓴 화살표
        self.fhits.append(hit)
        group = agreeing(self.fhits, self.free[1])  # 튄 장은 뺀 묶음
        if len(group) < self.free[0]:
            return self.slow_seen(odom, t, left, len(group))
        mean = tuple(float(v) for v in group.mean(0))
        self.fhits = []
        self.fused.append(mean[:2])
        self.slow_clear()
        if self.fmode == 'map':
            self.free_back(odom)
        self.free_take(arrow_line(mean), odom)

    def free_take(self, line, odom):
        """Join the confirmed arrow line (tail, head, u): a turn, a straight fix, or
        the exit (a straight after two turns).
        """
        tail, head, u = line
        turn = (
            abs(
                math.remainder(
                    math.atan2(u[1], u[0])
                    - math.atan2(self.fline[1][1], self.fline[1][0]),
                    math.tau,
                )
            )
            > gates(known_arrows(self.lot))[1]
        )
        name = self.free_note(tail, head, turn)
        if not turn and self.fturns >= 2:  # 출구: 머리까지
            goal = (float(head[0]), float(head[1]), math.atan2(u[1], u[0]))
            self.fstep, self.fend = 'join', True
            return self.drive(
                'TO_EXIT',
                'free_exit',
                forward(odom, goal, self.free_slow()),
                self.to_map(goal),
                self.free_slow(),
                arrow=name,
            )
        room = clear(self.points, head, u, self.op)
        if self.points is None or not len(self.points):
            return self.free_map(odom, 'no lidar points to check the turn')
        far = np.hypot(*(np.asarray(self.points)[:, :2] - head).T).max()
        reach = room if math.isfinite(room) else float(far)
        line, cp = np.array([tail, head]), self.free_slow()  # 곧게 = 가까운 자리
        gears, goal = (
            join_line(odom, odom, SAME, line, head + u * reach, cp)
            if turn
            else self.near_join(odom, tail, u, reach) or (None, None)
        )
        if gears is not None and body_hits(gears, self.points, self.op):
            gears = None
        if gears is None:
            if turn:
                return self.free_map(odom, 'no way onto the turn arrow')
            return self.record('free_keep', arrow=name, reason='no way onto the arrow')
        self.fturns += int(turn)
        self.fline, self.fstep = (tail, u), 'join'
        self.drive(
            STATES[min(self.fturns, 2)],
            'free_turn' if turn else 'free_join',
            gears,
            self.to_map(goal),
            self.free_slow(),
            arrow=name,
        )

    def free_step(self, odom):
        """Return True when the free lap took this tick (a leg or join ended)."""
        if self.free is None or self.fmode != 'arrow' or not self.follow.done:
            return False
        if self.fend:
            self.go('EXITED', 'exited', reason='free: exit arrow head')
        elif self.fstep in ('join', 'peek'):  # 새 차로면 먼저 엿보기 (lot_free_peek)
            self.peek_step(odom) or self.free_leg(odom, 'free_leg')
        else:
            self.free_map(odom, 'no arrow confirmed on the way')
        return True
