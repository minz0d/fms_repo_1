"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_map.py

화살표 한 바퀴 (lot_free) 에서 지도를 쓰는 곳만 모은 부분: 대비책, 안전 한도, 기록

역할: LotFree 가 상속 (LotDrive 의 속성을 씀). ROS 미사용. 길을 정하는 데는 지도를 쓰지 않음 (lot_free).
방법: - free_cap (안전 한도): 곧은 구간을 지도의 다음 꺾음 화살표에 전진으로 올라탈 수 있는 마지막 자리
        (lot_center.last_join) 까지만, 꺾음 두 번 뒤면 지도 출구 머리까지. 그 너머로 가면 대비책이 못 돎
      - free_note (기록): 확정한 화살표가 지도의 어느 화살표인지·오차 (free_arrow). 짝이면 지도 자세도
        고침 (대비책 길이 바닥에 맞게, lot_arrow.refit)
      - free_map (대비책, 사용자 12-15 18:55): 지도 길로 넘김 (남은 U 턴 화살표 = lot_uturn.next_leg, 꺾음
        두 번 뒤 = 지도 출구 머리), 기록 free_map rule 'map way'
      - free_gather / free_back: 지도 길에서도 출구로 가는 곧은 구간 (TO_EXIT) 에서는 화살표를 모으고, 확정하면
        화살표로 돌아옴 (12-16 실물: 대비책 뒤 출구를 보고도 기록만 함). 지도 길의 U 턴 올라타기는 꺾는 중
        이라 안 모음 (화살표 한 바퀴의 올라타기와 같음)
실행: 라이브러리 (lot_free, test_lot_free)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

from pinky_wall_parking_maneuver.free_geom import unit  # 방향 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_arrow import (
    arrow_error,  # 지도 화살표와 오차
    known_arrows,  # 지도 화살표
    match,  # 지도 화살표 짝
    refit,  # 지도 자세 고치기
)
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록 반올림
from pinky_wall_parking_maneuver.lot_route import (
    exit_goal,  # 지도 출구 머리
    forward,  # 전진만 경로
    legs,  # 지도 U 턴 화살표
)


class LotFreeMap:
    """Map uses of the arrow lap (mixin of LotFree)."""

    def free_cap(self, p, u, r):
        """Return how far ahead of r the map allows the straight (the last point that
        still joins the next map turn, or the map exit head): the fallback limit.
        """
        if self.fturns < 2:
            m = self.to_map((*p, math.atan2(u[1], u[0])))  # 지도로 본 따라갈 선
            end = self.last_join(m[:2], m[2], self.fturns)
        else:
            end = None if self.lot.out is None else exit_goal(self.lot.out)
        if end is None:
            return 0.0
        return float(u @ (np.asarray(self.to_odom(end)[:2]) - r))

    def free_note(self, tail, head, turn):
        """Record the confirmed arrow; if it is a map arrow, fix the map pose on it
        (for the fallback). Return the map arrow name (None = no map arrow fits).
        """
        seen = np.array([self.to_map((*p, 0.0))[:2] for p in (tail, head)])
        known = known_arrows(self.lot)
        name, _ = match(seen, known)
        err = arrow_error(seen, known[name]) if name else None
        if name:
            self.start = refit(self.start, known[name], err)
        self.record(
            'free_arrow',
            arrow=name,
            turn=turn,
            turns=self.fturns + int(turn),
            seen=[[rnd(v) for v in q] for q in seen],
            err=err and [rnd(err[0]), rnd(err[1]), round(math.degrees(err[2]), 2)],
        )
        return name

    def free_map(self, odom, why):
        """Fall back to the map way from here (recorded as free_map)."""
        self.fmode, self.fstep, self.fhits = 'map', None, []
        self.slow_clear()
        self.record('free_map', reason=why, turns=self.fturns, rule='map way')
        self.route = legs(self.lot)[0][self.fturns :]
        if self.route:
            return self.next_leg(odom)
        if self.lot.out is None:
            return self.go('FAIL', 'fail', reason=f'free: {why}, no map way')
        goal = exit_goal(self.lot.out)
        gears = forward(odom, self.to_odom(goal), self.cp)
        at = self.to_odom(goal)[:2]
        if gears is None and np.hypot(at[0] - odom[0], at[1] - odom[1]) < self.cp.step:
            return self.go('EXITED', 'exited', reason='free: at the map exit head')
        self.drive('TO_EXIT', 'to_exit', gears, goal)

    def free_gather(self):
        """Return True if a seen arrow is gathered now: on the lap's straights (and
        the back after a parallel row, lot_free_back), or on the map way's straight to
        the exit.
        """
        if self.fmode == 'map':
            return self.state == 'TO_EXIT'
        return self.fmode == 'arrow' and self.fstep in ('leg', 'peek', 'turn_back')

    def free_back(self, odom):
        """Back from the map way to the arrows, on the map straight to the exit (the
        map way made both turns): the line in use = the heading now.
        """
        self.fmode, self.fturns = 'arrow', len(legs(self.lot)[0])
        self.fline = (np.asarray(odom[:2], float), unit(odom[2]))
        self.record('free_back', turns=self.fturns, rule='arrow way')
