"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_peek_moves.py

화살표 한 바퀴의 좌우 엿보기 (lot_free_peek) 가 한 번에 하는 움직임 하나

역할: LotFreePeek 이 상속 (파일 200 줄 규칙). ROS 미사용.
      - peek_move: 선 옆 off 로 한 far 앞까지 완만한 S 자 (lot_gentle). 거기 길이 없으면 같은 옆 거리에서 far
        넘어 닿는 가장 가까운 자리 (near_join, 끝 화살표를 볼 far 는 남김). 12-16 실물 peek_x2_6: 반대쪽으로
        건너는 둘째 옮김 (옆 2 x shift) 은 앞으로만 가는 최소 거리 = runway + sqrt(4 R y - y^2) = 0.363 m 라
        far 0.355 안에 안 들어가 방향 0 도 이하에서 길 없음 -> M 줄 놓침 (방향 오차 -2 도면 0.367 필요)
      - peek_dwell: 옮긴 옆 자리 그대로 곧게 더 가며 봄. 12-16 실물 arrowchk_peek_x2_4: 아래 왼쪽 M 줄은
        나눔 선 끝이 0.31~0.355 m 앞일 때만 보여 (선 하나 약 4.5 cm), 왼쪽 옮김이 끝나 갈 때 3 장 뒤 바로
        오른쪽 옮김이 몸을 돌려 놓침 (확정 6 장). 길이 = far, 단 끝 화살표를 볼 far 는 남김 (남은 길 - far).
        그쪽이 확정되면 lot_free_peek 이 바로 다음 옮김으로 (곧은 길이라 중간에 멈춰도 됨, S 자와 다름)
      - peek_back: 옆으로 옮긴 채 끝나면 계획기가 닿는 가장 가까운 선 자리로 돌아옴 (near_join, 곧게 고치는
        화살표에 올라탈 때도 lot_free 가 씀)
      - peek_room: 선을 따라 남은 길 (라이다 빈 거리, 안전 한도)
      사용자 12-16 승인 "곧게 더 보기 넣기".
실행: 라이브러리 (lot_free_peek, test_free_peek)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_geom import body_hits, clear  # 길 검사
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록 반올림
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 완만한 옆 옮김
from pinky_wall_parking_maneuver.lot_route import forward  # 곧은 전진 길

NAMES = {1: 'left', -1: 'right'}
MOVE, DWELL = 'move', 'dwell'  # 엿보기 목록의 움직임 종류


class LotPeekMoves:
    """One move of the peek (mixin of LotFreePeek)."""

    fdwell = 0  # 곧게 더 보는 쪽 (0 = 아님)

    def peek_back(self, odom):
        """Return gently onto the line at the nearest point ahead the planner reaches
        when the peek ended beside it. Return True if that drives now.

        The leg plans to the far end of the line; from beside it the turn back onto
        the line came at that end, over the next arrow (12-16 peek_x2_2: still 8 deg
        off at the U-turn arrow, it left the view before the sixth image).
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        foot = p + u * float(u @ (r - p))
        if abs(float(np.array([-u[1], u[0]]) @ (r - foot))) <= self.free[1]:
            return False  # 이미 선 위
        best = self.near_join(odom, p, u, self.peek_room(odom))
        if best is None:
            self.record('peek_way', side=None, reason='no way back onto the line')
            return False
        self.fstep, self.fside = 'peek', 0
        cp = self.free_slow()
        self.drive(self.state, 'peek_back', best[0], self.to_map(best[1]), cp)
        return True

    def near_join(self, odom, p, u, room, lo=0.0):
        """Return (gears, goal odom pose) gently onto the line (p, u) at the nearest
        point ahead of the robot's foot on it, between lo and room, that the planner
        reaches clear of the lidar points, or None. Reach grows with the distance, so
        halve.
        """
        r, cp = np.asarray(odom[:2], float), self.free_slow()
        foot, yaw = p + u * float(u @ (r - p)), float(np.arctan2(u[1], u[0]))
        hi, best = room, None
        while hi - lo > cp.step:  # 닿는 가장 가까운 선 자리 (멀수록 닿기 쉬움)
            mid = (lo + hi) / 2.0
            q = foot + u * mid
            goal = (float(q[0]), float(q[1]), yaw)
            gears = gentle(odom, goal, cp)
            if gears and not body_hits(gears, self.points, self.op):
                best, hi = (gears, goal), mid
            else:
                lo = mid
        return best

    def peek_room(self, odom):
        """Return the way left along the line (lidar clear distance, safety cap)."""
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        return min(clear(self.points, r, u, self.op), self.free_cap(p, u, r))

    def peek_move(self, odom, off, side):
        """Drive gently to off (m, left +) beside the line one far ahead. Return True
        if a way was found.
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        far, side_p = self.fpeek[0], p + np.array([-u[1], u[0]]) * off
        q = side_p + u * (float(u @ (r - p)) + far)
        goal = (float(q[0]), float(q[1]), float(np.arctan2(u[1], u[0])))
        gears = gentle(odom, goal, self.free_slow())
        if not gears or body_hits(gears, self.points, self.op):  # far 넘어 가까운 자리
            gears, goal = self.near_join(
                odom, side_p, u, self.peek_room(odom) - far, far
            ) or (None, None)
        if gears is None:
            self.record('peek_way', side=NAMES.get(side), reason='no way')
            return False
        self.fstep, self.fside = 'peek', side
        self.drive(
            self.state,
            'peek',
            gears,
            self.to_map(goal),
            self.free_slow(),
            shift=rnd(off),
        )
        return True

    def peek_dwell(self, odom, side, reach=0.0):
        """Drive straight on at the side offset reached, up to far (reach if given =
        the way backed to look again; one far stays for the end arrow). Return True
        if it drives now.
        """
        (p, u), r = self.fline, np.asarray(odom[:2], float)
        far, cp = self.fpeek[0], self.free_slow()
        d = min(reach or far, self.peek_room(odom) - far)
        if d < cp.step:
            self.record('peek_dwell_skip', side=NAMES[side], room=rnd(d + far))
            return False
        left = np.array([-u[1], u[0]])
        off = float(left @ (r - p))  # 지금 옆 자리 그대로
        q = p + u * (float(u @ (r - p)) + d) + left * off
        goal = (float(q[0]), float(q[1]), float(np.arctan2(u[1], u[0])))
        gears = forward(odom, goal, cp)
        if not gears or body_hits(gears, self.points, self.op):
            self.record('peek_way', side=NAMES[side], reason='no straight way')
            return False
        self.fstep, self.fside, self.fdwell = 'peek', side, side
        self.drive(self.state, 'peek_dwell', gears, self.to_map(goal), cp)
        return True
