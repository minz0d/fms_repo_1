"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_arrow.py

카메라가 본 바닥 화살표 -> 지도의 어느 화살표인지, 지도 자세가 얼마나 틀렸는지

역할: 주차장 주행 (lot_drive) 의 지도 자세는 출발 자리 + odom 변화라, 손으로 놓은 오차와 바퀴 밀림이 그대로 남는다.
      바닥 화살표는 지도에 자리가 적힌 표지라서, 카메라가 본 화살표 (lot_arrow_node) 를 지도의 화살표와 짝지으면
      지금 믿는 자세의 오차 (앞뒤, 옆, 방향) 가 나온다. 주차선과 달리 머리 끝이 있어 앞뒤도 나옴. ROS 미사용.
      (LotDrive 가 상속하는 부분) 입구에서는 그 오차로 지도 자세를 고친다 (use_arrows 로 켬):
      경로는 계산할 때의 자세 기준이라 달리는 도중에 고치면 남은 경로가 틀어짐 -> 줄로 가는 경로를 계산하기 전에
      입구 화살표 쪽으로 탐색 속도로 곧게 가며 보고, 고친 자리에서 경로를 계산.
방법: 1. 지도 화살표 = 입구, U 턴 (머리 달린 토막), 출구 선 (lot_map.Lot 의 entry, uturn, out).
      2. 본 화살표 (odom 좌표의 꼬리, 머리) 를 지금 믿는 지도 자세로 옮기고, 머리 끝이 가장 가까운 지도 화살표와 짝.
         짝 조건 = 헷갈릴 수 없는 범위: 머리 사이 거리 < 지도 화살표 머리끼리 가장 가까운 거리의 절반,
         방향 차 < 지도 화살표 방향끼리 가장 작은 차의 절반 (v28: 0.33 m, 45 deg). 밖이면 버림 (가짜·먼 오차).
      3. 오차 = 본 화살표가 지도 화살표에서 벗어난 양 (지도 화살표 기준: 앞 +, 왼쪽 +, 반시계 +).
         로봇이 믿는 자세의 오차와 크기는 같고 부호가 반대 (본 것이 앞에 있으면 로봇이 실제로는 뒤에 있음).
      4. 입구에서 고치기: 출발하면 입구 화살표 꼬리 (지도의 원래 출발 자리) 까지 곧게 감. 그 사이 입구 화살표로
         짝지어진 최근 k 장의 머리 오차가 모두 평균에서 tol 안이면 (탐색의 칸 확정과 같은 규칙·같은 값) 확정:
         본 화살표 (평균) 가 지도 화살표에 겹치도록 지도 자세를 통째로 옮기고 돌림 -> 그 자리에서 출발 (depart).
         꼬리까지 확정 못 하면 (꼬리에서는 머리가 카메라 바로 밑이라 더 볼 수 없음) 고치지 않고 출발.
      5. U 턴 꺾음 화살표도 같은 규칙으로 꺾기 전에 고침 (lot_arrow_turn). 출구 화살표는 기록만.
실행: 라이브러리 (lot_drive, test_lot_arrow, test_lot_arrow_fix)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_route import (
    at_speed,  # 탐색 속도 차량 파라미터
    forward,  # 전진만 경로
    heading,  # 화살표 방향
)
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)


def known_arrows(lot):
    """Return {name: line (2, 2) tail -> head} of the arrows on the map."""
    out = {'entry': lot.entry, 'exit': lot.out}
    out.update({f'uturn_{i}': ln for i, ln in enumerate(lot.uturn)})
    return {n: np.asarray(ln, float) for n, ln in out.items() if ln is not None}


def gates(arrows):
    """Return (distance m, angle rad) within which a seen arrow can only be one map
    arrow: half the smallest head spacing and half the smallest direction change.
    """
    lines = list(arrows.values())
    pairs = [(a, b) for i, a in enumerate(lines) for b in lines[i + 1 :]]
    if not pairs:
        return math.inf, math.pi
    turn = [
        abs(math.remainder(heading(a)[1] - heading(b)[1], math.tau)) for a, b in pairs
    ]
    turn = [t for t in turn if t > 1e-6] or [math.tau]
    return min(float(np.linalg.norm(a[1] - b[1])) for a, b in pairs) / 2, min(turn) / 2


def arrow_error(seen, known):
    """Return (ahead m, left m, yaw rad) of the seen arrow (2, 2) off the map arrow
    known (2, 2), in the map arrow's frame, measured at the heads.
    """
    u, yaw = heading(known)
    d = np.asarray(seen[1], float) - known[1]
    turn = math.remainder(heading(np.asarray(seen, float))[1] - yaw, math.tau)
    return float(u @ d), float(-u[1] * d[0] + u[0] * d[1]), turn


def match(seen, arrows):
    """Return (name, error) of the map arrow the seen arrow (2, 2, map frame as
    believed) is, or (None, None) if none is within the gates.
    """
    if not arrows:
        return None, None
    name = min(arrows, key=lambda n: np.linalg.norm(arrows[n][1] - seen[1]))
    err, (far, turn) = arrow_error(seen, arrows[name]), gates(arrows)
    ok = math.hypot(err[0], err[1]) < far and abs(err[2]) < turn
    return (name, err) if ok else (None, None)


def settled(hits, k, tol):
    """Return the mean error (ahead m, left m, yaw rad) of the last k hits if there
    are k and every head lies within tol of their mean (same arrow seen k times), else
    None.
    """
    last = np.asarray(hits[-k:], float)
    mean = last.mean(0) if len(last) else None
    if len(last) < k or np.hypot(*(last[:, :2] - mean[:2]).T).max() > tol:
        return None
    return tuple(float(v) for v in mean)


def refit(start, known, err):
    """Return the map anchor pose that puts the seen arrow on the map arrow known
    (2, 2): start moved by the rigid motion that takes the arrow seen err (ahead,
    left, yaw) off known back onto it.
    """
    at = (float(known[1][0]), float(known[1][1]), heading(known)[1])  # 지도 머리
    return compose(at, relative(compose(at, err), start))


class LotArrow:
    """Floor arrows seen by the camera (mixin of LotDrive, uses its attributes)."""

    fix = None  # (k, tol): 입구 화살표로 지도 자세 고치기, None = 기록만
    wait = None  # 입구 화살표를 보며 가는 중: (출발 때 받은 look,)
    fixed = False  # 입구 화살표로 고쳤음

    def use_arrows(self, k, tol):
        """Fix the map pose on the entry arrow before leaving the entrance: k frames
        within tol (m) of their mean confirm it (the search confirm rule).
        """
        self.fix, self.hits = (int(k), float(tol)), []

    def wait_arrow(self, odom, look):
        """Start straight to the entry arrow tail at search speed, watching the arrow.
        Return False if not used: switched off, or no way ahead to the tail (start on
        the tail = the head is under the camera).
        """
        if self.fix is None or self.lot.entry is None:
            return False
        tail = np.asarray(self.lot.entry, float)[0]
        goal = (float(tail[0]), float(tail[1]), heading(self.lot.entry)[1])
        slow = at_speed(self.cp, self.cruise)
        gears = forward(odom, self.to_odom(goal), slow)
        if not gears:
            return False
        self.wait = (look,)
        self.drive('ENTER', 'arrow_wait', gears, goal, slow)
        return True

    def wait_done(self, odom):
        """Return True when the entrance run ended this tick (arrow confirmed, or the
        tail reached without it): the drive departed from here (LotDrive.depart).
        """
        if self.wait is None or not (self.fixed or self.follow.done):
            return False
        (look,), self.wait = self.wait, None
        if not self.fixed:
            self.record('arrow_fix', arrow=None, rule='entry arrow not confirmed')
        self.depart(odom, look)
        return True

    def fix_on(self, name, err):
        """Entry arrow seen err off the map while waiting for it: once settled, move
        the map anchor so that the seen arrow lies on the map arrow; record it.
        """
        self.hits.append(err)
        self.fixed = self.settle_fix(name, self.hits) is not None

    def settle_fix(self, name, hits):
        """If hits of map arrow name settled (k within tol), move the map anchor so
        that the seen arrow lies on it, record arrow_fix and return the mean error;
        else None (also lot_arrow_turn).
        """
        mean = settled(hits, *self.fix)
        if mean is None:
            return None
        self.start = refit(self.start, known_arrows(self.lot)[name], mean)
        self.record(
            'arrow_fix',
            arrow=name,
            rule=f'map pose from the arrow seen {self.fix[0]} times',
            err=[round(mean[0], 4), round(mean[1], 4), round(math.degrees(mean[2]), 2)],
        )
        return mean

    def see_arrow(self, tail, head, odom, t=None, left=None):
        """One arrow seen by the camera, tail and head (x, y) in odom, at the robot
        pose odom (image time t, view left ahead m): record which map arrow it is and
        how far off the believed map pose puts it (event arrow_seen; arrow None = no
        map arrow fits). Return the record.
        """
        if self.odom0 is None:  # 출발 전: 지도 자세 없음
            return None
        seen = np.array([self.to_map((*p, 0.0))[:2] for p in (tail, head)])
        name, err = match(seen, known_arrows(self.lot))
        self.record(
            'arrow_seen',
            arrow=name,
            at=[round(float(v), 4) for v in self.to_map(odom)],  # 본 때 지도 자세
            seen=[[round(float(v), 4) for v in p] for p in seen],
            err=err
            and [round(err[0], 4), round(err[1], 4), round(math.degrees(err[2]), 2)],
        )
        rec = self.records[-1]
        if self.free is not None:  # 화살표만 보고 한 바퀴 (lot_free)
            self.free_on(tail, head, odom, t, left)
        elif self.wait is not None and name == 'entry' and not self.fixed:
            self.fix_on(name, err)
        elif name and name != 'entry':
            self.turn_on(name, err)  # U 턴·출구 화살표로 고치기 (lot_arrow_turn)
        return rec
