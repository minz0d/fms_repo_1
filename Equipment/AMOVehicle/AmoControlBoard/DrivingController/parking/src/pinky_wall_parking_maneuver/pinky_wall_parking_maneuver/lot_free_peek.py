"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_free_peek.py

화살표 한 바퀴 (lot_free): 새 차로에 올라서면 좌우로 엿보아 칸 줄 찾기 (2 단계 2a, 기록만)

역할: LotFree 가 상속 (LotDrive 의 속성을 씀). ROS 미사용. 사용자 12-16 결정: 곧은 구간 앞에서 좌우
      엿보기, 2a = 줄 종류·입구·탐색 선을 기록만 (탐색 노드는 안 켬, 주차 안 함).
      차로 가운데에서는 칸 선이 거의 안 보임 (실물 카메라: 화면 옆 반폭 0.3 m 앞 0.156, 평행 차로 선 0.185·
      M 입구 0.23 은 안 보임) -> 옆으로 옮겨 봄.
방법: - 확정 화살표 선에 올라탄 뒤 (꺾음·곧게 고침), 그 선을 처음 달릴 때 한 번: 한쪽 -> 다른 쪽 -> 가운데로
        lot_gentle 의 완만한 S 자 (탐색 속도). 먼저 가는 쪽 = 선에 올라타는 동안 판단이 더 많이 난 쪽 (같으면
        왼쪽). 양쪽을 먼저 한 번씩 옮겨 본 뒤, 아직 확정 전인 쪽이 지금 옮겨 와 있는 쪽이면
        곧게 더 봄 (lot_peek_moves.peek_dwell). 12-16 실물 final_P5_x2_1: 첫 쪽 M (7 칸 참,
        선 끝 안 보임) 에 먼저 머물다 길이를 다 써 반대쪽 빈 P5 를 못 봄 -> 사용자 승인
        "순서 바꾸기".
        한 번 옮기는 앞 거리 = 믿을 거리 far (옮겨 갈 바닥을 미리 본 거리 안), 옆 폭 a = reach (far 에서
        화면 옆 끝) - offset (탐색 선 옆 거리 = 몸 반폭 + 여유 + 선 반폭): 몸 끝이 이미 본 바닥 끝까지만
        감 (실물 0.186 - 0.07 = 약 0.116 m). 한쪽 -> 다른 쪽은 2a 를 far 안에 옮겨야 하므로 a 는 계획기
        (gentle) 가 far 안에 옮길 수 있는 가장 큰 옆 폭의 반을 넘지 않음. 남은 길 (라이다 빈 거리, 안전
        한도) 이 3 far 보다 짧으면 안 함 (기록 peek_skip). 옮긴 뒤에도 far 가 남을 때만 옮김 (끝 화살표를
        곧은 길에서 볼 거리, 출구 화살표가 출구 머리 앞에 있음), 아니면 바로 곧은 구간. 옆으로 옮긴 채
        끝나면 먼저 계획기가 닿는 가장 가까운 선 자리로 완만하게 돌아옴 (peek_back)
      - 엿보는 동안과 그 뒤 곧은 구간에서 바닥 선 (화살표 노드의 lines) 을 쪽마다 모아 확정 (free_rows):
        기록 free_row (쪽, 종류, 입구 옆 거리, 탐색 선 옆 거리 = 입구 - offset, 입구 지도 자리 = 비교용,
        그쪽 물체 수). 옮기는 도중에 확정돼도 그 옮김은 끝까지 감 (S 자 중간에 멈추면 몸이 비스듬해 다음
        옮김을 far 안에 못 짬, 가짜 한 바퀴에서 확인)
      - 끝 (가운데로 돌아옴) = 기록 peek_end, 이어서 지금처럼 곧은 구간 (lot_free.free_leg)
실행: 라이브러리 (lot_free, test_free_peek)
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.free_rows import (
    row_fix,  # 직각 -> 평행 바로잡기
    row_found,  # 확정
    row_marks,  # 한 장의 줄 판단
    row_objects,  # 그쪽 물체 수
)
from pinky_wall_parking_maneuver.lot_arrow import gates, known_arrows  # 짝 각
from pinky_wall_parking_maneuver.lot_base import rnd  # 기록 반올림
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 완만한 옆 옮김
from pinky_wall_parking_maneuver.lot_peek_moves import (
    DWELL,  # 옮긴 자리에서 곧게 더 보기
    MOVE,  # 옆으로 옮기기
    NAMES,  # 쪽 이름
    LotPeekMoves,  # 엿보기 움직임
)


class LotFreePeek(LotPeekMoves):
    """Peek left and right for the parking rows (mixin of LotFree)."""

    fpeek = None  # (far 앞 거리 m, reach 화면 옆 끝 m), None = 끔
    fline = None  # 따라가는 선 (lot_free)
    fpeeked = None  # 엿본 선 (self.fline 그 자체)
    fmoves, fside = (), 0  # 남은 옮김 [(옆 m, 쪽, MOVE | DWELL)], 지금 옮기는 쪽
    fpre, fpre_line = {}, None  # 새 선에 올라타는 동안 쪽마다 판단이 난 장 수, 그 선
    frows, ffound = None, None  # 쪽 -> 모은 판단 / 확정 (종류, 입구 옆 거리)
    ffirst, flook = (
        {},
        0.0,
    )  # 쪽 -> 처음 판단 난 자세 / 후진해 다시 볼 길이 (lot_free_back)

    def use_peek(self, far, reach):
        self.fpeek = (float(far), float(reach))

    def peek_shift(self):
        """Return the side shift a: the view edge beyond the body (reach - offset), at
        most half the largest side step the gentle planner makes within far (the left
        to right move shifts 2a).
        """
        far, reach = self.fpeek
        cp, lo, hi = self.free_slow(), 0.0, 2.0 * reach
        while hi - lo > cp.step:
            mid = (lo + hi) / 2.0
            if gentle((0.0, 0.0, 0.0), (far, mid, 0.0), cp):
                lo = mid
            else:
                hi = mid
        return min(reach - self.offset, lo / 2.0)

    def peek_step(self, odom):
        """Start the next peek move after a join or peek move ended. Return True if
        one drives now (False = go on along the line).
        """
        if self.fpeek is None or self.fline is None:
            return False
        self.fdwell = 0  # 곧게 더 보기는 이 움직임에서 끝
        if self.fstep == 'peek' and self.park_try(odom):  # 찾은 줄 탐색 (lot_free_park)
            return True
        if self.fpeeked is not self.fline:  # 새 차로: 엿보기 시작
            self.fpeeked, self.frows, self.ffound = self.fline, {1: [], -1: []}, {}
            self.ffirst = {}
            room, far, a = self.peek_room(odom), self.fpeek[0], self.peek_shift()
            if a <= 0.0 or room < 3 * far:
                self.record('peek_skip', room=rnd(min(room, 9.0)), shift=rnd(a))
                self.frows = None  # 엿보지 않는 선에서는 줄을 안 찾음 (화살표 머리 선을 줄로 읽음)
                return False
            first = max((1, -1), key=lambda k: self.fpre.get(k, 0))  # 이미 보인 쪽 먼저
            self.fmoves = [(a * k, k, MOVE) for k in (first, -first)]  # 양쪽 먼저
            self.fmoves += [(a * k, k, DWELL) for k in (-first, first)]  # 남은 쪽 더
            self.fmoves.append((0.0, 0, MOVE))
            self.record('peek_start', shift=rnd(a), room=rnd(min(room, 9.0)))
            self.record('peek_order', first=NAMES[first], seen=dict(self.fpre))
        while self.fmoves:
            off, side, kind = self.fmoves.pop(0)
            if side and side in self.ffound:
                continue  # 이미 찾은 쪽
            if kind == DWELL:
                reach, self.flook = self.flook, 0.0
                if side == self.fside and self.peek_dwell(odom, side, reach):
                    return True  # 지금 옮겨 와 있는 쪽만 곧게 더 봄
                continue
            if self.peek_room(odom) < 2 * self.fpeek[0]:
                # 옮긴 뒤 끝 화살표를 볼 거리 (far) 가 안 남음: 옮김은 끝, 더 보기만
                self.fmoves = [m for m in self.fmoves if m[2] == DWELL]
                continue
            if self.peek_move(odom, off, side):
                return True
            self.fmoves = [
                m for m in self.fmoves if m[1:] != (side, DWELL)
            ]  # 못 옮긴 쪽
        self.fmoves = ()
        if self.fstep == 'peek' and self.look_back(
            odom
        ):  # 못 정한 쪽 다시 (lot_free_back)
            return True
        if self.fstep == 'peek' and self.peek_back(odom):
            return True
        if self.fstep == 'peek':
            self.record('peek_end', **self.peek_rows())
        self.fside = 0
        return False

    def see_lines(self, segs, robot):
        """Floor lines of one image (odom) at odom pose robot: gather the rows beside
        the line in use while peeking or on its straight.
        """
        if self.fpeek is None or self.fline is None:
            return
        (p, u), (k, tol) = self.fline, self.free
        marks = row_marks(
            segs, p, u, self.offset, gates(known_arrows(self.lot))[1], tol
        )
        if self.fstep == 'join' and self.fpeeked is not self.fline:  # 새 선 올라타는 중
            self.fpre = {} if self.fpre_line is not self.fline else self.fpre
            self.fpre_line = self.fline
            for side in marks:
                self.fpre[side] = self.fpre.get(side, 0) + 1
            return
        if self.frows is None or self.fpeeked is not self.fline:
            return
        if self.fstep not in (
            'peek',
            'leg',
            'back',
        ):  # back = 줄 끝 후진 (lot_free_park)
            return
        for side, mark in marks.items():
            was = self.ffound.get(side)
            if was and was[0] == 'par':
                continue
            self.frows[side].append(mark)
            self.ffirst.setdefault(side, tuple(map(float, robot)))
            depth = self.op.body_x[1] - self.op.body_x[0]  # 가장 얕은 칸 = 몸 길이
            fix = row_fix(self.frows[side], was, k, tol, depth)  # 몸 길이 안 = 차로 선
            got = fix if was else row_found(self.frows[side], k, tol)
            if got:
                self.ffound[side] = got
                self.row_note(side, got, robot)
                if not was and self.fdwell == side:  # 곧게 더 보던 쪽 확정: 다음 옮김
                    self.fdwell = 0
                    self.peek_step(robot) or self.free_leg(robot, 'free_leg')

    def row_note(self, side, got, robot):
        (p, u), (kind, dist) = self.fline, got
        left = np.array([-u[1], u[0]])
        at = p + u * float(u @ (np.asarray(robot[:2], float) - p)) + left * side * dist
        self.record(
            'free_row',
            side=NAMES[side],
            kind=kind,
            entrance=rnd(dist),
            search=rnd(dist - self.offset),
            at=[rnd(v) for v in self.to_map((*at, 0.0))[:2]],  # 지도와 비교용
            objects=row_objects(self.points, p, u, robot, side, dist, self.op),
        )

    def peek_rows(self):
        return {
            NAMES[s]: list(self.ffound[s]) if s in self.ffound else None for s in NAMES
        }
