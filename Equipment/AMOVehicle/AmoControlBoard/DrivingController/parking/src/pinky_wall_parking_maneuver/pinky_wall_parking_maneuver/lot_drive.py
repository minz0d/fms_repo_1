"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive.py

주차장 주행 순서 (상태 기계) 계산

역할: 입구에서 출발해 주차 또는 출구까지 무엇을 언제 할지 정한다 (lot_drive_node 가 ROS 입출력). ROS 미사용.
      상태 이름·전이는 board/lot_v23_diagrams/lot_drive_fsm.yaml 표와 같음. 지금 (2 단계) 은 평행 주차 길:
      IDLE -> ENTER (입구 차로에서 평행 주차 차로로 차선 바꿈, 지도 길) -> PAR_SEARCH (slot_search 가 칸 찾기)
      -> PAR_PARK (slot_parallel 이 주차) -> PARKED. 칸이 다 차면 (탐색 END) -> UTURN (U 턴 화살표를
      차례로 따라감) -> TO_EXIT (출구 화살표 머리까지) -> EXITED. 지도에 U 턴·출구가 없으면 PAR_FULL
      에서 멈춤.
      직각 (park_type front / rear, 3a) = IDLE -> PERP_PARK (perp_park 이 지도 정답 칸에 주차) ->
      PARKED. 3b (search) = IDLE -> PERP_SEARCH (줄 앞 차로를 탐색 속도로 지도 길 주행, perp_search 가
      칸 확정) -> PERP_PARK -> PARKED. 길 끝에서는 탐색 노드에 알리고 서서 답을 기다림 (확정 중이던 칸은
      마저 봄): END 면 출구 차로는 EXITED, 아니면 UTURN -> TO_EXIT.
      차로 가운데 주행 (use_center) 을 켜면 입구 차로와 U 턴 뒤 차로의 줄을 달리며 라이다로 고름
      (lot_center, lot_lower).
      화살표로 고치기 (use_arrows) 를 켜면 출발 뒤 먼저 입구 화살표 쪽으로 곧게 가며 (ENTER, arrow_wait) 그
      화살표로 지도 자세를 고친 다음 위 순서를 시작 (lot_arrow). U 턴 꺾음 화살표로도 꺾기 전에 고침
      (lot_arrow_turn).
      어디서든 자식 노드 실패 = FAIL. 지도 길 (ENTER, UTURN, TO_EXIT) 은 이 노드가 달리고, 앞에 물체가
      있다고 노드가 알리면 (blocked) 멈췄다가 비켜지면 다시 감
방법: docs/lot_drive.md, 길 계산은 lot_route.
실행: 라이브러리 (lot_drive_node, test_lot_drive)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_arrow import LotArrow  # 본 바닥 화살표
from pinky_wall_parking_maneuver.lot_arrow_turn import LotArrowTurn  # 꺾기 전 고치기
from pinky_wall_parking_maneuver.lot_base import (
    DRIVES,  # 지도 길 상태
    LotBase,  # 좌표, 기록, 구간 시작
    rnd,  # 기록용 반올림
)
from pinky_wall_parking_maneuver.lot_center import LotCenter  # 차로 가운데 주행
from pinky_wall_parking_maneuver.lot_free import LotFree  # 화살표만 보고 한 바퀴
from pinky_wall_parking_maneuver.lot_free_park import LotFreePark  # 찾은 줄 주차
from pinky_wall_parking_maneuver.lot_gentle import gentle  # 가장 완만한 줄 옮김
from pinky_wall_parking_maneuver.lot_lower import LotLower  # U 턴 뒤 차로 고르기
from pinky_wall_parking_maneuver.lot_route import (
    exit_goal,  # 출구 자세
    forward,  # 전진만 경로
    lane_change,  # 평행 주차 차로로
)
from pinky_wall_parking_maneuver.lot_uturn import LotUturn  # 줄 끝 -> U 턴 화살표

SEARCHES = {'PAR_SEARCH': 'PAR_PARK', 'PERP_SEARCH': 'PERP_PARK'}  # 탐색 -> 주차 상태


class LotDrive(
    LotFreePark, LotFree, LotArrow, LotArrowTurn, LotCenter, LotLower, LotUturn, LotBase
):
    """Parking-lot drive sequence (state machine inputs)."""

    # --- 입력 ---------------------------------------------------------------------
    def begin(self, odom, t, look=None):
        """Start at the map start pose (robot placed at the lot entrance). Return False
        unless IDLE (once per run). look = RowLook.free of the row name (row rule).
        """
        if self.state != 'IDLE':  # 다시 시작 = 노드 재시작 (출발 자리)
            return False
        self.t, self.odom0 = t, odom
        self.pose = self.to_map(odom)
        if self.free_begin(odom):  # 화살표만 보고 한 바퀴 (lot_free)
            return True
        if not self.wait_arrow(odom, look):  # 입구 화살표를 보고 고친 뒤에 출발
            self.depart(odom, look)
        return True

    def depart(self, odom, look=None):
        """Choose the row of the entry lane and start toward it from where the robot
        is now (begin(), or once the entry arrow fixed the map pose: lot_arrow).
        """
        names = self.plan.pop(0) if self.plan else [self.row]  # 입구 차로의 줄
        if not names:  # 볼 줄이 U 턴 뒤에만 있음
            self.line = None  # 아직 그 줄 차로가 아님 (U 턴부터)
            self.record('start', rule='no row on the entry lane')
            return self.after_row('no row on the entry lane', odom)
        if self.eye is not None and self.center_start(odom, names):
            return None  # 차로 가운데를 달리며 줄 고르기 (lot_center)
        self.record(
            'start',
            decision=self.choose(names, look)
            if self.plan is not None
            else {
                'name': 'row',
                'options': sorted(self.lot.rows) + sorted(self.lot.perp),
                'choice': self.row,
                'rule': f'park_type {self.park_type}',
            },
        )
        if self.search:  # 3b: 줄 앞 차로를 탐색 속도로 끝까지, perp_search 가 칸 찾기
            return self.start_search(odom)
        if self.park_type != 'parallel':  # 3a: 차로에서 출발, 정답 칸
            self.calls.append('perp_park/start')
            return self.go(
                'PERP_PARK', 'park_start', rule='3a: slot from the map (truth)'
            )
        self.lane_enter(odom)

    def lane_enter(self, odom, at=None):
        """Start the lane change onto the parallel row search start (ENTER), before
        the divider at station at (None = the first, lot_center: the picked slot).
        """
        gears, lead, goal = lane_change(
            odom,
            self.pose,
            self.to_odom,
            self.lot.rows[self.row],
            self.offset,
            self.lead_max,
            self.cp,
            at,
        )
        if gears:  # 닿는 목표 = 가장 완만한 길로 (lot_gentle)
            gears = gentle(odom, self.to_odom(goal), self.cp)
        self.drive('ENTER', 'enter', gears, goal or self.pose, lead=rnd(lead))

    def step(self, odom, t):
        """Return (v, w) for this control tick, or None when another node drives (or
        stopped).
        """
        self.t, self.pose = t, self.to_map(odom) if self.odom0 is not None else None
        if self.state not in DRIVES:
            return None
        if self.blocked:  # 앞 물체: 멈춰 기다림
            return 0.0, 0.0
        keep = self.state == 'PERP_SEARCH' and self.keep and self.joined(odom)
        v, w = (self.keep_step(odom) or (0.0, 0.0)) if keep else self.follow.step(odom)
        v, w = self.slow_cmd(odom, v, w)  # 화살표 한 바퀴: 화살표 보는 중 느리게
        if self.free_step(odom) or self.park_step(odom):  # 화살표 한 바퀴 / 찾은 줄
            return 0.0, 0.0
        if self.wait_done(odom):  # 입구 화살표로 고쳤거나 못 본 채 구간 끝: 이제 출발
            return 0.0, 0.0
        if self.turn_step(odom):  # 꺾음 화살표로 고쳤거나 못 본 채 다가가기 끝: 꺾음
            return 0.0, 0.0
        if self.lane is not None and self.center_step(odom):  # 줄로 옮김 / 차로 끝
            return 0.0, 0.0
        if v or not (keep or self.follow.done):
            return v, w
        if self.state == 'ENTER':
            self.calls.append('slot_search/start')  # 노드가 서비스 호출
            self.go('PAR_SEARCH', 'search_start')
        elif self.state == 'PERP_SEARCH':  # 길 끝: 탐색 노드에 알리고 서서 답을 기다림
            if not self.asked:  # 확정 중이면 마저 보고 DONE, 아니면 END (on_search)
                self.asked = True
                self.calls.append(f'{self.search_node}/stop')
        elif self.route:  # 다음 U 턴 화살표
            self.next_leg(odom)
        elif self.state == 'UTURN':
            self.drive(
                'TO_EXIT',
                'to_exit',
                forward(odom, self.to_odom(exit_goal(self.lot.out)), self.cp),
                exit_goal(self.lot.out),
            )
        else:
            self.go('EXITED', 'exited', reason='row full')
        return 0.0, 0.0

    def on_search(self, rec, odom=None, row=None):
        """slot_search/debug or perp_search/debug record (dict; row = the row of the
        perp_search node, None = not told): DONE -> PAR_PARK / PERP_PARK, END (no free
        slot) -> UTURN (PAR_FULL if the map has no way out), FAIL -> FAIL. The search
        node alone ends a row (parallel: the lane line ends, perpendicular: told at
        the end of the map road), after any slot it was confirming (confirm_run.Hold).
        """
        if row not in (None, self.row):  # 다른 줄 탐색 노드의 기록
            return
        if self.state == 'PERP_SEARCH' and rec.get('entrance') and odom is not None:
            self.keep_entrance(rec['entrance'], odom)  # 본 칸 입구 선으로 바로잡기
        if self.state == 'PAR_SEARCH':
            self.see_lane(rec, odom)  # 차선 쪽 선 기억 (끝나면 지도 자세 맞춤)
        if rec.get('event') == 'DONE' and self.state in SEARCHES:
            self.route = []
            return self.go(
                SEARCHES[self.state],
                'slot_found',
                goal=rec.get('goal'),
                decision={
                    'name': 'park',
                    'options': ['park', 'continue'],
                    'choice': 'park',
                    'rule': f'{self.state} confirmed (pick)',
                },
            )
        if self.state not in SEARCHES or rec.get('event') not in ('END', 'FAIL'):
            return
        reason = rec.get('end') or ''
        if rec['event'] == 'FAIL':
            return self.go('FAIL', 'fail', reason=f'{self.state}: {reason}')
        self.after_row(reason, odom)
