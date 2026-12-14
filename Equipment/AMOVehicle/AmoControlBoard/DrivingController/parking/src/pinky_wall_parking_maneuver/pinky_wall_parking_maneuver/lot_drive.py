"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive.py

주차장 주행 순서 (상태 기계) 계산

역할: 입구에서 출발해 주차 또는 출구까지 무엇을 언제 할지 정한다 (lot_drive_node 가 ROS 입출력). ROS 미사용.
      상태 이름·전이는 board/lot_v23_diagrams/lot_drive_fsm.yaml 표와 같음. 지금 (2 단계) 은 평행 주차 길:
      IDLE -> ENTER (입구 차로에서 평행 주차 차로로 차선 바꿈, 지도 길) -> PAR_SEARCH (slot_search 가 칸 찾기)
      -> PAR_PARK (slot_parallel 이 주차) -> PARKED. 칸이 다 차면 (탐색 END) -> UTURN (U 턴 화살표를
      차례로 따라감) -> TO_EXIT (출구 화살표 머리까지) -> EXITED. 지도에 U 턴·출구가 없으면 PAR_FULL
      에서 멈춤.
      직각 (park_type front / rear, 3a) = IDLE -> PERP_PARK (perp_park 이 지도 정답 칸에 주차) ->
      PARKED.
      어디서든 자식 노드 실패 = FAIL. 지도 길 (ENTER, UTURN, TO_EXIT) 은 이 노드가 달리고, 앞에 물체가
      있다고 노드가 알리면 (blocked) 멈췄다가 비켜지면 다시 감
방법: docs/lot_drive.md, 길 계산은 lot_route.
실행: 라이브러리 (lot_drive_node, test_lot_drive)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_base import (
    DRIVES,  # 지도 길 상태
    LotBase,  # 좌표, 기록, 구간 시작
    rnd,  # 기록용 반올림
)
from pinky_wall_parking_maneuver.lot_route import (
    exit_goal,  # 출구 자세
    forward,  # 전진만 경로
    join_line,  # 화살표 선 올라타기
    lane_change,  # 평행 주차 차로로
    legs,  # U 턴 화살표 순서
)


class LotDrive(LotBase):
    """Parking-lot drive sequence (state machine inputs)."""

    # --- 입력 ---------------------------------------------------------------------
    def begin(self, odom, t):
        """Start at the map start pose (robot placed at the lot entrance). Return False
        unless IDLE (once per run).
        """
        if self.state != 'IDLE':  # 다시 시작 = 노드 재시작 (출발 자리)
            return False
        self.t, self.odom0 = t, odom
        self.pose = self.to_map(odom)
        self.record(
            'start',
            decision={
                'name': 'row',
                'options': sorted(self.lot.rows) + sorted(self.lot.perp),
                'choice': self.row,
                'rule': f'park_type {self.park_type}',
            },
        )
        if self.park_type != 'parallel':  # 3a: 차로에서 출발, 정답 칸 (탐색은 3b)
            self.calls.append('perp_park/start')
            self.go('PERP_PARK', 'park_start', rule='3a: slot from the map (truth)')
            return True
        gears, lead, goal = lane_change(
            odom,
            self.pose,
            self.to_odom,
            self.lot.rows['PAR'],
            self.offset,
            self.lead_max,
            self.cp,
        )
        self.drive('ENTER', 'enter', gears, goal or self.pose, lead=rnd(lead))
        return True

    def block(self, text):
        """Front guard from the node: text = object ahead (stop), None = clear."""
        if self.state in DRIVES and bool(text) != bool(self.blocked):
            self.record('guard_wait' if text else 'guard_clear', reason=text)
        self.blocked = text

    def step(self, odom, t):
        """Return (v, w) for this control tick, or None when another node drives (or
        stopped).
        """
        self.t, self.pose = t, self.to_map(odom) if self.odom0 is not None else None
        if self.state not in DRIVES:
            return None
        if self.blocked:  # 앞 물체: 멈춰 기다림
            return 0.0, 0.0
        v, w = self.follow.step(odom)
        if not self.follow.done:
            return v, w
        if self.state == 'ENTER':
            self.calls.append('slot_search/start')  # 노드가 서비스 호출
            self.go('PAR_SEARCH', 'search_start')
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

    def next_leg(self, odom):
        """Drive onto the next U-turn arrow line."""
        line, toward = self.route.pop(0)
        maps = (self.to_odom, self.to_map)
        lanes = [r.lane for r in self.lot.rows.values()]  # 칸 줄 경계 (차체 안 넘음)
        gears, goal = join_line(
            odom, self.to_map(odom), maps, line, toward, self.cp, lanes
        )
        self.drive('UTURN', 'uturn_leg', gears, goal or self.pose, left=len(self.route))

    def on_search(self, rec, odom=None):
        """slot_search/debug record (dict): DONE -> PAR_PARK, END (no free slot) ->
        UTURN (PAR_FULL if the map has no way out), FAIL -> FAIL.
        """
        if self.state != 'PAR_SEARCH' or rec.get('event') not in (
            'DONE',
            'END',
            'FAIL',
        ):
            return
        if rec['event'] == 'DONE':
            return self.go(
                'PAR_PARK',
                'slot_found',
                goal=rec.get('goal'),
                decision={
                    'name': 'park',
                    'options': ['park', 'continue'],
                    'choice': 'park',
                    'rule': 'slot_search confirmed (pick)',
                },
            )
        reason = rec.get('end') or ''
        if rec['event'] == 'FAIL':
            return self.go('FAIL', 'fail', reason=f'slot_search: {reason}')
        self.route, _ = legs(self.lot)
        way = bool(self.route) and odom is not None
        self.go(
            'PAR_FULL',
            'row_full',
            reason=reason,
            decision={
                'name': 'after_row',
                'options': ['uturn', 'stop'],
                'choice': 'uturn' if way else 'stop',
                'rule': 'row full -> map exit route' if way else 'no exit route',
            },
        )
        if way:
            self.next_leg(odom)

    def on_park(self, text):
        """slot_parallel/state or perp_park/state text: DONE -> PARKED, FAIL / STOP ...
        -> FAIL.
        """
        if self.state not in ('PAR_PARK', 'PERP_PARK'):
            return
        if text == 'DONE':
            self.go('PARKED', 'parked')
        elif text.startswith(('FAIL', 'STOP')):
            self.go('FAIL', 'fail', reason=f'{self.state}: {text}')
