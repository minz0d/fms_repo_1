"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_base.py

주차장 주행 순서의 바탕 (좌표, 판단 기록, 지도 길 따라가기 시작)

역할: LotDrive (lot_drive.py) 가 상속하는 부분. 지도 좌표 <-> odom, 판단 기록 (학습 데이터) 쌓기, 경로를 받아
      지도 길 구간을 시작 (drive), 3b 탐색 길 경로 (search_path). (lot_drive.py 에서 나눔, 파일 200 줄
      규칙) ROS 미사용.
실행: 라이브러리 (lot_drive)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 회전 반경, 점 간격
    PathFollower,  # 경로 추종
)
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 탐색 목표 옆 거리
from pinky_wall_parking_maneuver.lot_perp import search_line  # 3b 탐색 길
from pinky_wall_parking_maneuver.lot_route import length  # 경로 길이
from pinky_wall_parking_maneuver.lot_rows import (
    pick_row,  # 차로의 줄 고르기
    plan_rows,  # 줄 순서 -> 차로 묶음
)
from pinky_wall_parking_maneuver.lot_seen import LotSeen  # 본 선으로 바로잡기
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 속도
from pinky_wall_parking_maneuver.slot_skip import (
    NO_PATH,  # 주차 노드 계획 실패
    LotSkip,  # 다른 칸 찾기
)

PARK_TYPES = ('parallel', 'front', 'rear')  # 평행 / 직각 전방·후방 (3 단계)
DRIVES = ('ENTER', 'UTURN', 'TO_EXIT', 'PERP_SEARCH')  # 이 노드가 지도 길을 달리는 상태
SEARCH_NODE = 'perp_search'  # 3b 탐색 노드 (줄 선택 룰이면 줄마다 perp_search_<줄>)


def rnd(v, k=4):
    return round(float(v), k)


class LotBase(LotSeen, LotSkip):
    """Parking-lot drive sequence base. lot = lot_map.Lot, park_type, lead_max (m), cp =
    CarParams, row = row name (PAR, or N / M / P for front / rear), search = 3b (find
    the perpendicular slot with perp_search; start = where the route reaches the row
    lane, lot_perp.search_line).
    """

    def __init__(
        self, lot, park_type, lead_max, cp=None, row='PAR', search=False, rows=()
    ):
        if park_type not in PARK_TYPES:
            raise ValueError(f'park_type must be one of {PARK_TYPES}: {park_type}')
        self.lot, self.lead_max, self.cp = lot, lead_max, cp or CarParams()
        self.plan = plan_rows(lot, rows) if rows else None  # 줄 선택 룰 (lot_rows)
        self.perp_type = park_type  # 직각 줄 진입 (front / rear)
        if self.plan and park_type == 'parallel' and set(rows) & set(lot.perp):
            raise ValueError('rows with a perpendicular row: park_type front or rear')
        if not self.plan and row not in (
            lot.rows if park_type == 'parallel' else lot.perp
        ):
            raise ValueError(f'row {row} is not a {park_type} row')
        self.offset = LaneKeep(0.0, 0.0).offset  # 탐색이 맞추는 선 옆 거리 (같은 값)
        self.cruise = DEFAULTS['cruise_v']  # 탐색 속도 (평행 탐색과 같음)
        self.set_row(rows[0] if self.plan else row, search)
        self.start = self.line[0] if self.search and not self.plan else lot.start
        self.state, self.odom0, self.follow = 'IDLE', None, None
        self.route, self.blocked = [], None  # 남은 U 턴 화살표, 앞 물체 (글)
        # 기록·서비스 호출 (노드가 꺼냄)
        self.t = 0.0
        self.pose = None
        self.records = []
        self.calls = []
        self.frames = []  # (탐색 노드, 탐색 기준 자세 odom): 노드가 호출 전에 보냄

    def set_row(self, row, search=True):
        """Make row the row in use: park type, 3b search line (perpendicular rows; with
        the row rule always searched), search service name.
        """
        perp = row in self.lot.perp
        self.row, self.park_type = row, self.perp_type if perp else 'parallel'
        self.search = perp and (bool(search) or self.plan is not None)  # 3b 칸 찾기
        self.line = (  # 탐색 길 (출발, 끝, 출구 차로), 입구에서 offset
            search_line(self.lot, self.lot.perp[row], self.offset)
            if self.search
            else None
        )
        self.keep = None  # 3b: 본 칸 입구 선 따라가기 (LaneKeep, odom 좌표)
        self.seen = []  # 평행 탐색이 본 차선 쪽 선 끝점들 (odom 좌표)
        self.join = None  # 탐색 선에 올라서는 자세 (지도): U 턴 구간 끝 / search_path
        self.asked = False  # 3b: 길 끝에서 탐색 노드에 줄 끝을 알렸음
        named = self.plan is not None  # 줄마다 탐색 노드 (서비스·토픽 앞 이름)
        self.search_node = f'{SEARCH_NODE}_{row}' if named else SEARCH_NODE

    # --- 좌표 ---------------------------------------------------------------------
    def to_map(self, odom):
        """Map pose of the robot: the anchor (map start at begin(), or the pose set by
        LotSeen.anchor) composed with the odom change since then.
        """
        return compose(self.start, relative(self.odom0, odom))

    def to_odom(self, pose):
        """Odom pose of a map pose."""
        return compose(self.odom0, relative(self.start, pose))

    # --- 기록 ---------------------------------------------------------------------
    def go(self, state, event, **extra):
        self.state = state
        self.record(event, **extra)

    def record(self, event, **extra):
        p = self.pose or self.start
        self.records.append(
            {
                't': rnd(self.t, 3),
                'event': event,
                'state': self.state,
                'park_type': self.park_type,
                'pose': [rnd(p[0]), rnd(p[1]), rnd(p[2])],
                **extra,
            }
        )

    def block(self, text):
        """Front guard from the node: text = object ahead (stop), None = clear."""
        if self.state in DRIVES and bool(text) != bool(self.blocked):
            self.record('guard_wait' if text else 'guard_clear', reason=text)
        self.blocked = text

    def on_park(self, text):
        """slot_parallel/state or perp_park/state text: DONE -> PARKED, no path -> the
        next slot of the row (slot_skip), other FAIL / STOP ... -> FAIL.
        """
        if self.state not in ('PAR_PARK', 'PERP_PARK'):
            return
        if text == 'DONE':
            self.go('PARKED', 'parked')
        elif text.startswith(NO_PATH):  # 칸 앞에서 계획 실패: 같은 줄 다른 칸
            self.next_slot(text)
        elif text.startswith(('FAIL', 'STOP')):
            self.go('FAIL', 'fail', reason=f'{self.state}: {text}')

    def drive(self, state, event, gears, goal, cp=None, **extra):
        """Start following gears to goal (map) in state (cp: follow parameters, None =
        self.cp), or FAIL if gears is None.
        """
        if gears is None:
            return self.go('FAIL', 'fail', reason=f'{event}: no forward path')
        self.follow = PathFollower(gears, cp or self.cp)
        self.go(
            state,
            event,
            goal=[rnd(v) for v in goal],
            gears=len(gears),
            length=rnd(length(gears)),
            **extra,
        )

    def choose(self, names, look):
        """Pick the row of this lane (lot_rows.pick_row), make it the row in use and
        return the decision record.
        """
        rec = pick_row(names, look)
        self.set_row(rec['choice'])
        return rec
