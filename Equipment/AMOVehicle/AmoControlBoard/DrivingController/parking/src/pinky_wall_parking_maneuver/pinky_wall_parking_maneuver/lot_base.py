"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_base.py

주차장 주행 순서의 바탕 (좌표, 판단 기록, 지도 길 따라가기 시작)

역할: LotDrive (lot_drive.py) 가 상속하는 부분. 지도 좌표 <-> odom, 판단 기록 (학습 데이터) 쌓기, 경로를 받아
      지도 길 구간을 시작 (drive). (lot_drive.py 에서 나눔, 파일 200 줄 규칙) ROS 미사용.
실행: 라이브러리 (lot_drive)
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 회전 반경, 점 간격
    PathFollower,  # 경로 추종
)
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 탐색 목표 옆 거리
from pinky_wall_parking_maneuver.lot_route import length  # 경로 길이
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)

PARK_TYPES = ('parallel', 'front', 'rear')  # 평행 / 직각 전방·후방 (3 단계)
DRIVES = ('ENTER', 'UTURN', 'TO_EXIT')  # 이 노드가 지도 길을 달리는 상태


def rnd(v, k=4):
    return round(float(v), k)


class LotBase:
    """Parking-lot drive sequence base. lot = lot_map.Lot, park_type, lead_max (m), cp =
    CarParams, row = row name (PAR, or N / M / P for front / rear).
    """

    def __init__(self, lot, park_type, lead_max, cp=None, row='PAR'):
        if park_type not in PARK_TYPES:
            raise ValueError(f'park_type must be one of {PARK_TYPES}: {park_type}')
        rows = lot.rows if park_type == 'parallel' else lot.perp  # 평행 / 직각 줄
        if row not in rows:
            raise ValueError(f'row {row} is not a {park_type} row: {sorted(rows)}')
        self.lot, self.park_type, self.lead_max, self.row = (
            lot,
            park_type,
            lead_max,
            row,
        )
        self.cp = cp or CarParams()
        self.offset = LaneKeep(0.0, 0.0).offset  # 탐색이 맞추는 선 옆 거리 (같은 값)
        self.state, self.odom0, self.follow = 'IDLE', None, None
        self.route, self.blocked = [], None  # 남은 U 턴 화살표, 앞 물체 (글)
        # 기록·서비스 호출 (노드가 꺼냄)
        self.t = 0.0
        self.pose = None
        self.records = []
        self.calls = []

    # --- 좌표 ---------------------------------------------------------------------
    def to_map(self, odom):
        """Map pose of the robot: map start composed with the odom change since
        begin().
        """
        return compose(self.lot.start, relative(self.odom0, odom))

    def to_odom(self, pose):
        """Odom pose of a map pose."""
        return compose(self.odom0, relative(self.lot.start, pose))

    # --- 기록 ---------------------------------------------------------------------
    def go(self, state, event, **extra):
        self.state = state
        self.record(event, **extra)

    def record(self, event, **extra):
        p = self.pose or self.lot.start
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

    def drive(self, state, event, gears, goal, **extra):
        """Start following gears to goal (map) in state, or FAIL if gears is None."""
        if gears is None:
            return self.go('FAIL', 'fail', reason=f'{event}: no forward path')
        self.follow = PathFollower(gears, self.cp)
        self.go(
            state,
            event,
            goal=[rnd(v) for v in goal],
            gears=len(gears),
            length=rnd(length(gears)),
            **extra,
        )
