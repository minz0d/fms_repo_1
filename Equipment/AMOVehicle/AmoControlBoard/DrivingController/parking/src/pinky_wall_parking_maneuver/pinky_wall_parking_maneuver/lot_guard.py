"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_guard.py

지도 길 앞 감시 (라이다)

역할: lot_drive_node 의 LotDriveNode 가 상속 (파일 200 줄 규칙으로 나눔). 이 노드가 지도 길 (ENTER, UTURN,
      TO_EXIT) 을 달리는 동안 스캔을 찍힌 시각 자세로 점으로 바꿔, 차체 앞 guard_gap 안에 물체가 있으면
      LotDrive.block(글) (멈춰 기다림), 없으면 block(None) (다시 감).
      탐색 노드의 앞 감시 (search_core.scan -> search_guard.guard_hit) 와 같은 함수·값: guard_gap
      (search_params), 앞 구역 폭 = 차체 반폭 + 장애물 여유 (ObsParams.margin). 칸 쪽 옆 감시는 없음
      (side 0, 지도 길은 칸 밖).
- 구독 : scan (LaserScan), tf (라이다 장착 위치)
- 파라미터: laser_yaw_offset_deg, near_correction (탐색 노드와 같은 값, launch 가 넘김), guard_gap
  (0 = 끔)
실행: 라이브러리 (lot_drive_node)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from collections import deque  # odom 기록

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from pinky_wall_parking_perception.line_extraction import (
    REAL_NEAR,  # 실물 근거리 보정표
)
from rclpy.qos import qos_profile_sensor_data  # 센서 QoS
from sensor_msgs.msg import LaserScan  # 라이다
from tf2_ros import (
    Buffer,  # tf 버퍼
    TransformListener,  # tf 수신
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_base import DRIVES  # 지도 길 상태
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 크기, 여유
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    pose_at,  # 찍힌 시각의 odom
    scan_points,  # 스캔 -> 점
    stamp,  # 메시지 시각
)
from pinky_wall_parking_maneuver.ros_helpers import lidar_mount  # 라이다 장착 자세
from pinky_wall_parking_maneuver.search_guard import guard_hit  # 앞 물체 판정
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # guard_gap 기본값

GUARD = (
    ('laser_yaw_offset_deg', 0.0),
    ('near_correction', False),
    ('guard_gap', DEFAULTS['guard_gap']),
)


class LotGuard:
    """Front lidar guard of the map drives (mixin for LotDriveNode, uses its odom,
    drive and flush).
    """

    def setup_guard(self):
        self.g = {n: self.declare_parameter(n, v).value for n, v in GUARD}
        self.op, self.lidar = ObsParams(), None
        self.hist = deque(maxlen=600)  # odom 기록 약 20 s (30 Hz), on_odom 이 채움
        self.buf = Buffer()  # tf (라이다 장착 위치)
        self.tfl = TransformListener(self.buf, self)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )

    def on_scan(self, msg):
        if self.odom is None or self.drive.state not in DRIVES:
            return
        self.lidar = self.lidar or lidar_mount(
            self.buf, msg.header.frame_id, self.g['laser_yaw_offset_deg']
        )
        if self.lidar is None or self.g['guard_gap'] <= 0:
            return
        robot = pose_at(self.hist, stamp(msg), self.odom)  # 스캔 시각 자세
        near = REAL_NEAR if self.g['near_correction'] else None
        pts = scan_points(msg, compose(robot, self.lidar), near)
        self.drive.block(
            guard_hit(
                pts, robot, self.op, 0, self.g['guard_gap'], side_gap=self.op.margin
            )
        )
        self.flush()
