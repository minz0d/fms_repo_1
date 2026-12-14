"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/parallel_inputs.py

주차 노드 입력 (odom, 스캔, 시작, 탐색 칸)

역할: odom 받기 (on_odom), 스캔 -> 안전 정지 점과 관측 중 물체 격자 (on_scan), 시작 요청 (on_start), 탐색이 넘긴 칸으로
      시작 (on_goal). (slot_parallel_node.py 의 SlotParallelNode 가 상속, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from pinky_wall_parking_perception.line_extraction import (
    REAL_NEAR,  # 실물 근거리 보정표
)
from std_srvs.srv import Trigger  # 시작 요청

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.occupancy import LidarView  # 물체 격자 (모양 무관)
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    scan_points,  # 스캔 점
    yaw_of,  # 쿼터니언 -> yaw
)
from pinky_wall_parking_maneuver.ros_helpers import lidar_mount  # 라이다 장착 자세
from pinky_wall_parking_maneuver.slot_parallel import Slot  # 칸


class ParallelInputs:
    """Input callbacks of the parking node (mixin for SlotParallelNode, uses its
    attributes).
    """

    def on_odom(self, msg):
        q = msg.pose.pose
        self.odom, self.odom_t = (
            (q.position.x, q.position.y, yaw_of(q.orientation)),
            self.now(),
        )

    def on_scan(self, msg):
        if self.odom is None:
            return
        self.lidar = self.lidar or lidar_mount(
            self.buf, msg.header.frame_id, self.p['laser_yaw_offset_deg']
        )
        if self.lidar is None:
            return
        self.pts = self.guard.update(
            msg, self.lidar, self.odom, self.now()
        )  # 닿을 수 있는 점 (odom, 자기 몸 제외)
        if self.phase == 'OBSERVE':  # 스캔 점 (odom) -> 물체 격자
            sensor = compose(self.odom, self.lidar)  # 라이다 odom 자세
            pts = scan_points(
                msg, sensor, REAL_NEAR if self.p['near_correction'] else None
            )
            self.view.update(pts, sensor[:2])  # 모양 무관 물체 격자

    def on_start(self, request, response, goal_t=None):
        if self.odom is None or self.phase in (
            'OBSERVE',
            'PLAN',
            'READY',
            'DRIVE',
            'ALIGN',
        ):
            response.success = False
            response.message = f'busy or no odom ({self.phase})'
            return response
        self.t0, self.aligns, self.intr, self.guard.paused = self.now(), 0, 0.0, None
        self.view = LidarView()
        self.sp, self.goal_t = self.sp0, goal_t  # goal 시각 (없음 = 실험 칸)
        self.set_phase('OBSERVE')
        response.success, response.message = True, 'started'
        return response

    def on_goal(self, pose, t):
        self.slot = Slot(*pose, self.slot.side)  # 칸 중심·방향 (odom)
        res = self.on_start(
            None, Trigger.Response(), t
        )  # 크기·물체 격자는 같은 시각의 inbox
        self.get_logger().info(
            f'goal ({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.1f} '
            f'deg): {res.message}'
        )
