"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/parallel_state.py

주차 단계 알리기와 정지

역할: 단계 바꾸기 (set_phase, 주행 단계면 경로 표시), 멈추고 이유 알리기 (stop), 정지 명령 여러 번 (halt).
      (slot_parallel_node.py 의 SlotParallelNode 가 상속, 파일 200 줄 규칙)
"""

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from geometry_msgs.msg import Twist  # 속도 명령
from std_msgs.msg import String  # 상태

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.ros_helpers import path_msg  # 경로 메시지


class ParallelState:
    """Phase reports and stopping of the parking node (mixin for SlotParallelNode, uses
    its attributes).
    """

    def set_phase(self, phase):
        if phase in ('DRIVE', 'ALIGN'):  # 따라갈 경로 표시
            self.path_pub.publish(
                path_msg(self.gears, 'odom', self.get_clock().now().to_msg())
            )
        self.phase = phase
        self.state_pub.publish(String(data=phase))
        name = self.get_name().replace('_', ' ')  # slot parallel / perp park
        self.get_logger().info(f'{name} {phase}')

    def stop(self, reason):
        self.halt(), self.set_phase(reason)

    def halt(self):
        for _ in range(10):
            self.cmd_pub.publish(Twist())
