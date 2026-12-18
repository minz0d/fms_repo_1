"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/parked_tf_node.py

세워 둔 핑키 정답 위치 static tf 를 노드 하나로 발행 (ROS 2 노드)

역할: 평가 노드가 읽는 world -> parked_<i> 를 한 번에 발행한다. 전에는 핑키마다 static_transform_publisher
      프로세스를 하나씩 띄웠는데 (주차장 v28 = 24 개), LOCALHOST 탐색 범위에서는 한 PC 의 ROS 프로세스가 32 개
      까지만 서로 찾는다 (rmw_fastrtps maxInitialPeersRange). 그 수를 넘으면 늦게 뜬 노드끼리 토픽이 안
      이어져 (12-11 주차 노드가 odom 을 못 받음, 녹화가 토픽을 못 잡음) 프로세스 수를 핑키 수와 무관하게 함.
- 발행 : /tf_static (world -> parked_<i>, 번호 = 장면 parked 순서)
- 파라미터: poses (x, y, yaw 를 핑키 순서대로 이어 붙인 실수 목록, m / rad, 월드 좌표)
실행: ros2 run pinky_wall_parking_sim parked_tf_node --ros-args -p
        poses:="[0.6, -0.2, 0.0]"
      (보통은 scene_sim.launch.py 가 띄움)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향 -> 사원수

# --- ROS 2 -------------------------------------------------------------------------
import rclpy  # ROS 2 파이썬
from geometry_msgs.msg import TransformStamped  # tf 한 개
from rclpy.executors import ExternalShutdownException  # launch 종료 (SIGINT 처리 후)
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.parameter import Parameter  # 파라미터 종류
from tf2_ros import StaticTransformBroadcaster  # /tf_static 발행

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_sim.scene_world import parked_frames  # 목록 -> (이름, 자세)


class ParkedTfNode(Node):
    def __init__(self):
        super().__init__('parked_tf')
        flat = self.declare_parameter('poses', Parameter.Type.DOUBLE_ARRAY).value
        self.tf = StaticTransformBroadcaster(self)
        out = []
        for name, x, y, yaw in parked_frames(list(flat)):
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = 'world', name
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z = math.sin(yaw / 2.0)
            t.transform.rotation.w = math.cos(yaw / 2.0)
            out.append(t)
        self.tf.sendTransform(out)
        self.get_logger().info(f'parked_tf: {len(out)} parked frames (world)')


def main():
    rclpy.init()
    node = ParkedTfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
