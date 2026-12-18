"""src/pinky_wall_parking_sim/pinky_wall_parking_sim/drive_lag_node.py

시뮬 속도 명령에 실물 지연 적용 (ROS 2 노드)

역할: 주행 노드의 속도 명령을 받아 drive_model.DriveLag (고정 지연 + 1 차 지연 + 명령 끊김 정지) 를 거쳐 시뮬 로봇에 보낸다.
      시뮬 로봇은 명령을 거의 바로 따라가 실물에서만 나오는 문제 (방향 전환 지점을 지나침 등) 가 안 보이기 때문.
- 구독 : cmd_in (geometry_msgs/Twist, 주행 노드의 명령)
- 발행 : cmd_out (geometry_msgs/Twist, 시뮬 브리지의 cmd_vel), rate Hz 로 계속
- 파라미터: delay, tau, timeout (config/drive_real_pinky1.yaml), rate (Hz)
- 시각은 노드 시계 (use_sim_time 이면 시뮬 시각). 지연은 모두 명령 쪽에 둠 (실물의 odom 보고 지연과 나누지 않음)
실행: ros2 run pinky_wall_parking_sim drive_lag_node --ros-args --params-file
        config/drive_real_pinky1.yaml
      (보통은 scene_sim.launch.py drive_model:=real_pinky1)
"""

# --- ROS 2 -------------------------------------------------------------------------
import rclpy  # ROS 2 파이썬
from geometry_msgs.msg import Twist  # 속도 명령
from rclpy.executors import ExternalShutdownException  # launch 종료 (SIGINT 처리 후)
from rclpy.node import Node  # 노드 기본 클래스

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_sim.drive_model import DriveLag  # 지연 모델


class DriveLagNode(Node):
    def __init__(self):
        super().__init__('drive_lag')
        base = DriveLag()
        p = {
            n: self.declare_parameter(n, getattr(base, n)).value
            for n in ('delay', 'tau', 'timeout')
        }
        rate = self.declare_parameter('rate', 100.0).value
        self.model = DriveLag(**p)
        self.pub = self.create_publisher(Twist, 'cmd_out', 10)
        self.create_subscription(Twist, 'cmd_in', self.on_cmd, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'drive_lag: delay {p["delay"]} s, tau {p["tau"]} s, timeout '
            f'{p["timeout"]} s, '
            f'{rate:.0f} Hz'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, msg):
        self.model.push(self.now(), msg.linear.x, msg.angular.z)

    def tick(self):
        out = Twist()
        out.linear.x, out.angular.z = self.model.step(self.now())
        self.pub.publish(out)


def main():
    rclpy.init()
    node = DriveLagNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
