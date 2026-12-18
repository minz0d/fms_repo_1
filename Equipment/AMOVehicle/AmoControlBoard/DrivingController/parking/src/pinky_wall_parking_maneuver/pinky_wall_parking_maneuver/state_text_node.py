"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/state_text_node.py

주행 상태를 rviz 글자로 (ROS 2 노드)

역할: 탐색·주차 노드의 상태 글자 토픽 (slot_search/state, slot_parallel/state) 을 받아, rviz 에서 로봇 위에 뜨는
      글자 마커 (visualization_msgs/Marker TEXT_VIEW_FACING) 로 낸다. 주행에는 관여하지 않음 (보기 전용).
- 구독: slot_search/state, slot_parallel/state (std_msgs/String). 발행: slot_view/state_text
  (Marker)
방법: 두 상태와 마지막으로 바뀐 뒤 지난 초를 "search CRUISE | park DRIVE (3.2 s)" 처럼 한 줄로, frame
      base_footprint 위 height m 에 띄움. 0.5 초마다 다시 보냄 (rviz 를 나중에 켜도 보이게). 상태가 바뀌면 바로 보내고
      로그에 한 줄 (터미널에서 바뀐 시각 확인용). rviz 글꼴이 한글을 못 그릴 수 있어 영어 상태 이름 그대로 씀
실행: ros2 run pinky_wall_parking_maneuver state_text_node (rviz 설정 config/real_view.rviz
        가 이 토픽을 표시)
"""

# --- ROS 2 -------------------------------------------------------------------------
import rclpy  # ROS 2 파이썬
from rclpy.node import Node  # 노드 기본 클래스
from std_msgs.msg import String  # 상태
from visualization_msgs.msg import Marker  # 글자 마커


def label(search, park, age):
    """Return the one-line state text shown above the robot."""
    return f'search {search or "-"} | park {park or "-"} ({age:.1f} s)'


class StateTextNode(Node):
    def __init__(self):
        super().__init__('state_text')
        self.p = {
            n: self.declare_parameter(n, v).value
            for n, v in (('frame', 'base_footprint'), ('height', 0.20), ('size', 0.04))
        }
        self.state, self.t_change = (
            {'search': '', 'park': ''},
            self.now(),
        )  # 최신 상태, 바뀐 시각
        self.pub = self.create_publisher(Marker, 'slot_view/state_text', 10)
        self.create_subscription(
            String, 'slot_search/state', lambda m: self.on_state('search', m.data), 10
        )
        self.create_subscription(
            String, 'slot_parallel/state', lambda m: self.on_state('park', m.data), 10
        )
        self.create_timer(0.5, self.publish)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, who, text):
        if text != self.state[who]:
            self.state[who], self.t_change = text, self.now()
            self.get_logger().info(f'{who} {text}')
        self.publish()

    def publish(self):
        m = Marker()
        m.header.frame_id, m.header.stamp = (
            self.p['frame'],
            self.get_clock().now().to_msg(),
        )
        m.ns, m.id, m.type, m.action = 'state', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        m.pose.position.z = self.p['height']
        m.pose.orientation.w = 1.0
        m.scale.z = self.p['size']
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 1.0, 1.0
        m.text = label(
            self.state['search'], self.state['park'], self.now() - self.t_change
        )
        self.pub.publish(m)


def main():
    rclpy.init()
    node = StateTextNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
