"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_search_node.py

직각 칸 탐색 노드 (3b, ROS 2)

역할: lot_drive 가 직각 칸 줄 앞 차로를 지도 길로 천천히 달리는 동안 카메라·라이다로 빈 직각 칸을 찾아 확정하고,
      확정하면 perp_park 에 칸을 넘긴다 (perp_park/goal_*). 이 노드는 cmd_vel 을 내지 않음 (주행·앞 감시·줄 끝
      = lot_drive). 계산은 perp_search_core, 센서 입력은 search_inputs (평행 탐색과 같은 코드).
- 토픽·서비스 이름은 노드 이름으로 시작 (기본 perp_search; 줄 선택 룰은 줄마다 perp_search_<줄> 로 띄움)
- 구독 : odom, scan, camera/image_raw (또는 compressed), perp_search/frame (String JSON
  [x, y, yaw] odom: 다음 탐색의 기준 자세 = 탐색 선. 로봇이 아직 선 방향이 아닐 때 lot_drive 가 보냄)
- 발행 : perp_search/state (String), perp_search/debug (String JSON: 영상마다 후보 수·고른 칸,
  DONE 이면 goal = 학습 데이터), perp_park/goal_size, goal_occ, goal (slot_goal)
- 서비스: perp_search/start (Trigger, 탐색 출발 = 받은 기준 자세, 없으면 지금 odom·지금 방향),
  perp_search/stop (Trigger, 줄 끝: 탐색을 END 로 끝냄. 칸을 확정하는 중이면 마저 보고
    DONE / END (confirm_run.Hold). 탐색 중이 아니면 실패로 답함)
- 파라미터: image_topic, compressed, image_period, min_scans, laser_yaw_offset_deg,
  near_correction, slot_depth, slot_width (표준 직각 칸), slot_side (+1 진행 오른쪽 /
  -1 왼쪽), confirm_k, confirm_tol, camera_file
실행: lot_sim.launch.py (park_type front / rear, perp_search:=true) 가 띄움
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록
from collections import deque  # odom 기록

# --- ROS 2 -------------------------------------------------------------------------
from cv_bridge import CvBridge  # 영상 변환
from nav_msgs.msg import Odometry  # odom
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import String  # 상태, 기록
from std_srvs.srv import Trigger  # 시작
from tf2_ros import Buffer, TransformListener  # 라이다 장착 자세

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 허용 값
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 내 차체
from pinky_wall_parking_maneuver.perp_search_core import PerpSearchCore
from pinky_wall_parking_maneuver.pose_math import compose, relative  # 자세
from pinky_wall_parking_maneuver.ros_helpers import run  # 노드 실행
from pinky_wall_parking_maneuver.search_inputs import SearchInputs  # 센서 입력
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 확정 값
from pinky_wall_parking_maneuver.slot_goal import GoalSender  # 주차 노드로 넘기기

PARAMS = (
    ('image_topic', 'camera/image_raw'),
    ('compressed', False),
    ('image_period', 0.2),
    ('min_scans', 3),
    ('laser_yaw_offset_deg', 0.0),
    ('near_correction', False),
    ('slot_depth', 0.18),
    ('slot_width', 0.15),
    ('slot_side', 1),
    *((n, DEFAULTS[n]) for n in ('confirm_k', 'confirm_tol', 'camera_file')),
)


class PerpSearchNode(SearchInputs, Node):
    def __init__(self):
        super().__init__('perp_search')
        self.p = p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        self.fp, self.op, self.bridge = FusionParams(), ObsParams(), CvBridge()
        self.phase, self.odom, self.lidar, self.start, self.core = 'IDLE', *[None] * 4
        self.frame, name = None, self.get_name()  # 받은 기준 자세, 토픽 앞 이름
        self.img_t, self.hist, self.cmd = -1e9, deque(maxlen=600), (0.0, 0.0)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.sender = GoalSender(self, 'perp_park')
        self.state_pub = self.create_publisher(String, f'{name}/state', 10)
        self.dbg_pub = self.create_publisher(String, f'{name}/debug', 50)
        self.create_subscription(String, f'{name}/frame', self.on_frame, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            CompressedImage if p['compressed'] else Image,
            p['image_topic'],
            self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_service(Trigger, f'{name}/start', self.on_start)
        self.create_service(Trigger, f'{name}/stop', self.on_stop)
        self.create_timer(0.05, self.on_timer)
        self.get_logger().info(
            f'perp_search ready: slot {p["slot_depth"]:.3f} x {p["slot_width"]:.3f} '
            f'm, side {p["slot_side"]:+d}, confirm {p["confirm_k"]} x '
            f'{p["confirm_tol"] * 1000:.0f} mm'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_start(self, request, response):
        if self.odom is None or self.phase == 'CRUISE':
            response.success, response.message = (
                False,
                f'busy or no odom ({self.phase})',
            )
            return response
        size = (self.p['slot_depth'], self.p['slot_width'])
        self.start, self.frame = self.frame or self.odom, None  # 기준 자세는 한 번만
        self.core = PerpSearchCore(self.p, self.fp, self.op, size)
        self.get_logger().info(
            f'lines seen up to {self.core.map.lp.far:.3f} m ahead, robot in the search '
            f'frame {[round(v, 3) for v in relative(self.start, self.odom)]}'
        )
        self.set_phase('CRUISE')
        response.success, response.message = True, 'started'
        return response

    def on_frame(self, msg):
        self.frame = tuple(float(v) for v in json.loads(msg.data))

    def on_stop(self, request, response):
        live = self.phase in ('CRUISE', 'STOP', 'DONE')  # 탐색 중이거나 이미 확정
        if self.phase == 'CRUISE' and self.core.stop('stopped: row end on the map'):
            self.fail(self.core.end, 'END')  # 확정 중이면 다음 영상들이 정함 (on_timer)
        response.success, response.message = live, self.phase  # 아니면 답할 기록 없음
        return response

    def fail(self, reason, phase='FAIL'):
        self.core.end = reason
        self.get_logger().info(reason)
        self.set_phase(phase)

    def on_timer(self):
        if self.phase == 'STOP':  # 확정 = 넘기기 (멈춤 대기는 perp_park settle)
            self.handoff()
        elif self.phase == 'CRUISE' and self.core.end:  # 미뤘던 줄 끝
            self.fail(self.core.end, 'END')

    def set_phase(self, phase, **extra):
        self.phase = phase
        self.state_pub.publish(String(data=phase))
        self.get_logger().info(f'perp search {phase}')
        self.publish_record(phase, **extra)

    def publish_record(self, event, img=None, lines=(), **extra):
        """Publish the search record (JSON) on perp_search/debug."""
        if self.odom is None or self.start is None or self.core is None:
            return
        robot = relative(self.start, self.odom)
        rec = {
            't': round(self.now(), 3),
            'event': event,
            'phase': self.phase,
            'robot': [round(v, 4) for v in robot],
            'lines': len(lines),
            'end': self.core.end,
            **self.core.last,
            'entrance': self.core.entrance
            and [round(v, 4) for v in compose(self.start, self.core.entrance)],
            **extra,
        }
        self.dbg_pub.publish(String(data=json.dumps(rec)))

    def handoff(self):
        (rx, ry, ryaw), size, occ = self.core.goal()
        cx, cy, yaw = compose(self.start, (rx, ry, ryaw))  # 출발 기준 -> odom
        occ = [compose(self.start, (*q, 0.0))[:2] for q in occ]
        self.sender.send((cx, cy, yaw), size, self.get_clock().now().to_msg(), occ)
        self.get_logger().info(
            f'goal perp slot ({cx:.3f}, {cy:.3f}), from start ({rx:.3f}, {ry:.3f}), '
            f'{size[0]:.3f} x {size[1]:.3f} m, occ {len(occ)}'
        )
        goal = {'start': [round(rx, 4), round(ry, 4)], 'odom': [cx, cy, yaw]}
        self.set_phase(
            'DONE', goal={k: [round(v, 4) for v in g] for k, g in goal.items()}
        )


def main(args=None):
    run(PerpSearchNode, args)
