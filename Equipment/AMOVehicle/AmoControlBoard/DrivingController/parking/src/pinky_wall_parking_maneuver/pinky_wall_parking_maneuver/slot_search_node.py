"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_search_node.py

칸 위치 모르는 상태에서 평행 칸 찾기 (ROS 2 노드)

역할: 차선을 따라 저속 직진하며 카메라 칸 선 지도 (line_map) 와 라이다 물체 격자 (모양 무관) 를 쌓고, 빈 칸을 확정하면 정지해서
      주차 노드 (slot_parallel_node) 에 넘긴다. 계산은 search_core.SearchCore (bag 도구 search_eval 과
      공용), 여기는 ROS 입출력.
- 구독 : 영상 (image_topic, compressed = true 면 CompressedImage, reliable depth 1), odom,
  scan, tf
- 발행 : cmd_vel, slot_search/state (String), slot_search/debug (String JSON, 영상 처리마다 + 상태
         바뀔 때 판단 근거, search_record 참고. 학습 데이터용으로 bag 에 녹화), 칸 넘기기 = slot_goal.GoalSender
         (slot_parallel/goal + goal_size (잰 칸 길이·폭) + goal_occ
         (칸 둘레 물체 격자, 모양 무관), 같은 header). 서비스: slot_search/start
방법: CRUISE: cruise_v 전진, 조향 = lane_keep (선 기준 주행, 선을 보기 전에는 출발 방향 유지), 영상은 image_period
        마다 한 장
        - 자세: 출발 기준 (출발 = 원점, 진행 = +x. 실물 odom 은 누적되어 그대로 쓰면 선 지도 범위 밖), goal 만 odom.
          영상·스캔은 찍힌 시각 (header stamp) 의 odom (기록 약 20 s 보간): 영상이 늦게 오면 구분선이 지도에서 흩어짐
        - 스캔 -> SearchCore.scan (guard_gap 안에 물체면 바로 정지 + FAIL), 영상 -> SearchCore.image
          (확정이면 STOP)
      STOP: 정지, settle 초 (기본 0 = 바로) 뒤 confirm_k 개 평균을 goal 로 -> DONE. 줄 끝 / max_dist 면
            정지 + END (빈 칸 없음), 차선 놓침이면 정지 + FAIL
      파라미터: 노드 것 (NODE) + 탐색 판단 (search_core.DEFAULTS: need, confirm_k, pick, guard_gap,
                lane_lost 등).
      slot_side 는 주차 노드와 같아야 함. slot_length / slot_width = 표준 칸 길이·폭 (선 가운데 간격, 기본 =
      FusionParams). min_scans = 영상 전 스캔 수.
      size_free = true 면 표준 칸 크기 없이 카메라로 잰 네 변만으로 칸을 찾음 (fusion_params.FusionParams
      하한·상한)
실행: ros2 run pinky_wall_parking_maneuver slot_search_node 뒤 ros2 service call
        /slot_search/start std_srvs/srv/Trigger
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from cv_bridge import CvBridge  # 영상 변환
from geometry_msgs.msg import Twist  # 속도 명령
from nav_msgs.msg import Odometry  # odom
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.qos import (
    QoSProfile,  # 영상 QoS
    ReliabilityPolicy,  # 영상 QoS
    qos_profile_sensor_data,  # 센서 QoS
)
from sensor_msgs.msg import (
    CompressedImage,  # 압축 영상
    Image,  # 원본 영상
    LaserScan,  # 라이다
)
from std_msgs.msg import String  # 상태
from std_srvs.srv import Trigger  # 시작
from tf2_ros import (
    Buffer,  # tf 버퍼
    TransformListener,  # tf 수신
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import FusionParams  # 칸 규격
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 내 차체 파라미터
from pinky_wall_parking_maneuver.pose_math import relative  # 출발 기준 자세
from pinky_wall_parking_maneuver.ros_helpers import (
    run,  # 노드 실행 (Ctrl+C 처리)
    twist,  # 속도 메시지
)
from pinky_wall_parking_maneuver.search_core import SearchCore  # 탐색 계산
from pinky_wall_parking_maneuver.search_inputs import SearchInputs
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 판단 파라미터
from pinky_wall_parking_maneuver.search_report import SearchReport
from pinky_wall_parking_maneuver.slot_goal import GoalSender  # 주차 노드로 넘기기

NODE = (
    ('image_topic', 'camera/image_raw'),
    ('compressed', False),
    ('image_period', 0.2),
    ('max_dist', 0.6),
    ('settle', 0.0),
    ('min_scans', 3),
    ('laser_yaw_offset_deg', 0.0),
    ('near_correction', False),
    ('slot_length', FusionParams.length),
    ('slot_width', FusionParams.width),
    ('size_free', False),
)  # + DEFAULTS


class SlotSearchNode(SearchInputs, SearchReport, Node):
    def __init__(self):
        super().__init__('slot_search')
        self.p = p = {
            n: self.declare_parameter(n, v).value
            for n, v in NODE + tuple(DEFAULTS.items())
        }
        self.op, self.bridge = ObsParams(), CvBridge()
        self.fp = FusionParams(
            length=p['slot_length'],
            width=p['slot_width'],
            size_free=bool(p['size_free']),
        )  # 칸 규격
        # 상태, odom, 라이다 tf, 출발
        self.phase = 'IDLE'
        self.odom = None
        self.lidar = None
        self.start = None
        self.core = None  # 탐색 계산
        self.setup_inputs()  # odom 기록, 영상 줄 (search_inputs)
        self.buf = Buffer()  # tf (라이다 장착 위치)
        self.tfl = TransformListener(self.buf, self)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sender = GoalSender(self)  # 칸 goal + 잰 크기 + 물체 격자
        self.state_pub = self.create_publisher(String, 'slot_search/state', 10)
        self.dbg_pub = self.create_publisher(
            String, 'slot_search/debug', 50
        )  # 판단 근거 (학습 데이터)
        self.cmd = (0.0, 0.0)  # 마지막 속도
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            CompressedImage if p['compressed'] else Image,
            p['image_topic'],
            self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
            callback_group=self.img_group,  # 실행 줄 1 개면 그룹은 순서에 영향 없음
        )  # best-effort 는 거의 잃음
        self.create_service(Trigger, 'slot_search/start', self.on_start)
        self.create_timer(0.05, self.on_timer)  # 20 Hz
        self.get_logger().info(
            f'slot_search ready: image {p["image_topic"]} (compressed '
            f'{p["compressed"]}), cruise '
            f'{p["cruise_v"]} m/s, max {p["max_dist"]} m, need {p["need"]}, '
            f'confirm {p["confirm_k"]} x {p["confirm_tol"] * 1000:.0f} mm, '
            f'size {"measured only" if p["size_free"] else "standard"}'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_start(self, request, response):
        if self.odom is None or self.phase == 'CRUISE':
            response.success = False
            response.message = f'busy or no odom ({self.phase})'
            return response
        self.start, self.core = (
            self.odom,
            SearchCore(self.p, self.fp, self.op),
        )  # 새 탐색 (출발 = 지금 odom)
        self.origin = self.origin if self.take_skip() else self.odom  # max_dist 기준
        self.get_logger().info(
            f'lines seen up to {self.core.map.lp.far:.3f} m ahead, '
            f'slot dividers only from within {self.core.map.sure:.3f} m, '
            f'line pick {self.p["line_model"] or "rule"}'
        )
        self.set_phase('CRUISE')
        response.success, response.message = True, 'started'
        return response

    def fail(self, reason, phase='FAIL'):
        self.cmd, self.core.end = (0.0, 0.0), reason  # 바로 멈춤
        self.cmd_pub.publish(twist(0.0, 0.0))
        self.get_logger().info(reason)
        self.set_phase(phase)

    def on_timer(self):
        if self.phase == 'CRUISE':
            far = (
                math.hypot(self.odom[0] - self.origin[0], self.odom[1] - self.origin[1])
                > self.p['max_dist']
            )
            if self.core.end or far:  # 줄 끝 / 차선 놓침 / 너무 멀리 감 (매 주기)
                with self.lock:  # 영상 줄이 바꾸는 중이면 그 장이 끝난 뒤
                    if self.phase == 'CRUISE':
                        return self.fail(
                            self.core.end
                            or f'max_dist {self.p["max_dist"]} m: no slot confirmed',
                            'END'
                            if self.core.row_done or far
                            else 'FAIL',  # 빈 칸 없음
                        )
                return None
            w = self.core.keep.turn(
                relative(self.start, self.odom)
            )  # 선 기준 (선 전: 칸 쪽 기울기)
            self.cmd = (self.p['cruise_v'], w)
            self.cmd_pub.publish(twist(*self.cmd))
        elif self.phase == 'STOP':
            self.cmd = (0.0, 0.0)
            self.cmd_pub.publish(twist(0.0, 0.0))
            if (
                self.now() - self.stop_t >= self.p['settle']
            ):  # 바로 넘김 (멈춤 대기는 주차 노드 settle)
                self.handoff()


def main(args=None):
    run(SlotSearchNode, args)  # 실행 줄 1 개 (search_inputs 머리말)
