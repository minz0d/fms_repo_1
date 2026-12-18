"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_arrow_node.py

바닥 화살표 보기 노드 (카메라 영상 -> 본 화살표의 odom 좌표)

역할: 주차장 주행 중 카메라 영상에서 바닥 주행 화살표 (몸통 + V 머리, arrow_find) 를 찾아 odom 좌표의
      꼬리·머리로 알린다. lot_drive 가 받아 지도 화살표와 짝짓고 지도 자세 오차를 기록
      (lot_arrow.LotArrow.see_arrow).
- 구독 : 영상 (image_topic, compressed = true 면 CompressedImage, reliable depth 1), odom,
  scan
- 발행 : lot_arrow/seen (String JSON: t 영상 시각, robot 그 시각 odom 자세, tail·head odom (x, y),
  score, left 지금 방향으로 더 가도 화살표가 보이는 거리 m (arrow_view)),
  lot_arrow/lines (처리한 영상마다: t, robot, lines 믿을 거리에서 자른 바닥 직선 [x0, y0, x1, y1,
  끝0, 끝1] odom, 끝 1 = 진짜 선 끝 (floor_lines), short 선 뽑기가 잡는 가장 짧은 선 m;
  화살표 한 바퀴의 엿보기가 칸 줄을, lot_free_corner 가 꺾음 화살표 모서리를 찾는 데 씀. 한 영상의
  seen 을 lines 보다 먼저 보냄)
- 파라미터: image_period (s, 영상 처리 간격), camera_file (비우면 시뮬 카메라), confirm_tol (믿을 거리
  기준 오차 m, 탐색 노드와 같은 값), laser_yaw_offset_deg, near_correction (라이다, 탐색 노드와 같음),
  line_polarity (선 밝기: auto = 장마다 밝은/어두운 띠를 고름 (탐색과 같음), bright = 흰 선만. 엿보기를 켜면
  lot_real 이 bright: 흰 칸 선이 화면에 없을 때 auto 가 어두운 띠를 골라 판 사이 틈·화면 끝을 선으로 잡음, 12-16)
방법: 스캔 -> 라이다가 본 물체 격자 (occupancy.LidarView, odom, 모양 무관). 영상마다 그 격자의 로봇 앞쪽을
      가림 상자로 (탐색 노드와 같은 규칙) ArrowEye.see (물체·그 뒤 가림 -> 선 마스크 -> 직선 -> 머리 검사,
      화살표 전체가 믿을 거리 안일 때만) -> 영상이
      찍힌 시각의 odom 자세 (기록에서 보간) 로 옮겨 발행. 판단 (어느 화살표인지, 쓸지) 은 여기서 안 함.
실행: ros2 run pinky_wall_parking_maneuver lot_arrow_node
      (lot_sim.launch.py arrows:=true 가 띄움)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 발행 글
from collections import deque  # odom 기록
from dataclasses import replace  # 선 뽑기 값 바꾸기

# --- ROS 2, 비전 패키지 ------------------------------------------------------------
from cv_bridge import CvBridge  # 영상 변환
from nav_msgs.msg import Odometry  # odom
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # 실물 근거리 표
from pinky_wall_parking_vision.arrow_find import ArrowEye  # 영상 -> 화살표
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.qos import (  # 영상 QoS
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,  # 스캔 QoS
)
from sensor_msgs.msg import CompressedImage, Image, LaserScan  # 영상, 스캔
from std_msgs.msg import String  # 본 화살표
from tf2_ros import Buffer, TransformListener  # 라이다 장착 자세

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.arrow_view import view_left  # 더 보이는 거리
from pinky_wall_parking_maneuver.occupancy import LidarView  # 라이다가 본 물체
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    pose_at,  # 찍힌 시각의 odom
    scan_points,  # 스캔 -> 점
    stamp,  # 메시지 시각
    yaw_of,  # 쿼터니언 -> yaw
)
from pinky_wall_parking_maneuver.ros_helpers import (
    lidar_mount,  # 라이다 장착 자세
    run,  # 노드 실행
    to_rgb,  # 영상 -> rgb
)
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색과 같은 기본값

PARAMS = (
    ('image_topic', 'camera/image_raw'),
    ('compressed', False),
    ('image_period', 0.2),
    ('laser_yaw_offset_deg', 0.0),
    ('near_correction', False),
    ('line_polarity', 'auto'),
    *((n, DEFAULTS[n]) for n in ('confirm_tol', 'camera_file')),
)


def seen_record(arrow, robot, t, left=None):
    """Return the lot_arrow/seen record of an Arrow (robot frame) seen at odom pose
    robot at time t: tail and head moved to odom, left = view left ahead (m).
    """
    tail, head = (compose(robot, (*p, 0.0))[:2] for p in (arrow.tail, arrow.head))
    return {
        't': round(t, 3),
        'left': None if left is None else round(left, 4),
        'robot': [round(v, 4) for v in robot],
        'tail': [round(v, 4) for v in tail],
        'head': [round(v, 4) for v in head],
        'score': round(arrow.score, 2),
    }


class LotArrowNode(Node):
    def __init__(self):
        super().__init__('lot_arrow')
        self.p = p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        self.eye, self.bridge = ArrowEye(p['camera_file'], p['confirm_tol']), CvBridge()
        self.eye.xp = replace(self.eye.xp, polarity=p['line_polarity'])
        self.odom, self.hist, self.img_t = None, deque(maxlen=600), -1e9
        self.track, self.lidar = LidarView(), None  # 물체 격자 (odom), 장착 자세
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )
        self.pub = self.create_publisher(String, 'lot_arrow/seen', 10)
        self.lines_pub = self.create_publisher(String, 'lot_arrow/lines', 10)  # 바닥 선
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(
            CompressedImage if p['compressed'] else Image,
            p['image_topic'],
            self.on_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.get_logger().info(
            f'lot_arrow ready: image {p["image_topic"]} (compressed '
            f'{p["compressed"]}), arrows trusted up to {self.eye.far:.3f} m ahead'
        )

    def on_odom(self, msg):
        self.odom = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_of(msg.pose.pose.orientation),
        )
        self.hist.append((stamp(msg), *self.odom))  # 영상 시각 자세용 (약 20 s)

    def on_scan(self, msg):
        if self.odom is None:
            return
        self.lidar = self.lidar or lidar_mount(
            self.buf, msg.header.frame_id, self.p['laser_yaw_offset_deg']
        )
        if self.lidar is None:
            return
        sensor = compose(pose_at(self.hist, stamp(msg), self.odom), self.lidar)
        near = REAL_NEAR if self.p['near_correction'] else None
        self.track.update(scan_points(msg, sensor, near), sensor[:2])

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.odom is None or now - self.img_t < self.p['image_period']:
            return
        self.img_t = now
        rgb = to_rgb(self.bridge, msg, self.p['compressed'], self.get_logger())
        if rgb is None:
            return
        robot = pose_at(self.hist, stamp(msg), self.odom)  # 영상이 찍힌 시각 자세
        arrows, lines = self.eye.look(rgb, self.track.occluders(robot))
        ends = [  # [x0, y0, x1, y1, 끝0, 끝1] odom, 끝 = 진짜 선 끝 (floor_lines)
            [round(v, 4) for p in (a, b) for v in compose(robot, (*p, 0.0))[:2]]
            + [int(e) for e in real]
            for a, b, real in lines
        ]
        e, tol = self.eye, self.p['confirm_tol']
        for (
            arrow
        ) in arrows:  # 화살표 먼저 (같은 영상의 모서리는 그 뒤, lot_free_corner)
            tips = (arrow.tail, arrow.head)  # 로봇 기준 -> 앞으로 더 보이는 거리
            left = view_left(e.cam, e.lp, e.far, (0.0, 0.0, 0.0), tips, tol)
            rec = seen_record(arrow, robot, stamp(msg), left)
            self.pub.publish(String(data=json.dumps(rec)))
        rec = {'t': round(stamp(msg), 3), 'robot': [round(v, 4) for v in robot]}
        rec.update(lines=ends, short=e.lp.min_len)  # short = 가장 짧게 잡는 선
        self.lines_pub.publish(String(data=json.dumps(rec)))


def main(args=None):
    run(LotArrowNode, args)
