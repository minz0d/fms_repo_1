"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_search_node.py

직각 칸 탐색 노드 (3b, ROS 2)

역할: lot_drive 가 직각 칸 줄 앞 차로를 지도 길로 천천히 달리는 동안 카메라·라이다로 빈 직각 칸을 찾아 확정하고,
      확정하면 perp_park 에 칸을 넘긴다 (perp_park/goal_*). 이 노드는 cmd_vel 을 내지 않음 (주행·앞 감시·줄 끝
      = lot_drive). 계산은 perp_search_core, 센서 입력은 search_inputs (평행 탐색과 같은 코드).
      넘긴 뒤 주차가 끝날 때까지 영상을 계속 보며 가까이서 다시 잰 칸을 perp_park/goal_fix 로 보낸다
      (perp_track; 주차 노드가 기어 바꿀 때 남은 경로를 고침). 후면 (entry_gear < 0) 은 넘기기 전에 칸에 더
      다가가며 다시 잰 값으로 넘김 (perp_near, 단계 NEAR).
- 토픽·서비스 이름은 노드 이름으로 시작 (기본 perp_search; 줄 선택 룰은 줄마다 perp_search_<줄> 로 띄움)
- 구독 : odom, scan, camera/image_raw (또는 compressed), perp_search/frame (String JSON
  [x, y, yaw] odom: 다음 탐색의 기준 자세 = 탐색 선. 로봇이 아직 선 방향이 아닐 때 lot_drive 가 보냄),
  perp_park/state (주차 끝 = 다시 재기 끝)
- 발행 : perp_search/state (String), perp_search/debug (String JSON: 영상마다 후보 수·고른 칸,
  DONE 이면 goal = 학습 데이터, refine = 다시 잰 나눔 선 near 와 칸 fix), perp_park/goal_size,
  goal_occ, goal, goal_fix (slot_goal)
- 서비스: perp_search/start (Trigger, 탐색 출발 = 받은 기준 자세, 없으면 지금 odom·지금 방향),
  perp_search/stop (Trigger, 줄 끝: 탐색을 END 로 끝냄. 칸을 확정하는 중이면 마저 보고
    DONE / END (confirm_run.Hold). 탐색 중이 아니면 실패로 답함)
- 파라미터: image_topic, compressed, image_period, min_scans, laser_yaw_offset_deg,
  near_correction, slot_depth, slot_width (표준 직각 칸), slot_side (+1 진행 오른쪽 /
  -1 왼쪽), confirm_k, confirm_tol, camera_file, entry_gear (주차 진입 기어, 기본 +1 = 전면)
실행: lot_sim.launch.py (park_type front / rear, perp_search:=true) 가 띄움
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록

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
from pinky_wall_parking_maneuver.perp_near import PerpNear  # 후면: 넘기기 전 다시 재기
from pinky_wall_parking_maneuver.perp_search_core import PerpSearchCore
from pinky_wall_parking_maneuver.perp_track import PerpTrack  # 넘긴 뒤 다시 재기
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
    ('entry_gear', 1),
    *((n, DEFAULTS[n]) for n in ('confirm_k', 'confirm_tol', 'camera_file')),
)


class PerpSearchNode(PerpNear, PerpTrack, SearchInputs, Node):
    def __init__(self):
        super().__init__('perp_search')
        self.p = p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        self.fp, self.op, self.bridge = FusionParams(), ObsParams(), CvBridge()
        self.phase, self.odom, self.lidar, self.start, self.core = 'IDLE', *[None] * 4
        self.frame, name = None, self.get_name()  # 받은 기준 자세, 토픽 앞 이름
        self.cmd = (0.0, 0.0)
        self.setup_inputs()  # odom 기록, 영상 줄 (search_inputs)
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.sender = GoalSender(self, 'perp_park')
        self.track_park('perp_park')  # 넘긴 뒤 다시 잰 칸 보내기 (perp_track)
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
            callback_group=self.img_group,  # 실행 줄 1 개면 그룹은 순서에 영향 없음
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
        again = self.sender.last is not None  # 계획 실패 뒤 같은 줄 다시 (slot_skip)
        base = self.start if again else self.odom  # 다시 = 같은 탐색 기준 (줄 방향)
        self.start, self.frame = self.frame or base, None  # 기준 자세는 한 번만
        self.sent = None
        self.core = PerpSearchCore(self.p, self.fp, self.op, size)
        self.take_skip()  # 계획 실패한 칸 건너뛰기 (search_inputs)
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
        live = self.phase in ('CRUISE', 'STOP', 'NEAR', 'DONE')  # 탐색 중 / 확정
        with self.lock:  # 영상 줄이 확정 판단 중이면 끝난 뒤
            self.near_stop()  # 후면 다시 재는 중이면 지금 칸으로 넘김 (perp_near)
            if self.phase == 'CRUISE' and self.core.stop('stopped: row end on the map'):
                self.fail(self.core.end, 'END')  # 확정 중이면 다음 영상들이 정함
        response.success, response.message = live, self.phase  # 아니면 답할 기록 없음
        return response

    def fail(self, reason, phase='FAIL'):
        self.core.end = reason
        self.get_logger().info(reason)
        self.set_phase(phase)

    def on_timer(self):
        act = self.phase == 'STOP' or (self.phase == 'CRUISE' and self.core.end)
        if not act:
            return  # 매 주기 보고, 바꿀 때만 lock (영상 줄이 바꾸는 중이면 그 장 뒤)
        with self.lock:
            if self.phase == 'STOP':  # 확정 = 넘기기 (멈춤 대기는 perp_park)
                self.confirmed()  # 후면은 먼저 다가가며 다시 잼 (perp_near)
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
            'img': img and round(img, 3),  # 영상 찍힌 시각 (처리 지연 = t - img)
            'lines': len(lines),
            'end': self.core.end,
            **self.core.last,
            'entrance': self.core.entrance
            and [round(v, 4) for v in compose(self.start, self.core.entrance)],
            **extra,
        }
        self.dbg_pub.publish(String(data=json.dumps(rec)))

    def handoff(self, fix=None):
        pose, size, occ = self.core.goal()
        rx, ry, ryaw = fix or pose  # fix = 가까이서 다시 잰 칸 (perp_near)
        cx, cy, yaw = compose(self.start, (rx, ry, ryaw))  # 출발 기준 -> odom
        occ = [compose(self.start, (*q, 0.0))[:2] for q in occ]
        self.sent = self.get_clock().now().to_msg()  # 다시 잰 칸도 이 시각으로 보냄
        self.sender.send((cx, cy, yaw), size, self.sent, occ)
        self.get_logger().info(
            f'goal perp slot ({cx:.3f}, {cy:.3f}), from start ({rx:.3f}, {ry:.3f}), '
            f'{size[0]:.3f} x {size[1]:.3f} m, occ {len(occ)}'
        )
        goal = {'start': [rx, ry], 'odom': [cx, cy, yaw], 'confirmed': pose[:2]}
        self.set_phase(
            'DONE', goal={k: [round(v, 4) for v in g] for k, g in goal.items()}
        )


def main(args=None):
    run(PerpSearchNode, args)  # 실행 줄 1 개 (search_inputs 머리말)
