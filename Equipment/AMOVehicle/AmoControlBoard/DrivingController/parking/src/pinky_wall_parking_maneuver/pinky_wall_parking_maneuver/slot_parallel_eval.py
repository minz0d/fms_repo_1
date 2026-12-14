"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_parallel_eval.py

시뮬 평행 주차 정답 평가 (ROS 2 노드)

역할: slot_parallel_node 의 odom 기준 결과를 MuJoCo 정답 로봇 위치로 다시 계산해 비교한다 (시뮬 전용, 주행에는 관여 안 함).
- 구독 : ground_truth (geometry_msgs/PoseStamped, world = 로봇 출발 = odom 원점), odom
         (nav_msgs/Odometry), slot_parallel/state (String), tf world -> parked_<i> (세워 둔
         핑키 정답), slot_parallel/goal (PoseStamped, 탐색으로 찾은 칸, 있으면 정답 칸과 비교)
- 계산 (DRIVE / ALIGN 동안 20 Hz): 칸 선 침범 깊이 (정답 / odom, slot_parallel.line_intrusion),
         칸 폭 방향 선 (차선 쪽 / 연석 쪽) 넘침 깊이 (정답, slot_parallel.side_overshoot, 최대와 끝 자세),
         이웃 핑키 차체와의 최소 거리 (정답, 겹치면 0), odom 과 정답의 위치·방향 차이 최대.
         진단: 최소 거리가 나온 시각 (DRIVE 시작부터 s)·상태·정답 자세·핑키 번호, 겹친 샘플 수,
         정답 위치가 한 샘플 사이에 가장 크게 바뀐 거리 (튄 값 확인)
- 출력 : DONE / STOP / FAIL 때 요약 한 줄 (최종 칸 좌표 차체 중심 x, y, yaw 를 정답과 odom 으로)
- 파라미터: slot_kind (parallel / perp: 직각은 침범 = 양옆 칸, 넘침 = 뒤 선, 끝 자세 = 목표 자세와
  차이), park_node (상태를 들을 주차 노드, slot_parallel / perp_park), slot_x, slot_y,
  slot_yaw_deg, slot_side (정답 칸, 주차 노드와 같은 값, odom 기준), slot_open_ends (정답 칸의
  이웃 칸 없는 끝, slot_goal 비트: 1 뒤, 2 앞, 그 끝은 침범으로 안 셈) + SlotParams
실행: ros2 launch pinky_wall_parking_maneuver slot_parallel_sim.launch.py eval:=true ...
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import replace  # 이웃 칸 없는 끝

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from geometry_msgs.msg import PoseStamped  # 정답 자세
from nav_msgs.msg import Odometry  # odom
from rclpy.node import Node  # 노드 기본 클래스
from std_msgs.msg import String  # 상태
from tf2_ros import (
    Buffer,  # tf 버퍼
    TransformListener,  # tf 수신
)

from pinky_wall_parking_maneuver.eval_report import EvalReport

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import (
    ObsParams,  # 차체 치수
    obb_distance,
    robot_obb,  # 차체 상자
)
from pinky_wall_parking_maneuver.pose_math import yaw_of  # 쿼터니언 -> yaw
from pinky_wall_parking_maneuver.ros_helpers import (
    declare,  # dataclass 파라미터
    run,  # 노드 실행 (Ctrl+C 처리)
)
from pinky_wall_parking_maneuver.slot_goal import ends_of  # 비트 -> 칸 끝
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
)

ACTIVE = ('DRIVE', 'ALIGN')  # 평가하는 상태
END = ('DONE', 'STOP', 'FAIL')  # 요약을 내는 상태 (앞부분)


class SlotParallelEval(EvalReport, Node):
    def __init__(self):
        super().__init__('slot_parallel_eval')
        self.sp, self.op = declare(self, SlotParams), ObsParams()
        p = {
            n: self.declare_parameter(n, v).value
            for n, v in (
                ('slot_x', 0.600),
                ('slot_y', -0.200),
                ('slot_yaw_deg', 0.0),
                ('slot_side', 1),
                ('slot_open_ends', 0),
                ('slot_kind', 'parallel'),
                ('park_node', 'slot_parallel'),
            )
        }
        self.kind = p['slot_kind']  # parallel / perp (eval_report.KINDS)
        self.sp = replace(self.sp, open_ends=ends_of(p['slot_open_ends']))
        self.slot = Slot(
            p['slot_x'],
            p['slot_y'],
            math.radians(p['slot_yaw_deg']),
            int(p['slot_side']),
        )
        self.gt = None
        self.odom = None
        self.phase = 'IDLE'
        self.parked = None
        self.found = None
        self.reset()
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self.create_subscription(PoseStamped, 'ground_truth', self.on_gt, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, f'{p["park_node"]}/state', self.on_state, 10)
        self.create_subscription(
            PoseStamped, f'{p["park_node"]}/goal', self.on_goal, 10
        )
        self.create_timer(0.05, self.on_timer)  # 20 Hz
        self.get_logger().info(
            f'slot_parallel_eval ready: slot ({self.slot.cx:.3f}, {self.slot.cy:.3f}), '
            f'length {self.sp.length:.3f}, width {self.sp.width:.3f}, '
            f'open ends {list(self.sp.open_ends)}'
        )

    def reset(self):
        self.intr_gt = self.intr_odom = self.over = 0.0  # 침범, 폭 방향 넘침 최대 (m)
        self.clear = math.inf  # 이웃 최소 거리 (m)
        self.err_xy = self.err_yaw = 0.0  # odom 오차 최대
        self.samples = 0
        # 최소 거리 시점, 겹침 수, 최대 이동
        self.near = None
        self.hits = 0
        self.jump = 0.0
        self.prev = self.t0 = None  # 이전 정답 위치, DRIVE 시작 시각

    @staticmethod
    def pose(msg_pose):
        q = msg_pose
        return (q.position.x, q.position.y, yaw_of(q.orientation))

    def on_gt(self, msg):
        self.gt = self.pose(msg.pose)

    def on_odom(self, msg):
        self.odom = self.pose(msg.pose.pose)

    def on_goal(self, msg):
        self.found = self.pose(msg.pose)  # 찾은 칸 (odom)
        self.get_logger().info(f'EVAL found slot: {self.slot_error()}')

    def on_state(self, msg):
        prev, self.phase = self.phase, msg.data
        if self.phase == 'OBSERVE':
            self.reset()
        if self.phase.startswith(END) and prev in ACTIVE + ('READY', 'PLAN'):
            self.summary()

    def on_timer(self):
        nbs = self.neighbors()
        if self.phase not in ACTIVE or self.gt is None or self.odom is None:
            return
        self.samples += 1
        self.intr_gt = max(self.intr_gt, self.intr_at(self.gt))
        self.intr_odom = max(self.intr_odom, self.intr_at(self.odom))
        self.over = max(self.over, self.over_at(self.gt))
        me, now = robot_obb(self.gt, self.op), self.get_clock().now().nanoseconds * 1e-9
        self.t0 = now if self.t0 is None else self.t0
        if self.prev is not None:
            step = math.dist(self.gt[:2], self.prev[:2])  # 한 샘플 이동
            self.jump = max(self.jump, step)
        self.prev = self.gt
        if nbs:
            d, i = min((obb_distance(me, b), k) for k, b in enumerate(nbs))
            self.hits += d == 0.0
            if d < self.clear:
                self.clear, self.near = d, (now - self.t0, self.phase, self.gt, i)
        self.err_xy = max(
            self.err_xy,
            math.hypot(self.gt[0] - self.odom[0], self.gt[1] - self.odom[1]),
        )
        dyaw = (self.gt[2] - self.odom[2] + math.pi) % (2 * math.pi) - math.pi
        self.err_yaw = max(self.err_yaw, abs(dyaw))


def main(args=None):
    run(SlotParallelEval, args)
