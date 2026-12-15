"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_parallel_node.py

라인 평행 칸 주차 (ROS 2 노드)

역할: 라이다가 본 물체 격자로 찬 이웃 칸과 칸 둘레 물체 (모양 무관, slot_neighbors) 를 정하고 평행 칸 경로 (slot_parallel)
      를 만들어 차량식으로 따라가 주차한다.
- 구독: odom, scan, tf, 탐색이 넘긴 칸 (slot_goal.GoalInbox: goal, goal_size, goal_occ).
  발행:
  cmd_vel, slot_parallel/state, slot_parallel/path. 서비스: slot_parallel/start (Trigger)
방법: OBSERVE (정지, 스캔 -> 물체 격자) -> PLAN -> DRIVE -> ALIGN -> DONE. 탐색이 물체 격자를 넘기면 OBSERVE
      생략, PLAN 은 칸 안 경로부터 (settle 과 겹침). DRIVE 의 앞보기보다 짧은 기어와 ALIGN 은 방향 추종 (fine). 안전
      정지 = self_filter (odom 끊김, 차체에 닿는 스캔 점, 들린 앞판이 가리면 PAUSE 뒤 재개). 칸 = 파라미터 (실험) 또는
      goal (탐색 칸, 크기 = 같은 시각 goal_size)
실행: slot_parallel_sim.launch.py / slot_parallel_real.launch.py (탐색과 함께), 실험은
      /slot_parallel/start 호출
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수
import threading  # 계획 스레드
from dataclasses import replace  # 파라미터 일부 바꾸기

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from geometry_msgs.msg import Twist  # 속도 명령
from nav_msgs.msg import (
    Odometry,  # odom
    Path,  # 경로 표시
)
from pinky_wall_parking_perception.line_extraction import (
    REAL_NEAR,  # 실물 근거리 보정표
)
from rclpy.node import Node  # 노드 기본 클래스
from rclpy.qos import qos_profile_sensor_data  # 센서 QoS
from sensor_msgs.msg import LaserScan  # 라이다
from std_msgs.msg import String  # 상태
from std_srvs.srv import Trigger  # 시작 요청
from tf2_ros import (
    Buffer,  # tf 버퍼
    TransformListener,  # tf 수신
)

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import (
    CarParams,  # 차량 파라미터
    PathFollower,  # 경로 추종
)
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 장애물 파라미터
from pinky_wall_parking_maneuver.parallel_inputs import ParallelInputs
from pinky_wall_parking_maneuver.parallel_state import ParallelState
from pinky_wall_parking_maneuver.parallel_steps import ParallelSteps
from pinky_wall_parking_maneuver.ros_helpers import (
    declare,  # dataclass 파라미터
    run,  # 노드 실행 (Ctrl+C 처리)
    twist,  # 속도 명령
)
from pinky_wall_parking_maneuver.self_filter import (
    SelfFilter,  # 안전 정지 (자기 몸 제외)
)
from pinky_wall_parking_maneuver.slot_goal import GoalInbox  # 탐색이 넘긴 칸 정보
from pinky_wall_parking_maneuver.slot_parallel import (
    Slot,  # 칸
    SlotParams,  # 칸 파라미터
)


class SlotParallelNode(ParallelState, ParallelInputs, ParallelSteps, Node):
    def __init__(self, name='slot_parallel'):  # 이름 = 토픽 앞 (perp_park_node 도 씀)
        super().__init__(name)
        self.cp, self.sp0, self.op = (
            declare(self, CarParams),
            declare(self, SlotParams),
            ObsParams(),
        )
        self.sp, self.goal_t, self.inbox = (
            self.sp0,
            None,
            GoalInbox(self, self.on_goal, name),
        )
        self.p = p = {
            n: self.declare_parameter(n, v).value
            for n, v in (
                ('slot_x', 0.600),
                ('slot_y', -0.200),
                ('slot_yaw_deg', 0.0),
                ('slot_side', 1),
                ('observe_time', 2.0),
                ('stop_margin', 0.003),
                ('odom_timeout', 0.5),
                ('max_align', 3),
                ('settle', 0.5),
                ('laser_yaw_offset_deg', 0.0),
                ('near_correction', False),
                ('align_yaw_len', 0.02),
                ('fail_first_plan', False),  # 시험용: 첫 계획을 실패로 (parallel_state)
            )
        }
        self.slot = Slot(
            p['slot_x'],
            p['slot_y'],
            math.radians(p['slot_yaw_deg']),
            p['slot_side'],
        )
        self.phase = 'IDLE'
        # 최신 odom, 닿을 수 있는 점, 라이다 tf
        self.odom = None
        self.odom_t, self.plan_t = 0.0, 0.0  # 마지막 odom 시각, 계획 끝 시각
        self.pts = None
        self.lidar = None
        self.t0, self.gears, self.follow = 0.0, None, None  # 관측 시작, 경로, 추종
        self.view = None  # 관측 중 물체 격자 (odom)
        self.nbs, self.aligns, self.intr = [], 0, 0.0  # 이웃 상자, 정렬 횟수, 침범 (m)
        self.fine = replace(
            self.cp, goal_tol=0.001, yaw_len=p['align_yaw_len']
        )  # 짧은 경로: 방향 추종, 끝 1 mm
        self.guard = SelfFilter(
            self.op, p['stop_margin'], REAL_NEAR if p['near_correction'] else None
        )
        self.buf = Buffer()  # tf (라이다 장착 자세)
        self.tfl = TransformListener(self.buf, self)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, f'{name}/state', 10)
        self.path_pub = self.create_publisher(Path, f'{name}/path', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data
        )
        self.create_service(Trigger, f'{name}/start', self.on_start)
        self.create_timer(0.05, self.on_timer)  # 20 Hz
        self.get_logger().info(
            f'{name} ready: style {self.sp.style}, entry {self.sp.entry_gear}, '
            f'keep_lines {self.sp.keep_lines}, laser yaw '
            f'{p["laser_yaw_offset_deg"]} deg'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        if self.odom_lost():
            return self.stop('STOP odom timeout')
        box = self.inbox  # 탐색이 넘긴 크기·물체 격자
        # 둘 다 왔으면 관측 생략
        got = box.occ.get(self.goal_t) if self.goal_t in box.sizes else None
        if self.phase == 'OBSERVE' and (
            got is not None or self.now() - self.t0 >= self.p['observe_time']
        ):
            if self.goal_t is not None:  # 탐색 칸 = 탐색이 잰 크기
                if self.goal_t not in box.sizes:
                    return self.stop('FAIL no slot size')
                length, width = box.sizes[self.goal_t]
                self.sp = replace(
                    self.sp0,
                    length=length,
                    width=width,
                    open_ends=box.ends.get(self.goal_t, ()),
                    unseen_ends=box.unseen.get(self.goal_t, ()),
                )
            self.set_phase('PLAN')
            # 물체 격자
            occ = got if got is not None else self.view.occupied().tolist()
            threading.Thread(target=self.plan, args=(occ,), daemon=True).start()
        elif self.phase == 'PLAN':
            self.cmd_pub.publish(Twist())  # 계획 중 정지
        elif self.phase == 'READY' and not self.odom_fresh():
            self.cmd_pub.publish(Twist())  # 계획 뒤 새 odom 을 기다림 (정지)
        elif self.phase == 'READY':
            # 짧은 기어 = ALIGN 과 같은 추종
            self.follow = PathFollower(self.gears, self.cp, self.fine)
            self.set_phase('DRIVE')
        elif self.phase in ('DRIVE', 'ALIGN'):
            # go / wait / stop, 바뀔 때 알릴 말
            kind, say = self.guard.verdict(self.odom, self.pts, self.now())
            if kind == 'stop':
                return self.stop(say)  # 차체에 닿는 점 / 기다리는 동안 움직임
            if say:  # 일시 정지 알림 (상태 토픽) / 재개 (단계 다시 알림)
                self.get_logger().warn(
                    say
                    + ' - check the front panel, resumes when clear' * (kind == 'wait')
                )
                self.state_pub.publish(
                    String(data=say)
                ) if kind == 'wait' else self.set_phase(self.phase)
            if kind == 'wait':  # 자기 부품이 라이다를 가림 -> 풀릴 때까지 정지
                return self.cmd_pub.publish(Twist())
            self.intr = max(self.intr, self.intrusion())  # 칸 선 침범 (m)
            self.cmd_pub.publish(twist(*self.follow.step(self.odom)))
            if self.follow.done:
                self.finish_drive()


def main(args=None):
    run(SlotParallelNode, args, halt=True)
