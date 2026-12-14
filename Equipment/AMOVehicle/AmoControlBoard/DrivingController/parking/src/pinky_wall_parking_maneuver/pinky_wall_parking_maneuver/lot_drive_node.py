"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive_node.py

주차장 주행 순서 노드 (ROS 2)

역할: 입구에서 시작해 차로 주행 -> 칸 탐색 -> 주차를 차례로 시킨다 (칸이 다 차면 U 턴 -> 출구). 판단은
      lot_drive.LotDrive, 여기는 ROS 입출력. 한 번에 한 노드만 cmd_vel 을 냄: 지도 길 (ENTER, UTURN,
      TO_EXIT) 동안만 이 노드 (라이다 앞 감시 = lot_guard), 탐색 중 slot_search, 주차 중 slot_parallel.
- 구독 : odom, scan (lot_guard), slot_search/debug (JSON, DONE / END / FAIL 과 이유),
  slot_parallel/state, perp_park/state
- 발행 : cmd_vel (지도 길 동안), lot_drive/state (String, 상태 이름), lot_drive/debug (String
  JSON, 판단 기록 = 학습 데이터)
- 서비스: lot_drive/start (Trigger, 로봇이 지도 출발 자세에 있다고 보고 시작). 부르는 서비스: slot_search/start,
  perp_park/start (직각 3a)
- 파라미터: map_file (lot_map 지도 YAML 경로), park_type (parallel / front / rear), lead_max (탐색
  출발을 첫 나눔 선에서
  최대 얼마 앞에 둘지 m, 기본 0.49 = 시뮬 slots 묶음에서 검증된 출발 거리, tools/sim/cases/slots.sh),
  slot (직각 3a 정답 칸 이름, 예 N7 -> 그 줄; 평행은 비움 = 줄 PAR), laser_yaw_offset_deg,
  near_correction, guard_gap (lot_guard)
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py 뒤 ros2 service call
        /lot_drive/start std_srvs/srv/Trigger
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록 주고받기

# --- ROS 2 -------------------------------------------------------------------------
from geometry_msgs.msg import Twist  # 속도 명령
from nav_msgs.msg import Odometry  # odom
from rclpy.node import Node  # 노드 기본 클래스
from std_msgs.msg import String  # 상태, 기록
from std_srvs.srv import Trigger  # 시작

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 주행 순서
from pinky_wall_parking_maneuver.lot_guard import LotGuard  # 지도 길 앞 감시
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_perp import row_of  # 칸 -> 직각 줄
from pinky_wall_parking_maneuver.pose_math import (
    stamp,  # 메시지 시각
    yaw_of,  # 쿼터니언 -> yaw
)
from pinky_wall_parking_maneuver.ros_helpers import (
    run,  # 노드 실행 (Ctrl+C 처리)
    twist,  # 속도 메시지
)

PARAMS = (
    ('map_file', ''),
    ('park_type', 'parallel'),
    ('lead_max', 0.49),
    # 직각 3a 정답 칸 이름 (줄 이름을 받지 않음: N 은 ROS 파라미터 YAML 에서 bool)
    ('slot', ''),
)
CALLS = ('slot_search/start', 'perp_park/start')  # 부르는 서비스 (LotDrive.calls)


class LotDriveNode(LotGuard, Node):
    def __init__(self):
        super().__init__('lot_drive')
        p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        if not p['map_file']:
            raise ValueError('map_file parameter is required (lot map YAML)')
        lot = load_lot(p['map_file'])
        row = 'PAR' if p['park_type'] == 'parallel' else row_of(lot.perp, p['slot'])
        self.drive = LotDrive(lot, p['park_type'], p['lead_max'], row=row)
        # odom, 발행한 기록 수, 명령 중
        self.odom = None
        self.sent = 0
        self.driving = False
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'lot_drive/state', 10)
        self.dbg_pub = self.create_publisher(
            String, 'lot_drive/debug', 50
        )  # 판단 기록 (학습 데이터)
        self.callees = {n: self.create_client(Trigger, n) for n in CALLS}
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, 'slot_search/debug', self.on_search, 50)
        for name in ('slot_parallel/state', 'perp_park/state'):  # 주차 노드 상태
            self.create_subscription(String, name, self.on_park, 10)
        self.create_service(Trigger, 'lot_drive/start', self.on_start)
        self.setup_guard()  # scan 구독, 라이다 tf
        self.create_timer(0.05, self.on_timer)  # 20 Hz (탐색 노드와 같음)
        self.get_logger().info(
            f'lot_drive ready: map {p["map_file"]}, park_type {p["park_type"]}, '
            f'lead_max {p["lead_max"]} m, row {row}, slot {p["slot"]!r}'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.odom = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_of(msg.pose.pose.orientation),
        )
        self.hist.append((stamp(msg), *self.odom))  # 스캔 시각 자세용

    def on_start(self, request, response):
        if self.odom is None or not self.drive.begin(self.odom, self.now()):
            response.success = False
            response.message = f'busy or no odom ({self.drive.state})'
        else:
            response.success, response.message = True, self.drive.state
        self.flush()
        return response

    def on_search(self, msg):
        try:
            rec = json.loads(msg.data)
        except ValueError:  # 깨진 기록 하나로 멈추지 않게
            return self.get_logger().warn('slot_search/debug: not JSON')
        self.drive.on_search(rec, self.odom)  # END 면 여기서 U 턴 길 계산
        self.flush()

    def on_park(self, msg):
        self.drive.on_park(msg.data)
        self.flush()

    def on_timer(self):
        if self.odom is None:
            return
        cmd = self.drive.step(self.odom, self.now())
        if cmd is not None:
            self.cmd_pub.publish(twist(*cmd))
        elif self.driving:  # 내 구간이 끝나면 한 번 정지
            self.cmd_pub.publish(twist(0.0, 0.0))
        self.driving = cmd is not None
        for name in self.drive.calls:
            fut = self.callees[name].call_async(Trigger.Request())
            fut.add_done_callback(lambda f, n=name: self.on_called(f, n))
        self.drive.calls.clear()
        self.flush()

    def on_called(self, future, name):
        res = future.result()
        if res is None or not res.success:  # 탐색이 시작 안 됨 -> 실패
            self.drive.go(
                'FAIL',
                'fail',
                reason=(f'{name} refused: {res.message if res else "no reply"}'),
            )
            self.flush()

    def flush(self):
        """Publish new records on lot_drive/debug, each with its state on
        lot_drive/state.
        """
        for rec in self.drive.records[self.sent :]:
            self.dbg_pub.publish(String(data=json.dumps(rec, ensure_ascii=False)))
            self.state_pub.publish(String(data=rec['state']))
            self.get_logger().info(
                f'lot drive {rec["state"]}: {rec["event"]} '
                + ' '.join(
                    f'{k}={v}'
                    for k, v in rec.items()
                    if k not in ('event', 'state', 'park_type')
                )
            )
        self.sent = len(self.drive.records)

    def halt(self):
        for _ in range(10):
            self.cmd_pub.publish(twist(0.0, 0.0))


def main(args=None):
    run(LotDriveNode, args, halt=True)
