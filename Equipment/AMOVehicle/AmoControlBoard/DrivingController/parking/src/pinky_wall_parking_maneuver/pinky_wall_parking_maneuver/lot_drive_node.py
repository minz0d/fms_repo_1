"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive_node.py

주차장 주행 순서 노드 (ROS 2)

역할: 입구에서 시작해 차로 주행 -> 칸 탐색 -> 주차를 차례로 시킨다 (칸이 다 차면 U 턴 -> 출구). 판단은
      lot_drive.LotDrive, 여기는 ROS 입출력. 한 번에 한 노드만 cmd_vel 을 냄: 지도 길 (ENTER, UTURN,
      TO_EXIT, 직각 탐색 PERP_SEARCH) 동안만 이 노드 (라이다 앞 감시 = lot_guard), 평행 탐색 중
      slot_search, 주차 중 slot_parallel / perp_park.
- 구독 : odom, scan (lot_guard), 탐색 기록·주차 상태 (lot_links)
- 발행 : cmd_vel (지도 길 동안), lot_drive/state (String, 상태 이름), lot_drive/debug (String
  JSON, 판단 기록 = 학습 데이터), 직각 탐색 기준 자세 (lot_links)
- 서비스: lot_drive/start (Trigger, 로봇이 지도 출발 자세에 있다고 보고 시작). 부르는 서비스 = lot_links
- 파라미터: rows (줄 선택 룰, 예 N,PAR,P: 볼 줄과 순서, 줄마다 perp_search_<줄>/start 를 부름,
  lot_rows), map_file (lot_map 지도 YAML 경로), park_type (parallel / front / rear),
  lead_max (탐색
  출발을 첫 나눔 선에서
  최대 얼마 앞에 둘지 m, 기본 0.49 = 시뮬 slots 묶음에서 검증된 출발 거리, tools/sim/cases/slots.sh),
  slot (직각 칸 이름, 예 N7 -> 그 줄; 평행은 비움 = 줄 PAR), perp_search (3b: 그 줄에서 칸 찾기,
  칸 위치는 안 씀), laser_yaw_offset_deg,
  near_correction, guard_gap (lot_guard)
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py 뒤 ros2 service call
        /lot_drive/start std_srvs/srv/Trigger
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록 주고받기
from dataclasses import replace  # 속도 바꾼 차량 파라미터

# --- ROS 2 -------------------------------------------------------------------------
from geometry_msgs.msg import Twist  # 속도 명령
from nav_msgs.msg import Odometry  # odom
from rclpy.node import Node  # 노드 기본 클래스
from std_msgs.msg import String  # 상태, 기록
from std_srvs.srv import Trigger  # 시작

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.car_path import CarParams  # 경로 주행 파라미터
from pinky_wall_parking_maneuver.lot_drive import LotDrive  # 주행 순서
from pinky_wall_parking_maneuver.lot_guard import LotGuard  # 지도 길 앞 감시
from pinky_wall_parking_maneuver.lot_links import LotLinks  # 탐색·주차 노드 연결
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
from pinky_wall_parking_maneuver.search_params import DEFAULTS  # 탐색 속도 기본값

PARAMS = (
    ('map_file', ''),
    ('park_type', 'parallel'),
    ('lead_max', 0.49),
    # 직각 3a 정답 칸 이름 (줄 이름을 받지 않음: N 은 ROS 파라미터 YAML 에서 bool)
    ('slot', ''),
    ('perp_search', False),  # 3b: 직각 칸을 perp_search 로 찾기 (False = 3a 정답 칸)
    # 줄 선택 룰: 볼 줄을 쉼표로 (예 N,PAR,P), 비우면 위 인자대로 한 줄 (lot_rows)
    ('rows', ''),
    # 속도 (m/s): 탐색 구간, 경로 주행, 기어 끝 근처 (기본 = 탐색 노드·CarParams 와 같음)
    ('cruise_v', DEFAULTS['cruise_v']),
    ('v_max', CarParams().v_max),
    ('v_slow', CarParams().v_slow),
)


class LotDriveNode(LotGuard, LotLinks, Node):
    def __init__(self):
        super().__init__('lot_drive')
        p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        if not p['map_file']:
            raise ValueError('map_file parameter is required (lot map YAML)')
        lot = load_lot(p['map_file'])
        rows = [n.strip() for n in p['rows'].split(',') if n.strip()]
        perp = p['park_type'] != 'parallel' and not rows
        row = row_of(lot.perp, p['slot']) if perp else 'PAR'
        cp = replace(CarParams(), v_max=p['v_max'], v_slow=p['v_slow'])
        self.drive = LotDrive(
            lot, p['park_type'], p['lead_max'], cp, row, p['perp_search'], rows
        )
        self.drive.cruise = p['cruise_v']  # 탐색 구간 속도
        # odom, 발행한 기록 수, 명령 중
        self.odom = None
        self.sent = 0
        self.driving = False
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'lot_drive/state', 10)
        self.dbg_pub = self.create_publisher(
            String, 'lot_drive/debug', 50
        )  # 판단 기록 (학습 데이터)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.setup_links([n for n in rows if n in lot.perp])  # 탐색·주차 노드와 연결
        self.create_service(Trigger, 'lot_drive/start', self.on_start)
        self.setup_guard()  # scan 구독, 라이다 tf
        self.create_timer(0.05, self.on_timer)  # 20 Hz (탐색 노드와 같음)
        self.get_logger().info(
            f'lot_drive ready: map {p["map_file"]}, park_type {p["park_type"]}, '
            f'lead_max {p["lead_max"]} m, row {row}, slot {p["slot"]!r}, rows {rows}'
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
        look = self.look_free if self.look else None  # 줄 선택 룰: 출발 전 본 칸
        if self.odom is None or not self.drive.begin(self.odom, self.now(), look):
            response.success = False
            response.message = f'busy or no odom ({self.drive.state})'
        else:
            response.success, response.message = True, self.drive.state
        self.flush()
        return response

    def on_timer(self):
        if self.odom is None:
            return
        cmd = self.drive.step(self.odom, self.now())
        if cmd is not None:
            self.cmd_pub.publish(twist(*cmd))
        elif self.driving:  # 내 구간이 끝나면 한 번 정지
            self.cmd_pub.publish(twist(0.0, 0.0))
        self.driving = cmd is not None
        self.send_links()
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
