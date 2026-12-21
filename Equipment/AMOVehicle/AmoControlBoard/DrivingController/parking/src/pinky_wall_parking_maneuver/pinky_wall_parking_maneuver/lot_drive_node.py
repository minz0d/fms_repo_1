"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive_node.py

주차장 주행 순서 노드 (ROS 2)

역할: 입구에서 시작해 차로 주행 -> 칸 탐색 -> 주차를 차례로 시킨다 (칸이 다 차면 U 턴 -> 출구). 판단은
      lot_drive.LotDrive, 여기는 ROS 입출력. 한 번에 한 노드만 cmd_vel 을 냄: 지도 길 (ENTER, UTURN,
      TO_EXIT, 직각 탐색 PERP_SEARCH) 동안만 이 노드 (라이다 앞 감시 = lot_guard), 평행 탐색 중
      slot_search, 주차 중 slot_parallel / perp_park.
- 구독 : odom, scan (lot_guard), 탐색 기록·주차 상태 (lot_links)
- 발행 : cmd_vel (지도 길 동안), lot_drive/state (String, 상태 이름), lot_drive/debug (String
  JSON, 판단 기록 = 학습 데이터), 직각 탐색 기준 자세 (lot_links)
- 구독 (화살표): lot_arrow/seen·lines (lot_arrow_node 가 본 바닥 화살표·선, lot_eyes) -> 지도
  화살표와 짝·오차 기록. arrow_fix 면 출발 뒤 입구 화살표로 지도 자세를 고치고 줄로 감 (lot_arrow)
- 오래된 입력: odom·스캔 나이 x 속도가 guard_gap 을 넘으면 멈춤 (lot_stale, 기록 stale_wait / stale_clear)
- 늦은 odom: 찍힌 시각부터 보낸 명령으로 지금 자리까지 앞당겨 판단 (lot_predict)
- 서비스: lot_drive/start (Trigger, 로봇이 지도 출발 자세에 있다고 보고 시작). 부르는 서비스 = lot_links
- 파라미터: rows (줄 선택 룰, 예 N,PAR,P: 볼 줄과 순서, 줄마다 perp_search_<줄>/start 를 부름,
  lot_rows), map_file (lot_map 지도 YAML 경로), park_type (parallel / front / rear),
  lead_max (탐색 출발을 첫 나눔 선에서 최대 얼마 앞에 둘지 m, 기본 0.49 = 시뮬 검증값),
  slot (직각 칸 이름, 예 N7 -> 그 줄; 평행은 비움 = 줄 PAR), perp_search (3b: 그 줄에서 칸 찾기,
  칸 위치는 안 씀), laser_yaw_offset_deg, near_correction, guard_gap (lot_guard), free_park +
  park_slots (엿보기로 찾은 줄에 주차, lot_free_park)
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
from pinky_wall_parking_maneuver.lot_eyes import LotEyes  # 화살표 노드 입력
from pinky_wall_parking_maneuver.lot_guard import LotGuard  # 지도 길 앞 감시
from pinky_wall_parking_maneuver.lot_links import LotLinks  # 탐색·주차 노드 연결
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.lot_perp import row_of  # 칸 -> 직각 줄
from pinky_wall_parking_maneuver.lot_predict import CmdLog  # 늦은 odom 앞당기기
from pinky_wall_parking_maneuver.lot_stale import blind_stop  # 오래된 입력이면 멈춤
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
    ('entry_back', 0.0),  # 출발 = 입구 화살표 꼬리에서 이만큼 뒤 (m, lot_map.load_lot)
    ('arrow_fix', False),  # 입구 화살표를 보고 지도 자세를 고친 뒤 출발 (lot_arrow)
    ('arrow_free', False),  # 지도 없이 화살표만 보고 한 바퀴 (lot_free, 주차 없음)
    ('peek_reach', 0.0),  # 엿보기: 믿을 거리에서 화면 옆 끝 (m, 0 = 안 함)
    ('free_park', ''),  # 엿보기로 찾은 줄에 주차: 직각 진입 front / rear (비움 = 안 함)
    ('park_slots', [0.0]),  # 표준 칸: 직각 폭, 깊이, 평행 길이, 폭 (m, lot_free_park)
    ('center', False),  # 줄 선택 룰: 입구 차로 가운데를 달리며 라이다로 줄 고르기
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


class LotDriveNode(LotEyes, LotGuard, LotLinks, Node):
    def __init__(self):
        super().__init__('lot_drive')
        p = {n: self.declare_parameter(n, v).value for n, v in PARAMS}
        if not p['map_file']:
            raise ValueError('map_file parameter is required (lot map YAML)')
        lot = load_lot(p['map_file'], p['entry_back'])
        rows = [n.strip() for n in p['rows'].split(',') if n.strip()]
        perp = p['park_type'] != 'parallel' and not rows
        row = row_of(lot.perp, p['slot']) if perp else 'PAR'
        cp = replace(CarParams(), v_max=p['v_max'], v_slow=p['v_slow'])
        self.drive = LotDrive(
            lot, p['park_type'], p['lead_max'], cp, row, p['perp_search'], rows
        )
        self.drive.cruise = p['cruise_v']  # 탐색 구간 속도
        if p['arrow_fix']:  # 화살표 확정 = 탐색의 칸 확정과 같은 장 수·허용 오차
            self.drive.use_arrows(DEFAULTS['confirm_k'], DEFAULTS['confirm_tol'])
        if p['arrow_free']:  # 확정 규칙 같음
            self.drive.use_free(DEFAULTS['confirm_k'], DEFAULTS['confirm_tol'])
        # odom, 발행한 기록 수, 명령 중
        self.odom, self.odom_t, self.stale = None, None, None  # 찍힌 시각, 멈춤 글
        self.sent, self.driving, self.cmds = 0, False, CmdLog()  # 보낸 명령 기록
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'lot_drive/state', 10)
        self.dbg_pub = self.create_publisher(
            String, 'lot_drive/debug', 50
        )  # 판단 기록 (학습 데이터)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.setup_eyes()  # 화살표 노드의 본 화살표·바닥 선 (lot_eyes)
        sides = ['left', 'right'] if p['free_park'] else []  # 쪽마다 직각 탐색 노드
        self.setup_links([n for n in rows if n in lot.perp] or sides)  # 탐색·주차 노드
        self.create_service(Trigger, 'lot_drive/start', self.on_start)
        self.setup_guard(p['center'])  # scan 구독, 라이다 tf, 칸 보기
        if p['arrow_free'] and p['peek_reach'] > 0.0:  # 차로마다 칸 줄 엿보기
            self.drive.use_peek(self.g['lead_min'], p['peek_reach'])
        if p['free_park'] and self.drive.fpeek:  # 찾은 줄 탐색·주차 (lot_free_park)
            s = p['park_slots']
            self.drive.use_park(p['free_park'], s[:2], s[2:])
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
        self.odom_t = stamp(msg)
        self.hist.append((self.odom_t, *self.odom))  # 스캔 시각 자세용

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
        now = self.now()
        cmd = self.drive.step(self.cmds.now_pose(self.odom, self.odom_t, now), now)
        if cmd is not None:
            cmd = self.fresh(cmd)
            self.cmd_pub.publish(twist(*cmd))
        elif self.driving:  # 내 구간이 끝나면 한 번 정지
            self.cmd_pub.publish(twist(0.0, 0.0))
        self.cmds.sent(now, *(cmd or (0.0, 0.0)))  # 다른 노드가 몰 때 = 모름 (0)
        self.driving = cmd is not None
        self.cmd = cmd or (0.0, 0.0)  # 앞 감시가 보는 지금 명령 (lot_guard)
        self.send_links()
        self.flush()

    def fresh(self, cmd):
        """Return cmd, or a stop while the odom or scan is too old (lot_stale); record
        the wait and the go.
        """
        if not cmd[0]:  # 서 있음: 안 보고 갈 거리 없음 (기록 그대로)
            return cmd
        stamps = {'odom': self.odom_t, 'scan': self.scan_t}
        why = blind_stop(cmd[0], self.now(), stamps, self.g['guard_gap'])
        if bool(why) != bool(self.stale):
            self.drive.record('stale_wait' if why else 'stale_clear', reason=why)
        self.stale = why
        return (0.0, 0.0) if why else cmd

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
