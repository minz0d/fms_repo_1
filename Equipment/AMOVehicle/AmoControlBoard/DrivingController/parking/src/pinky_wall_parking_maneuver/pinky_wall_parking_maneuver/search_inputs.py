"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_inputs.py

탐색 센서 입력 (odom, 스캔, 영상)

역할: odom 기록 (on_odom), 스캔 -> 찍힌 시각 자세로 점 -> SearchCore.scan (가까운 물체면 정지), 영상 ->
      SearchCore.image (칸 확정이면 STOP; 영상 간격·찍힌 시각 자세·풀기 = shot, 직각 탐색의 확정 뒤
      다시 재기도 씀). 다시 시작할 때 지난번에 넘긴 칸 = 주차 계획 실패 칸 -> 건너뜀 (take_skip, slot_skip).
      (slot_search_node / perp_search_node 가 상속, 파일 200 줄 규칙)
      탐색이 끝나면 그 탐색에 받은·쓴 스캔과 영상 수, 라이다 자리를 한 줄 남김 (tell_inputs; 실물 12-17:
      직각 탐색 노드가 영상 0 장으로 줄 끝까지 달렸는데 무엇이 안 왔는지 기록이 없었음).
방법: 노드는 실행 줄 1 개 (run 기본). 콜백은 차례로 돌고 lock 은 늘 비어 있어 스캔은 받는 즉시, 영상은
      image_period 마다 처리 = 12-14 까지와 같은 방식.
      (12-15 메인 PC: 실행 줄 2 개 (영상 줄 img_group + 센서 줄) 에서 영상 처리가 초당 3.9 -> 0.9~1.9
      장으로 줄어 직각 칸 확정 실패 (메시지마다 깨는 실행기가 파이썬 잠금 GIL 을 나눠 씀, 추정) -> 1 개로
      되돌림. 젯슨의 odom 밀림은 스캔 계산 고속화 (ray_seen) 로 줄었고 1 줄 확인은 다음 서브 공간)
      - 영상은 기다리지 않고 바로 처리 (찍힌 시각 odom 이 아직 없으면 최신 odom = 예전과 같음)
      - 스캔이 탐색 계산 (core) 을 쓰는 중에 오면 waiting 에 두고 영상 앞뒤에 받은 순서대로 처리 (drain;
        실행 줄 2 개일 때만 생김)
      - 노드의 판단 주기 (줄 끝, max_dist, 넘기기) 는 매 주기 보고, 바꿀 때만 lock 을 잡음
      (12-15 메인 PC: odom·스캔을 기다리느라 잡은 lock 이 판단 주기를 막아 평행 탐색이 줄 끝을 지나감 ->
      기다림과 주기 건너뜀을 뺌)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import threading  # 영상 줄과 센서 줄
from collections import deque  # odom 기록, 기다리는 스캔

# --- ROS 2, 외부 라이브러리 -------------------------------------------------------
from pinky_wall_parking_perception.line_extraction import (
    REAL_NEAR,  # 실물 근거리 보정표
)
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup  # 영상 줄

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    pose_at,  # 찍힌 시각의 odom
    relative,  # 출발 기준 자세
    scan_points,  # 스캔 -> 점
    stamp,  # 메시지 시각
    yaw_of,  # 쿼터니언 -> yaw
)
from pinky_wall_parking_maneuver.ros_helpers import (
    lidar_mount,  # 라이다 장착 자세
    to_rgb,  # 영상 -> rgb
)

GOT = ('scan', 'image', 'used')  # 받은 스캔, 받은 영상, 쓴 영상


class SearchInputs:
    """Sensor callbacks of the search; images on their own line (mixin for the search
    nodes, uses their attributes: p, phase, odom, start, core, lidar, buf, bridge).
    """

    def setup_inputs(self):
        """Make the odom record, the waiting scans, the lock and the image group."""
        self.hist = deque(maxlen=600)  # odom 기록 약 20 s (30 Hz)
        self.waiting = deque(maxlen=50)  # 영상 처리 중 받은 스캔 (10 Hz 로 5 s)
        self.lock = threading.Lock()  # 탐색 계산 (core) 을 바꾸는 동안
        self.img_group, self.img_t = MutuallyExclusiveCallbackGroup(), -1e9
        # 건너뛸 칸 (odom), 줄 탐색 처음 출발 (평행 max_dist 기준, take_skip)
        self.skips, self.origin = [], None
        self.got, self.live = dict.fromkeys(GOT, 0), False  # 받은 입력 수, 탐색 중

    def take_skip(self):
        """At a search start (after self.core is made): a slot handed over since the
        last start could not be parked (lot_drive starts the search again only after a
        plan failure, slot_skip) -> skip it from now. Return True when searching the
        same row again (keep self.origin).
        """
        last, self.sender.last = self.sender.last, None
        self.got, self.live = dict.fromkeys(GOT, 0), True  # 이 탐색의 입력을 셈
        self.skips += [] if last is None else [last]
        self.core.skip = [relative(self.start, s) for s in self.skips]  # 탐색 기준
        return last is not None

    def on_odom(self, msg):
        self.odom = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw_of(msg.pose.pose.orientation),
        )
        self.hist.append((stamp(msg), *self.odom))
        if self.live and self.phase != 'CRUISE':  # 탐색이 끝남 (확정 / 줄 끝 / 실패)
            self.tell_inputs()

    def tell_inputs(self):
        """Log once what came in during the search that just ended: a search that got
        no scan, no lidar mount (tf) or no image drives on without seeing anything.
        """
        self.live, g = False, self.got
        self.get_logger().info(
            f'search inputs: scans {g["scan"]} (used {self.core.scans}), images '
            f'{g["image"]} (used {g["used"]}), lidar mount '
            f'{"known" if self.lidar else "unknown"}'
        )

    def on_scan(self, msg):
        if self.odom is None or self.phase != 'CRUISE':
            return
        self.got['scan'] += 1
        self.waiting.append(msg)
        if self.lock.acquire(blocking=False):  # 바쁘면 영상 줄이 끝에 처리 (drain)
            try:
                self.drain()
            finally:
                self.lock.release()

    def drain(self):
        """Process the waiting scans in the order they came (the caller holds the
        lock); after the search ended they are dropped.
        """
        while self.waiting:
            msg = self.waiting.popleft()
            if self.phase == 'CRUISE':
                self.scan_one(msg)

    def scan_one(self, msg):
        self.lidar = self.lidar or lidar_mount(
            self.buf, msg.header.frame_id, self.p['laser_yaw_offset_deg']
        )
        if self.lidar is None:
            return
        robot = relative(
            self.start, pose_at(tuple(self.hist), stamp(msg), self.odom)
        )  # 스캔 시각 자세 (출발 기준)
        sensor = compose(robot, self.lidar)
        pts = scan_points(msg, sensor, REAL_NEAR if self.p['near_correction'] else None)
        if hit := self.core.scan(
            pts, robot, sensor[:2]
        ):  # 차체 앞 / 칸 쪽 옆 guard_gap 안에 물체
            self.fail(hit)

    def shot(self, msg):
        """Return (rgb, robot pose in the search frame at the image time) of image msg,
        or None when it comes within image_period of the last one or cannot be read.
        """
        if self.now() - self.img_t < self.p['image_period']:
            return None
        self.img_t = self.now()
        odom = relative(self.start, pose_at(tuple(self.hist), stamp(msg), self.odom))
        rgb = to_rgb(self.bridge, msg, self.p['compressed'], self.get_logger())
        return None if rgb is None else (rgb, odom)

    def on_image(self, msg):
        c = self.core
        if self.phase != 'CRUISE' or self.odom is None:
            return
        self.got['image'] += 1
        if c.scans < self.p['min_scans']:
            return  # 스캔을 min_scans 장 쓰기 전의 영상은 버림
        with self.lock:
            try:
                self.drain()  # 이 영상 전에 받은 스캔부터
                self.image_one(msg, c)
            finally:
                self.drain()  # 처리하는 동안 받은 스캔

    def image_one(self, msg, c):
        """Process image msg in the search c (the caller holds the lock)."""
        if (
            self.core is not c
            or self.phase != 'CRUISE'
            or (got := self.shot(msg)) is None
        ):
            return
        self.got['used'] += 1
        done = c.image(*got, self.now())  # 선 지도, 차선, 후보, 확정, 줄 끝
        for text in c.log:
            self.get_logger().info(text)
        if done and self.phase == 'CRUISE':  # 그 사이 판단 주기가 끝냈으면 그대로
            self.stop_t = self.now()
            self.set_phase('STOP')
        self.publish_record('image', img=stamp(msg), lines=c.lines)  # 판단 근거
