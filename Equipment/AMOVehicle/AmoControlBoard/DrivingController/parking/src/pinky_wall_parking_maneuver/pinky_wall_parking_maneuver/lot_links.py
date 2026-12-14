"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_links.py

주차장 주행 순서 노드와 탐색·주차 노드 사이 연결 (ROS 2)

역할: lot_drive_node 의 LotDriveNode 가 상속 (파일 200 줄 규칙으로 나눔). LotDrive 가 정한 호출 (calls)
      과 탐색 기준 자세 (frames) 를 탐색 노드에 보내고, 탐색 기록·주차 상태를 LotDrive 에 넘긴다.
- 직각 탐색 노드: 기본 perp_search, 줄 선택 룰 (rows) 이면 줄마다 perp_search_<줄>
  (이름 = 토픽·서비스 앞).
  기록은 줄을 붙여 넘김 (LotDrive 가 지금 줄 것만 씀: 다른 줄 노드의 뒤늦은 기록을 거름)
- 구독 : slot_search/debug, <탐색 노드>/debug (String JSON), slot_parallel/state,
  perp_park/state
- 발행 : <탐색 노드>/frame (String JSON [x, y, yaw] odom, 탐색 기준 자세)
- 부르는 서비스 (Trigger): slot_search/start, perp_park/start, <탐색 노드>/start, /stop
- 순서: 기준 자세를 보낸 주기에는 호출을 미루고 다음 주기 (0.05 s 뒤) 에 부름 = 노드가 자세를 먼저 받게
실행: 라이브러리 (lot_drive_node)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록 주고받기

# --- ROS 2 -------------------------------------------------------------------------
from std_msgs.msg import String  # 상태, 기록
from std_srvs.srv import Trigger  # 시작, 멈춤

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_base import SEARCH_NODE  # 직각 탐색 노드 이름


class LotLinks:
    """Links to the search and parking nodes (mixin for LotDriveNode, uses its drive,
    odom and flush).
    """

    def setup_links(self, rows):
        """rows: perpendicular rows of the row rule (one perp_search node each)."""
        nodes = {f'{SEARCH_NODE}_{n}': n for n in rows} or {SEARCH_NODE: None}
        calls = ['slot_search/start', 'perp_park/start']
        calls += [f'{n}/{srv}' for n in nodes for srv in ('start', 'stop')]
        self.callees = {n: self.create_client(Trigger, n) for n in calls}
        self.frame_pubs = {
            n: self.create_publisher(String, f'{n}/frame', 10) for n in nodes
        }
        self.create_subscription(String, 'slot_search/debug', self.on_search, 50)
        for node, row in nodes.items():  # 줄마다 탐색 기록
            self.create_subscription(
                String, f'{node}/debug', lambda m, r=row: self.on_search(m, r), 50
            )
        for name in ('slot_parallel/state', 'perp_park/state'):  # 주차 노드 상태
            self.create_subscription(String, name, self.on_park, 10)

    def on_search(self, msg, row=None):
        try:
            rec = json.loads(msg.data)
        except ValueError:  # 깨진 기록 하나로 멈추지 않게
            return self.get_logger().warn('search debug: not JSON')
        self.drive.on_search(rec, self.odom, row)  # END 면 여기서 U 턴 길 계산
        self.flush()

    def on_park(self, msg):
        self.drive.on_park(msg.data)
        self.flush()

    def send_links(self):
        """Send the frames and service calls LotDrive queued (every timer tick)."""
        if self.drive.frames:  # 기준 자세 먼저, 호출은 다음 주기
            for node, pose in self.drive.frames:
                data = json.dumps([round(float(v), 5) for v in pose])
                self.frame_pubs[node].publish(String(data=data))
            return self.drive.frames.clear()
        for name in self.drive.calls:
            fut = self.callees[name].call_async(Trigger.Request())
            fut.add_done_callback(lambda f, n=name: self.on_called(f, n))
        self.drive.calls.clear()

    def on_called(self, future, name):
        res = future.result()
        if res is None or not res.success:  # 탐색이 시작 안 됨 -> 실패
            self.drive.go(
                'FAIL',
                'fail',
                reason=(f'{name} refused: {res.message if res else "no reply"}'),
            )
            self.flush()
