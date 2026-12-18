"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_eyes.py

주차장 주행 노드가 화살표 노드에서 받는 것 (본 화살표, 본 바닥 선)

역할: LotDriveNode 가 상속 (파일 200 줄 규칙). lot_arrow_node 의 두 글을 받아 판단 (LotDrive) 에 넘김.
      - lot_arrow/seen: 본 바닥 화살표 (꼬리·머리 odom, 영상 시각 t, 더 보이는 거리 left) -> see_arrow
      - lot_arrow/lines: 처리한 영상마다 믿을 거리에서 자른 바닥 직선 (odom) + 두 끝이 진짜 선 끝인지
        (+ short 선 뽑기가 잡는 가장 짧은 선) -> see_floor (화살표 한 바퀴: 엿보기가 칸 줄을 찾음
        lot_free_peek, 모서리로 꺾음 화살표를 모음 lot_free_corner)
실행: 라이브러리 (lot_drive_node)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 기록 주고받기

# --- ROS 2 -------------------------------------------------------------------------
from std_msgs.msg import String  # 글


class LotEyes:
    """Arrow node inputs of the lot drive node (mixin of LotDriveNode)."""

    def setup_eyes(self):
        self.create_subscription(String, 'lot_arrow/seen', self.on_arrow, 10)
        self.create_subscription(String, 'lot_arrow/lines', self.on_lines, 10)

    def on_arrow(self, msg):
        rec = json.loads(msg.data)  # 본 바닥 화살표 (lot_arrow_node, odom 좌표)
        tail, head, robot = rec['tail'], rec['head'], tuple(rec['robot'])
        self.drive.see_arrow(tail, head, robot, rec.get('t'), rec.get('left'))
        self.flush()

    def on_lines(self, msg):
        rec = json.loads(msg.data)  # 본 바닥 선 (odom)
        segs = [  # 끝 표시 (진짜 선 끝) 가 없는 예전 기록 = 둘 다 끝으로 봄
            ((v[0], v[1]), (v[2], v[3]), tuple(bool(e) for e in v[4:6]) or (True, True))
            for v in rec['lines']
        ]
        self.drive.see_floor(segs, tuple(rec['robot']), rec.get('t'), rec.get('short'))
        self.flush()
