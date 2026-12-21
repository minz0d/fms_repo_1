"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_track.py

직각 칸을 넘긴 뒤 주차 주행 중 가까이서 다시 재기 (탐색 노드 쪽)

역할: perp_search_node 가 칸을 넘긴 (handoff, self.sent = 그 goal 시각) 뒤 주차가 끝날 때까지 영상을 계속
      선 지도에 넣고 (PerpSearchCore.refine: 믿을 거리 안에서 본 선만), 다시 잰 칸을 perp_park/goal_fix
      (slot_goal.FIX, 시각 = 그 칸의 goal 시각) 로 보낸다. 기록 = <탐색 노드>/debug 의 refine
      (near = 다시 잰 두 나눔 선, fix = 고친 칸 odom). 주차 끝 = perp_park/state 의 DONE / FAIL /
      STOP (lot_base.on_park 과 같은 판정). 주차 노드 쪽 = perp_steps.refit.
      (PerpSearchNode 가 상속, 파일 200 줄 규칙)
주의: on_image 는 영상 줄, on_park 는 센서 줄에서 돈다 (search_inputs). 영상을 기다리고 재는 사이에
      주차가 끝나 sent 가 None 이 될 수 있어, 처음에 읽은 사본만 쓴다 (12-15 젯슨: None 시각으로
      보내다 노드가 죽음)
"""

# --- ROS 2 -------------------------------------------------------------------------
from geometry_msgs.msg import PoseStamped  # 다시 잰 칸
from std_msgs.msg import String  # 주차 상태

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.pose_math import compose, stamp  # 자세, 시각
from pinky_wall_parking_maneuver.slot_goal import FIX, pose_msg  # 다시 잰 칸 토픽


class PerpTrack:
    """Re-measuring of the handed-over slot while the parking node drives (mixin for
    PerpSearchNode, uses its attributes; before SearchInputs in the bases).
    """

    def track_park(self, park):
        """Set up the topics toward the parking node named park."""
        self.sent = None  # 넘긴 칸의 goal 시각 (주차 중 다시 재는 동안만)
        self.fix_pub = self.create_publisher(PoseStamped, f'{park}/{FIX}', 10)
        self.create_subscription(String, f'{park}/state', self.on_park, 10)

    def on_park(self, msg):
        if msg.data == 'DONE' or msg.data.startswith(('FAIL', 'STOP')):
            self.sent = None  # 주차 끝 = 다시 재기 끝

    def on_image(self, msg):
        sent, core, start = self.sent, self.core, self.start  # 영상 줄 사본 (아래 참고)
        if self.phase != 'DONE' or sent is None:
            return super().on_image(msg)  # 탐색 중 (search_inputs)
        if (got := self.shot(msg)) is None:
            return None
        fix = core.refine(*got)  # 가까이서 다시 잰 칸 (출발 기준)
        if fix is not None:
            fix = compose(start, fix)  # odom
            self.fix_pub.publish(pose_msg(fix, sent))
        self.publish_record(
            'refine', img=stamp(msg), fix=fix and [round(v, 4) for v in fix]
        )
        return None
