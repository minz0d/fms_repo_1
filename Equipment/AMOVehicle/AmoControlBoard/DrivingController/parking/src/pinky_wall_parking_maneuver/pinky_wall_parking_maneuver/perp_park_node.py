"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_park_node.py

직각 칸 주차 (ROS 2 노드)

역할: 평행 주차 노드 (slot_parallel_node.SlotParallelNode) 의 입력·상태·안전 정지·추종을 그대로 쓰고, 계획과 끝 정렬만
      직각 칸 것 (perp_steps, perp_park) 으로 바꾼다. 전방 (entry_gear +1) / 후방 (-1) 진입.
- 토픽·서비스: 평행 노드와 같은 이름에 앞이 perp_park (perp_park/state, perp_park/path, perp_park/start,
  perp_park/goal ...)
- 파라미터: 평행 노드와 같음. slot_x, slot_y, slot_yaw_deg = 칸 중심·칸 방향 (입구 -> 안쪽),
  length = 깊이, width = 폭, entry_gear, keep_lines, line_margin, max_align (정렬 = 빼었다
  다시 넣기 횟수)
- 구독 (추가): perp_park/goal_fix (slot_goal.FIX: 주행 중 탐색이 가까이서 다시 잰 칸. 시각이 이 주차의
  goal 시각과 같을 때만 받음)
방법: OBSERVE (정지, 스캔 -> 물체 격자) -> PLAN (Hybrid A*) -> DRIVE -> 칸 안이면 DONE, 아니면
      ALIGN -> DONE / FAIL. DRIVE 중 기어가 바뀌는 자리에서 다시 잰 칸이 다르면 PLAN -> DRIVE 한 번 더
      (perp_steps.refit)
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py row:=P slot:=P3 \
        park_type:=front
"""

# --- ROS 2 -------------------------------------------------------------------------
from geometry_msgs.msg import PoseStamped  # 다시 잰 칸

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_steps import PerpSteps  # 직각 계획·정렬
from pinky_wall_parking_maneuver.pose_math import stamp  # 메시지 시각
from pinky_wall_parking_maneuver.ros_helpers import run  # 노드 실행
from pinky_wall_parking_maneuver.slot_goal import FIX, pose_of  # 다시 잰 칸
from pinky_wall_parking_maneuver.slot_parallel_node import SlotParallelNode


class PerpParkNode(PerpSteps, SlotParallelNode):
    def __init__(self):
        super().__init__('perp_park')
        self.cells = []  # 관측한 물체 격자 (정렬 계획에도 씀)
        self.fix, self.refits = None, 0  # 다시 잰 칸, 그 칸으로 다시 계획한 횟수
        self.refit_max = 0  # 다시 계획 한도 = 첫 경로의 기어 바뀜 수 (perp_steps.plan)
        self.create_subscription(PoseStamped, f'perp_park/{FIX}', self.on_fix, 10)

    def on_start(self, request, response, goal_t=None):
        response = super().on_start(request, response, goal_t)
        if response.success:  # 새 주차: 앞 주차의 다시 잰 칸은 버림
            self.fix, self.refits, self.refit_max = None, 0, 0
        return response

    def on_fix(self, msg):
        self.take_fix(pose_of(msg), stamp(msg))  # 이 주차의 칸만 (perp_steps)

    def on_timer(self):
        k = self.gear()
        super().on_timer()
        if None not in (k, self.gear()) and k != self.gear():
            self.refit()  # 기어가 바뀜 (다음 기어가 남음): 다시 잰 칸이 다르면 다시 계획


def main(args=None):
    run(PerpParkNode, args, halt=True)
