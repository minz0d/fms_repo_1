"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_park_node.py

직각 칸 주차 (ROS 2 노드)

역할: 평행 주차 노드 (slot_parallel_node.SlotParallelNode) 의 입력·상태·안전 정지·추종을 그대로 쓰고, 계획과 끝 정렬만
      직각 칸 것 (perp_steps, perp_park) 으로 바꾼다. 전방 (entry_gear +1) / 후방 (-1) 진입.
- 토픽·서비스: 평행 노드와 같은 이름에 앞이 perp_park (perp_park/state, perp_park/path, perp_park/start,
  perp_park/goal ...)
- 파라미터: 평행 노드와 같음. slot_x, slot_y, slot_yaw_deg = 칸 중심·칸 방향 (입구 -> 안쪽),
  length = 깊이, width = 폭, entry_gear, keep_lines, line_margin, max_align (정렬 = 빼었다
  다시 넣기 횟수)
방법: OBSERVE (정지, 스캔 -> 물체 격자) -> PLAN (Hybrid A*) -> DRIVE -> 칸 안이면 DONE, 아니면
      ALIGN -> DONE / FAIL
실행: ros2 launch pinky_wall_parking_maneuver lot_sim.launch.py row:=P slot:=P3 \
        park_type:=front
"""

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_steps import PerpSteps  # 직각 계획·정렬
from pinky_wall_parking_maneuver.ros_helpers import run  # 노드 실행
from pinky_wall_parking_maneuver.slot_parallel_node import SlotParallelNode


class PerpParkNode(PerpSteps, SlotParallelNode):
    def __init__(self):
        super().__init__('perp_park')
        self.cells = []  # 관측한 물체 격자 (정렬 계획에도 씀)


def main(args=None):
    run(PerpParkNode, args, halt=True)
