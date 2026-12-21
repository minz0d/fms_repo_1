"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_free.py

칸 선을 이미 넘은 자세에서 정렬을 시작하게 하기

역할: 주행이 끝난 자세가 칸 선 (연석 선, 앞뒤 이웃 칸) 을 조금 넘어 있어도 마무리 정렬 경로를 찾을 수 있게 한다. ROS 미사용.
배경: 칸 안 탐색 (slot_search.InSlot) 은 선을 장애물 상자로 둔다. 시작 자세가 그 상자와 겹치면 모든 움직임이 첫 점부터
      충돌이라 탐색이 노드 1 개로 끝난다 (칸 폭 120 mm 에 차체 110 mm: 방향이 3.7 deg 쯤 틀어지면 뒤 모서리가 연석 선을 넘음.
      시뮬 12-03: 주행 끝 +4.12 deg -> align not found).
방법: 시작 자세의 차체가 겹친 선 상자만, 겹친 깊이만큼 물린다 (연석 = 윗변을 차체 아랫끝까지, 이웃 칸 = 칸 쪽 끝을 차체 끝까지).
      -> 지금보다 더 넘어가는 움직임은 여전히 막히고, 벗어나는 움직임은 허용된다. 겹치지 않은 선은 그대로.
      이웃 차 상자는 건드리지 않는다 (차와 겹친 자세는 지금처럼 경로 없음). 물리는 양은 그 자세에서 계산 (정해 둔 값 없음).
실행: 라이브러리 (slot_parallel.plan_align 이 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 부호

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 상자 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import sat_hit  # 상자 겹침

EPS = 1e-6  # 맞닿음 = 겹침으로 보는 판정 대비 (m)


def free_lines(ins, p, cars):
    """Pull back the slot-line boxes that the body at slot pose p already overlaps, so
    that moves can start there.

    Boxes after the first `cars` are lines (curb, then the neighbor slots); car boxes
    are never changed.
    """
    cx, cy, c, s, hl, hw = ins.body(p)  # 차체 상자
    # 칸 좌표 축으로 본 차체 반치수
    ex = hl * abs(c) + hw * abs(s)
    ey = hl * abs(s) + hw * abs(c)
    for i in range(cars, len(ins.boxes)):
        bx, by, _, _, bl, bw = b = ins.boxes[i]  # 선 상자 (칸 방향과 나란함)
        if not sat_hit((cx, cy, c, s, hl, hw), b):
            continue
        if i == cars:  # 연석: 윗변을 차체 아랫끝까지 내림
            d = (by + bw - (cy - ey)) / 2 + EPS  # 내릴 양의 절반
            ins.boxes[i] = (bx, by - d, 1.0, 0.0, bl, bw - d)
        else:  # 이웃 칸: 칸 쪽 끝을 차체 끝까지 물림
            d = (bl - abs(bx) + math.copysign(cx, bx * cx) + ex) / 2 + EPS
            ins.boxes[i] = (bx + math.copysign(d, bx), by, 1.0, 0.0, bl - d, bw)
    ins.bx = np.array(ins.boxes).T[:, None, :]  # 탐색이 쓰는 상자 배열
