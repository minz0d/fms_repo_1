"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lane_avoid.py

탐색 주행 중 옆에 주차된 물체 피해 가기 (라이다)

역할: 칸 탐색 주행 (선 기준 주행, lane_keep) 중 칸 쪽에 주차된 물체가 가까우면 멈추지 않고 비켜 가도록, 로봇 중심이
      넘지 말아야 할 옆 위치 (한도) 를 돌려준다. 선 안쪽에 주차된 물체는 그대로 지나가고 (한도 없음), 선을 넘어 나온 물체는
      넘어온 만큼만 차선 반대쪽으로 비켜 간다. 물체를 지나면 한도가 사라져 원래 옆 거리로 돌아온다. ROS 미사용.
방법: 라이다 물체 격자 (occupancy.LidarView.occupied, 모양 무관) 를 주행 선 좌표 (e 진행, n 칸 쪽) 로 옮김.
      - 물체 점마다 필요한 옆 이동 x = 차체 반폭 + need - (점의 칸 쪽 거리). need = 지나갈 때 둘 간격
        (노드: 계획의 장애물 여유 ObsParams.margin + 격자 한 칸 = 재는 해상도)
      - 미리 움직이기 시작할 거리: 차체 앞 끝 + x / tan (조향 각 한도) + 3 R. 선 기준 주행의 옆 오차는 R (회전 반경) 마다
        1 / e 로 줄어듦 (lane_keep 조향 = atan (옆 오차 / R)) -> 3 R 이면 5 % 남음. 차체 뒤 끝을 지난 점은 안 봄
      - 로봇 중심선보다 칸 쪽 점만 피함. 비켜 간 자리의 차체 폭 안에도 물체가 있으면 (길을 다 막은 벽·장애물) 비켜도
        못 지나가므로 피하지 않음 -> 앞 충돌 방지 (search_guard) 가 멈춤
      - 한도 = 가장 많이 비켜야 하는 점 기준 (로봇 옆 위치 - x). 로봇이 비켜 가도 같은 값 (물체 위치로 정해짐)
실행: 라이브러리 (search_core 에서 호출, test_lane_avoid)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def side_limit(occ, pose, line, op, need, max_a, radius):
    """Return the largest allowed n-coordinate of the robot center to pass occupied
    cells, or None if no limit.

    occ: occupied cell centers (Nx2), pose: robot (x, y, yaw), line: (direction rad,
         slot-side normal n, target),
    all in the start frame. need: clearance to keep (m), max_a: steering angle limit
    (rad), radius: turn radius (m).
    """
    occ = np.asarray(occ, float).reshape(-1, 2)
    if len(occ) == 0:
        return None
    yaw, n, _ = line
    e, here = np.array([math.cos(yaw), math.sin(yaw)]), np.asarray(pose[:2], float)
    # 앞으로, 칸 쪽으로 (로봇 중심 기준)
    s = (occ - here) @ e
    q = (occ - here) @ np.asarray(n, float)
    rear, front, half = op.body_x[0], op.body_x[1], op.body_w
    x = half + need - q  # 점마다 필요한 옆 이동
    ahead = (
        front + 3.0 * radius + np.maximum(x, 0.0) / math.tan(max_a)
    )  # 미리 움직이기 시작할 거리
    near = (s >= rear - need) & (s <= ahead)
    act = near & (q > 0.0) & (x > 0.0)  # 칸 쪽, 이대로면 need 보다 가까움
    if not act.any():
        return None
    move = float(x[act].max())
    path = (s >= rear - need) & (s <= front + 3.0 * radius + move / math.tan(max_a))
    if (path & (np.abs(q + move) <= half)).any():  # 비켜 간 자리도 막힘 = 피할 수 없음
        return None
    return float(np.asarray(n, float) @ here) - move
