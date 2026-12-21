"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lane_car.py

라이다 물체로 차선 아닌 선 가리기

역할: 세워 둔 물체는 차로 위에 없으므로, 선의 보인 구간 옆 물체 점의 과반이 선보다 로봇 쪽이면 그 선은 차선이 아니다 (car_ok). 차선 방향 선
      중 그런 선을 뺀다 (lidar_ok). (lane_ref.py 에서 나눔, 파일 200 줄 규칙)
방법:
      잘못 잡은 기준 되돌리기 (라이다가 본 물체 점 occ, 모양 무관): 세워 둔 물체는 차로 위에 있지 않음 -> 선의 보인 구간
      바로 옆 (칸 폭 안) 물체 점의 과반이 선보다 로봇 쪽 (재는 해상도 2 x occ_margin 넘게) 이면 그 선은 차선이 아님.
      보인 구간 옆의 점만 셈: 짧은 선을 먼 물체까지 늘리면 방향 오차가 옆 오차로 커짐 (12-08 bag BC_A_f_2: 이웃 중심
      하나와 늘린 선의 거리로 재던 방식은 같은 이웃이 +10 ~ +43 mm 로 흔들려 진짜 차선을 뺌).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def car_ok(fp, u, n, t, span, occ):
    """Return False if the lidar objects beside the seen part of the line show it is not
    the lane.

    occ: points (Nx2, map) where the lidar saw something. Only points beside the seen
         part (span along u) and
    within a slot width of the line count: the line position is measured there (a short
    line is not extended to a far object, where a small direction error becomes a large
    sideways error).
    A parked object is not on the road: if most of the points are on the robot side of
    the line (past the measuring resolution 2 x occ_margin), the line is not the lane
    (it is the curb or a line inside the slots).
    """
    if occ is None or len(occ) == 0:
        return True
    p = np.asarray(occ, float).reshape(-1, 2)
    wid = fp.wid_min if fp.size_free else fp.width
    s, lat = p @ u, p @ n - t
    lat = lat[(s >= min(span)) & (s <= max(span)) & (np.abs(lat) <= wid + fp.tol_w)]
    return len(lat) < fp.occ_min or np.count_nonzero(
        lat < -2 * fp.occ_margin
    ) * 2 <= len(lat)


def lidar_ok(lines, robot, occ, fp):
    """Return the lines without along-lines that the lidar objects show are not the lane
    (car_ok).
    """
    lim, p, ok = math.cos(math.radians(fp.lane_deg)), np.array(robot[:2]), []
    for th, d, s0, s1 in lines:
        m = np.array([-math.sin(th), math.cos(th)])
        n = -math.copysign(1.0, float(m @ p) - d) * m  # 로봇 반대쪽 = 칸 쪽
        u = np.array([math.cos(th), math.sin(th)])
        if abs(math.cos(th - robot[2])) >= lim and not car_ok(
            fp, u, n, float(n @ (m * d)), (s0, s1), occ
        ):
            continue  # 이웃 물체 뒤의 선 = 차선 아님
        ok.append((th, d, s0, s1))
    return ok
