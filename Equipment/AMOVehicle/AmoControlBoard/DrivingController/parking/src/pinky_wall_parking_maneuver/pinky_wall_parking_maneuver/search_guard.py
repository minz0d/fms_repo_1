"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_guard.py

탐색 중 부딪힘 막기 (라이다)

역할: 칸 찾기 주행 (CRUISE) 중 라이다 점이 차체 앞이나 칸 쪽 옆에 gap 안으로 가까워지면 멈출 이유를 돌려준다. ROS 미사용.
방법: 라이다 점 (출발 기준) 을 로봇 자세로 로봇 좌표 (x 앞, y 왼쪽) 로 옮김.
      - 앞: 차체 앞 끝 (body_x[1]) 에서 gap 안, 옆으로 차체 반폭 + gap 안
      - 칸 쪽 옆: 차체 옆면 (body_w) 에서 gap 안, 앞뒤로 차체 길이 안 (side +1 = 오른쪽, -1 = 왼쪽, 0 = 안 봄)
      - side_gap (탐색: 계획의 장애물 여유 ObsParams.margin): 옆으로는 이 거리 안만 봄 (칸 쪽 옆, 앞 구역의 폭).
        옆에 주차된 물체는 멈출 이유가 아님 (12-08 사용자 요구): 비켜 가기는 lane_avoid, 여기는 닿기 직전과 길 앞만
      - 차체 안쪽 점 (자기 몸) 은 안 셈. 잡음 한 점으로 멈추지 않게 같은 스캔에서 min_pts 개 이상일 때만
      12-07 실물 확인 시험 (A·C -> B) 에서 탐색 중 차선을 칸 안쪽 연석 선으로 잘못 잡아 칸 C 의 핑키와 부딪힘.
      탐색에는 멈추는 장치가 없었음 -> 무엇을 잘못 따라가도 부딪히기 전에 멈추고 FAIL
      clearance: 앞 (차체 폭 안) / 칸 쪽 옆 (차체 길이 안) 가장 가까운 점까지 거리 (search_eval 이 주행 중 최소값을 표에
                 냄,
      guard_gap 값을 실제 간격을 보고 정하기 위함)
실행: 라이브러리 (slot_search_node 에서 호출, test_search_guard)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def guard_hit(pts, pose, op, side, gap=0.03, min_pts=2, side_gap=None):
    """Return a log text if lidar points (Nx2, start frame) come within gap of the body
    front or slot side.

    side_gap: sideways distance that counts (default = gap): the slot-side zone and the
              width of the front zone.
    """
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) == 0:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = pts - np.asarray(pose[:2], float)
    x, y = d @ [c, s], d @ [-s, c]  # 로봇 좌표 (앞, 왼쪽)
    rear, front, half = op.body_x[0], op.body_x[1], op.body_w
    wide = gap if side_gap is None else side_gap  # 옆으로 보는 거리
    ahead = (
        (x > front) & (x <= front + gap) & (np.abs(y) <= half + wide)
    )  # 앞 끝 바로 앞
    lat = -side * y  # 칸 쪽으로 (+)
    flank = (
        (lat > half) & (lat <= half + wide) & (x >= rear) & (x <= front)
        if side
        else np.zeros(len(x), bool)
    )
    for name, hit in (('front', ahead), ('slot side', flank)):
        if hit.sum() >= min_pts:
            k = np.flatnonzero(hit)
            gapx = (x[k] - front) if name == 'front' else (lat[k] - half)
            return (
                f'guard: object {float(gapx.min()) * 1000:.0f} mm from the body {name} '
                f'({int(hit.sum())} lidar points), stop'
            )
    return None


def clearance(pts, pose, op, side):
    """Return the smallest gap (m) from the body front / slot side to lidar points in
    those zones (inf if none).
    """
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) == 0:
        return math.inf
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = pts - np.asarray(pose[:2], float)
    x, y = d @ [c, s], d @ [-s, c]
    rear, front, half, lat = op.body_x[0], op.body_x[1], op.body_w, -side * y
    ahead = x[(x > front) & (np.abs(y) <= half)] - front  # 차체 폭 안 앞쪽
    flank = (
        (lat[(lat > half) & (x >= rear) & (x <= front)] - half)
        if side
        else np.array([])
    )
    return float(min(ahead.min(initial=math.inf), flank.min(initial=math.inf)))
