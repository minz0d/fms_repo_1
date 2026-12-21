"""src/pinky_wall_parking_maneuver/test/test_lane_avoid.py

옆에 주차된 물체를 멈추지 않고 지나가는지 시험 (lane_avoid)

역할: 12-08 실물 (A·B 이웃 -> 칸 C): 칸 A 종이 블럭 (선 안쪽 10 mm) 옆에서 충돌 방지가 탐색을 멈춤. 사용자 요구 = 선 안쪽에
      주차된 물체는 그대로 지나가고, 선을 넘어 나온 물체는 비켜 가며, 옆 물체로 멈추지 않음.
      - 선 안쪽 물체: 한도 없음 (원래 옆 거리 그대로)
      - 선을 넘은 물체: 한도가 생기고, 그 한도로 달리면 need 간격으로 지나감
      - 길을 다 막은 벽: 피하지 않음 (앞 충돌 방지 몫)
      - 주행 흉내 (LaneKeep 조향 + side_limit, 탐색과 같은 순서): 선을 20 / 60 mm 넘은 물체 옆을 충돌 방지에 걸리지
        않고 지나가고, 지난 뒤 원래 옆 거리로 돌아옴. 선 안쪽 10 mm 물체는 옆 거리가 바뀌지 않음
실행: cd ~/pinky_wall_parking/src/pinky_wall_parking_maneuver && python3 -m pytest -q
        test/test_lane_avoid.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열
import pytest  # 여러 값

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_avoid import side_limit  # 시험 대상
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 선 기준 주행
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 차체 치수
from pinky_wall_parking_maneuver.search_guard import (
    clearance,  # 옆 간격
    guard_hit,  # 충돌 방지
)

OP, N = ObsParams(), np.array([0.0, -1.0])  # 칸 = 오른쪽 (-y)
NEED = OP.margin + 0.01  # 탐색과 같음 (여유 + 격자 한 칸)


def keeper():
    """Return a LaneKeep on a lane line along +x whose target is y = 0, and the y of the
    line center.
    """
    keep = LaneKeep(0.03, 1.5, side=1)
    keep.line = (0.0, N, 0.0)  # 목표 = 로봇 중심 y 0
    return keep, -keep.offset  # 선 중심 (선 폭 10 mm: 가장자리 = +-5 mm)


def block(center, over, x0=0.50, x1=0.73):
    """Return lidar cells of a parked box: face over (m) past the line's robot-side edge
    (negative = behind it).
    """
    face = center + 0.005 + over
    return np.array(
        [(x0 + 0.01 * k, face) for k in range(int(round((x1 - x0) / 0.01)) + 1)]
        + [(x0, face - 0.01 * k) for k in range(1, 8)]
    )


def limit(keep, occ, pose):
    return side_limit(occ, pose, keep.line, OP, NEED, keep.max_a, keep.cp.turn_radius)


@pytest.mark.parametrize('inside', [0.0, 0.010, 0.030])
def test_object_inside_the_line_gives_no_limit(inside):
    keep, edge = keeper()
    assert (
        limit(keep, block(edge, -0.010 - inside), (0.3, 0.0, 0.0)) is None
    )  # 선의 칸 쪽 가장자리에서 inside 안쪽


def test_object_over_the_line_gives_limit_with_need_clearance():
    keep, edge = keeper()
    occ = block(edge, 0.020)
    lim = limit(keep, occ, (0.3, 0.0, 0.0))
    assert lim is not None
    y = -lim  # n = -y
    assert abs(clearance(occ, (0.6, y, 0.0), OP, 1) - NEED) < 1e-6


def test_wall_across_the_path_is_not_avoided():
    keep, _ = keeper()
    wall = np.array([(0.5, -0.3 + 0.01 * k) for k in range(61)])  # 길 전체를 막음
    assert limit(keep, wall, (0.3, 0.0, 0.0)) is None


def drive(over):
    """Drive past the block like the search does; return (min side gap, guard texts, y
    past the block, y at end).
    """
    keep, edge = keeper()
    occ = block(edge, over)
    pose = [0.0, 0.0, 0.0]
    dt = 0.05
    gaps = []
    hits = []
    mid = None
    for k in range(int(1.6 / 0.03 / dt)):
        if k % 2 == 0:  # 스캔 10 Hz
            keep.limit = limit(keep, occ, pose)
            gaps.append(clearance(occ, pose, OP, 1))
            hits.append(guard_hit(occ, pose, OP, 1, 0.03, side_gap=OP.margin))
        w = keep.turn(pose)
        pose = [
            pose[0] + 0.03 * math.cos(pose[2]) * dt,
            pose[1] + 0.03 * math.sin(pose[2]) * dt,
            pose[2] + w * dt,
        ]
        if mid is None and pose[0] > 0.62:
            mid = pose[1]
    return min(gaps), [h for h in hits if h], mid, pose[1]


@pytest.mark.parametrize('over', [0.020, 0.060])
def test_drive_passes_object_over_the_line_without_stop(over):
    gap, hits, mid, end = drive(over)
    assert hits == [] and gap > OP.margin  # 안 멈춤, 닿지 않음
    assert mid > 0.005 and abs(end) < 0.005  # 비켜 갔다가 원래 옆 거리로


def test_drive_keeps_distance_for_object_inside_the_line():
    gap, hits, mid, end = drive(-0.020)
    assert hits == [] and abs(mid) < 1e-6 and abs(end) < 1e-6 and gap > 0.03
