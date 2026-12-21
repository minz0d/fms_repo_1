"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/fusion_params.py

칸 찾기 (slot_fusion) 설정값과 칸 자료

역할: 칸 합치기 (slot_fusion.fuse), 차선 고르기 (lane_frame), 차선 기준 (lane_ref), 나눔 선 기억
      (divider_memory) 이 함께 쓰는 설정값 FusionParams, 결과 칸 FusedSlot, 차선 기준을 실은 선 목록 Lines,
      결과 이유 기록 why, 칸 고르기 pick_along, 칸 안 물체 점 규칙 inside_slot
      (평행·직각·주차장 줄 칸 공용). ROS 미사용.
표준 칸 크기 (width, length) = 선 가운데 사이 간격. 카메라가 재는 선 위치가 선 (테이프) 가운데이고 칸 채움·이웃 칸 자리·
      경로 계획의 칸 선 상자가 모두 그 간격으로 계산하기 때문. 실물 판 = 안쪽 230 x 120 + 선 폭 10 = 240 x 130 mm
      (12-01 도면, 12-09 자 241 x 129.5). 다른 판 (시뮬 장면 = 선 가운데 230 x 120) 은 launch 인자
      slot_length / slot_width.
      값은 여기 한 곳: 탐색 노드·실물 launch 의 기본값, 도구 (search_eval, synth_search) 가 이 값을 읽음.
실행: 라이브러리
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import dataclass  # 파라미터 묶음


@dataclass
class FusionParams:
    width: float = 0.130  # 표준 칸 폭 = 차선 선 ~ 연석 선 가운데 간격 (m)
    length: float = 0.240  # 표준 칸 길이 = 나눔 선 가운데 간격 (m)
    tol_w: float = 0.025  # 폭 허용 (m)
    tol_l: float = 0.035  # 길이 허용 (m)
    min_lane: float = 0.15  # 차선 쪽 선 최소 길이 (m)
    par_deg: float = 10.0  # 나란함 / 수직 판정 (deg)
    lane_deg: float = 15.0  # 차선 쪽 선 = 로봇 진행 방향과 이 각도 안
    lane_merge: float = 0.010  # 기준 선과 이 안의 나란한 조각 = 같은 차선 쪽 선
    occ_margin: float = (
        0.010  # 칸 옆·뒤 안쪽 여유 (m, 이웃 물체 가장자리는 봐줌, inside_slot)
    )
    size_free: bool = False  # True = 표준 크기 없이 잰 네 변만
    len_min: float = 0.177  # size_free 칸 길이 하한 (로봇 118 x 1.5)
    len_max: float = 0.295  # size_free 칸 길이 상한 (로봇 x 2.5)
    wid_min: float = 0.120  # size_free 칸 폭 하한 (로봇 110 + 10 mm)
    wid_max: float = 0.220  # size_free 칸 폭 상한 (로봇 폭 x 2)
    div_merge: float = 0.015  # 기억: 이 안의 나눔 선 = 같은 선 (m)
    div_hits: int = 2  # 기억: 이만큼 본 나눔 선만 씀 (영상 수)
    lane_band: float = 0.015  # LaneRef: 기준 차선 띠 반폭 (m)
    ref_len: float = 0.25  # LaneRef: 기준을 정하고 옮기는 선 최소 길이 (m)
    ref_step: float = 0.002  # LaneRef: 한 장에 기준이 옆으로 옮겨 가는 한도 (m)
    ref_deg: float = 0.5  # LaneRef: 한 장에 기준 방향이 도는 한도 (deg)
    occ_min: int = 3  # LaneRef: 선 옆 물체 점 최소 수 (격자)
    ref_bad: int = 3  # LaneRef: 이만큼 연속 안 맞으면 기준 바꿈 (영상 수)
    inner_max: float = 0.06  # LaneRef: 기준 안쪽 이 안 긴 선 = 진짜 차선 (m)
    ref_same: float = 0.006  # LaneRef: 처음 기준, 같은 선 옆 허용 (m)
    ref_same_deg: float = 2.0  # LaneRef: 처음 기준, 같은 선 방향 허용 (deg)


@dataclass
class FusedSlot:
    cx: float  # 칸 중심 x (지도, m)
    cy: float  # 칸 중심 y (지도, m)
    yaw: float  # 칸 길이 방향 (rad)
    length: float  # 길이 (m)
    width: float  # 폭 (m)
    side: int  # +1 = 진행 방향 오른쪽
    src: dict  # 변별 출처 lane/curb/near/far


class Lines(list):
    """Map lines with the lane reference of LaneRef (lane_ref = (e, n, t0, (s0, s1)),
    None = nearest-line rule).
    """

    lane_ref = None


def inside_slot(along, across, span, depth, m):
    """Return the mask of object points inside a slot (any shape, one rule for every
    slot kind). along: point positions along the row, span = the two divider lines.
    across: distance from the entry line into the slot (0 ~ depth).
    The margin m (lidar cell size) forgives an edge on the three sides where a
    neighbour or a wall can stand (both dividers and the back line). The entry side has
    no margin: an object on the entry line stands in the slot.
    """
    return (
        (along > span[0] + m)
        & (along < span[1] - m)
        & (across >= 0)
        & (across < depth - m)
    )


def why(diag, reason, **counts):
    """Store the reason (and counts) of the last fuse() result in diag, if given."""
    if diag is not None:
        diag.clear()
        diag.update(reason=reason, **counts)


def pick_along(cands, n, need):
    """Return the n-th (1 = first) candidate with check == need along the lane
    direction, or None.
    """
    ok = sorted(
        (q for q in cands if q.src['check'] == need),
        key=lambda q: q.cx * math.cos(q.yaw) + q.cy * math.sin(q.yaw),
    )
    return ok[n - 1] if len(ok) >= n else None
