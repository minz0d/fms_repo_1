"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/perp_find.py

카메라 선 지도에서 직각 칸 후보 찾기 (3b)

역할: 직각 칸 줄 앞 차로를 달리며 쌓은 선 지도 (LineMap.lines, 탐색 출발 기준 = 진행 +x) 에서 칸 쪽 나눔 선을
      찾아 직각 칸 후보를 낸다. ROS 미사용.
방법: 1. 나눔 선 = 진행 방향에 수직 (fp.par_deg 안) 이고 칸 쪽 (side: +1 오른쪽 = -y) 에 있는 선.
         입구 끝 q0 = 차로에서 가까운 끝 (칸 쪽으로 잰 거리), 위치 x = 선 가운데
      2. 이웃한 두 나눔 선 간격이 칸 폭 (width) 에서 fp.tol_w 안 = 칸. 직각 칸은 입구에 선이 없어 차선 쪽 선
         기준을 쓸 수 없음 (평행 칸 찾기와 다른 점)
      3. 칸 중심 = 두 선 가운데, 입구 = 두 선 입구 끝 중 차로에 가까운 쪽 (선의 차로 쪽 일부를 못 보면 끝이
         안쪽으로 밀릴 뿐 바깥으로 나오지 않음), 깊이 = 표준 깊이 (depth), 방향 = 입구 -> 안쪽
      4. 빈 칸 = 칸 안 (옆 나눔 선·뒤쪽은 fp.occ_margin 여유, 입구 쪽은 여유 없음) 에 라이다 물체 점이 없음
         (fusion_params.inside_slot = 평행 칸과 같은 규칙, 모양 무관)
         + 라이다 빛이 칸 가운데를 지나간 것을 봄 (seen, ray_seen). 점이 없는 것만으로는 빈 칸이 아님:
         칸 앞 기둥이 핑키 (스캔 높이에선 작은 원통) 를 가리면 점이 없어도 차가 있음 (12-10 P3_f)
좌표: 탐색 출발 기준 m, rad
실행: 라이브러리 (perp_search_core, test_perp_find)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
from dataclasses import dataclass  # 후보 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점

# --- 내부 모듈 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import inside_slot  # 칸 안 물체 점 규칙


@dataclass
class PerpCand:
    cx: float  # 칸 중심 x (m)
    cy: float  # 칸 중심 y (m)
    yaw: float  # 입구 -> 안쪽 (rad)
    x0: float  # 진행 방향 뒤 나눔 선 x (m)
    x1: float  # 앞 나눔 선 x (m)
    q0: float  # 입구 (칸 쪽으로 잰 거리, m)
    free: bool  # 라이다 물체 점 없음 + 빛이 가운데를 지나감


def dividers(lines, side, fp):
    """Return [(x, q_near, q_far)] of the lines across the travel (+x) direction on
    the slot side, sorted by x. lines: (theta, d, s0, s1) in the search frame.
    """
    out = []
    for th, d, s0, s1 in lines:
        if abs(math.cos(th)) > math.sin(math.radians(fp.par_deg)):
            continue  # 진행 방향에 수직이 아님
        e, n = (
            np.array([math.cos(th), math.sin(th)]),
            np.array([-math.sin(th), math.cos(th)]),
        )
        p0, p1 = e * s0 + n * d, e * s1 + n * d
        q = sorted((-side * float(p0[1]), -side * float(p1[1])))  # 칸 쪽으로 잰 거리
        if q[0] > 0.0:  # 차로를 넘지 않고 칸 쪽에만
            out.append((float(p0[0] + p1[0]) / 2, q[0], q[1]))
    return sorted(out)


def find_perp(lines, side, width, depth, fp, occ=None, seen=None):
    """Return PerpCand list (travel order) between neighboring dividers width apart.

    side: +1 slots on the right of the travel direction, -1 left. occ: lidar object
    points (Nx2) in the same frame. seen: callable (x, y) -> True when lidar rays
    passed there often enough (None = not required).
    """
    occ = np.zeros((0, 2)) if occ is None or not len(occ) else np.asarray(occ)
    divs, out = dividers(lines, side, fp), []
    for (xa, qa, _), (xb, qb, _) in zip(divs, divs[1:], strict=False):
        if abs((xb - xa) - width) > fp.tol_w:
            continue
        q0, m = min(qa, qb), fp.occ_margin
        oq = -side * occ[:, 1]  # 물체 점의 칸 쪽 거리
        inside = inside_slot(occ[:, 0], oq - q0, (xa, xb), depth, m)
        cx, cy = (xa + xb) / 2, -side * (q0 + depth / 2)
        looked = seen is None or seen((cx, cy))  # 빛이 가운데를 지나감 = 비어 있음을 봄
        out.append(
            PerpCand(
                cx,
                cy,
                math.atan2(-side, 0.0),
                xa,
                xb,
                q0,
                looked and not np.any(inside),
            )
        )
    return out


def entrance(lines, cands, side, fp):
    """Return the slot entrance line (x, y, yaw) in the search frame, or None: yaw =
    across the dividers (their mean direction, travel +x side), point = the candidates'
    entrances (q0, the closer divider end of each pair). Used to keep the search drive
    at the lane-keep offset from it (lot_drive).
    """
    if not cands:
        return None
    ths = [
        th
        for th, *_ in lines
        if abs(math.cos(th)) <= math.sin(math.radians(fp.par_deg))
    ]  # 나눔 선 (dividers 와 같은 조건)
    yaw = float(np.mean([math.remainder(th - math.pi / 2, math.pi) for th in ths]))
    x = float(np.mean([c.cx for c in cands]))
    y = float(np.mean([-side * c.q0 for c in cands]))
    return x, y, yaw
