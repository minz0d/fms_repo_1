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
      5. 가려진 나눔 선 (hidden_side, clear 를 받을 때만): 낮은 카메라는 앞 칸 물체 뒤의 나눔 선을 못 봄
         (12-14 실물 N2: 앞 칸 의자가 N2 의 가까운 선을 가려 쌍이 없었음). 본 나눔 선에서 로봇 쪽 (지나온
         쪽) 으로 칸 폭만큼 떨어진 선을 못 봤고, 그 사이에 본 선이 없고, 그 자리를 선 없는 바닥으로 본 적이
         없고 (clear), 그 앞 칸에 라이다 물체가 있으면 (가린 물체) 그 자리에 선이 있다고 보고 후보로 냄.
         빈 칸 판정은 4 와 같음. 가린 물체가 없으면 채우지 않음 (줄 시작 앞 빈 바닥은 칸이 아님)
      6. 입구 선 (entrance): 입구 끝 앞 (차로 쪽) 이 선 없는 바닥으로 보인 (clear = 끝이 진짜 끝) 나눔 선의
         입구 끝 평균. 후보가 있어도 같음: 후보 입구 (q0) 는 선의 차로 쪽 일부를 못 보면 안쪽으로 밀림
         (12-15 젯슨 rear_1: 44 mm 조각의 끝을 입구로 써 70 mm 안쪽 -> 탐색 주행이 칸 쪽으로 붙어 입구 52 mm
         에서 멈춤 -> 주차 계획 출발이 옆 칸 금지 상자에 닿아 실패). clear 가 없으면 예전처럼 후보 입구 평균.
         한계: 끝이 보인 나눔 선이 없는 장은 입구 선이 없어 앞 장의 선 그대로 (lot_seen.keep_entrance)
좌표: 탐색 출발 기준 m, rad
실행: 라이브러리 (perp_search_core, test_perp_search, test_perp_hidden)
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
    one: bool = False  # 나눔 선 하나 + 칸 폭으로 채운 후보 (가려진 선)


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


def one_cand(xa, xb, q0, side, depth, fp, occ, seen, one=False):
    """Return the PerpCand between divider positions xa < xb with entrance q0."""
    oq = -side * occ[:, 1]  # 물체 점의 칸 쪽 거리
    inside = inside_slot(occ[:, 0], oq - q0, (xa, xb), depth, fp.occ_margin)
    cx, cy = (xa + xb) / 2, -side * (q0 + depth / 2)
    looked = seen is None or seen((cx, cy))  # 빛이 가운데를 지나감 = 비어 있음을 봄
    free = bool(looked and not np.any(inside))
    return PerpCand(cx, cy, math.atan2(-side, 0.0), xa, xb, q0, free, one)


def hidden_side(divs, side, width, depth, fp, occ, clear):
    """Return [(xa, xb, q0)] of slots whose robot-side divider (xa = xb - width) is
    hidden behind an object in the slot before it (file header 5). clear: callable
    (point, unit direction, dist) -> True when that floor was seen with no line.
    """
    out, oq = [], -side * occ[:, 1]
    for xb, q0, q1 in divs:
        xa = xb - width
        if any(xa - fp.tol_w < x < xb for x, _, _ in divs):
            continue  # 그 자리·사이에 본 선이 있음 = 쌍 규칙이 판단
        if clear((xa, -side * q0), (0.0, -side), q1 - q0):
            continue  # 그 자리를 선 없는 바닥으로 봄 = 선이 없음
        before = inside_slot(occ[:, 0], oq - q0, (xa - width, xa), depth, fp.occ_margin)
        if np.any(before):  # 앞 칸의 물체가 가림
            out.append((xa, xb, q0))
    return out


def find_perp(lines, side, width, depth, fp, occ=None, seen=None, clear=None):
    """Return PerpCand list (travel order) between neighboring dividers width apart,
    plus slots with one divider hidden behind an object when clear is given.

    side: +1 slots on the right of the travel direction, -1 left. occ: lidar object
    points (Nx2) in the same frame. seen: callable (x, y) -> True when lidar rays
    passed there often enough (None = not required). clear: see hidden_side.
    """
    occ = np.zeros((0, 2)) if occ is None or not len(occ) else np.asarray(occ)
    divs, out = dividers(lines, side, fp), []
    for (xa, qa, _), (xb, qb, _) in zip(divs, divs[1:], strict=False):
        if abs((xb - xa) - width) <= fp.tol_w:
            out.append(one_cand(xa, xb, min(qa, qb), side, depth, fp, occ, seen))
    if clear is not None:
        for xa, xb, q0 in hidden_side(divs, side, width, depth, fp, occ, clear):
            out.append(one_cand(xa, xb, q0, side, depth, fp, occ, seen, True))
    return sorted(out, key=lambda c: c.cx)


def entrance(lines, cands, side, fp, clear=None):
    """Return the slot entrance line (x, y, yaw) in the search frame, or None: yaw =
    across the dividers (their mean direction, travel +x side), point = the entrance
    ends of the dividers whose end is a seen end (clear, file header 6); without clear
    the candidates' entrances (q0). Used to keep the search drive at the lane-keep
    offset from it (lot_drive).
    """
    if clear is None:
        pts = [(c.cx, c.q0) for c in cands]
    else:
        pts = [
            (x, q0)
            for x, q0, _ in dividers(lines, side, fp)
            if clear((x, -side * q0), (0.0, side), fp.tol_w)
        ]  # 입구 끝에서 차로 쪽 바닥을 봄 (선 위치 허용 값만큼) = 끝이 덮이지 않음
    if not pts:
        return None
    ths = [
        th
        for th, *_ in lines
        if abs(math.cos(th)) <= math.sin(math.radians(fp.par_deg))
    ]  # 나눔 선 (dividers 와 같은 조건)
    yaw = float(np.mean([math.remainder(th - math.pi / 2, math.pi) for th in ths]))
    x, q = np.mean(pts, axis=0)
    return float(x), float(-side * q), yaw
