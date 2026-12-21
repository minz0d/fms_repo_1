"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_fusion.py

카메라 칸 선 + 라이다 물체 칸 -> 평행 주차 칸 하나

역할: 바닥 지도의 선 (line_map.lines, 지도 좌표) 으로 칸 사각형을 정하고, 라이다가 본 물체 칸 (모양 무관) 으로 빈 칸만
      남긴다. ROS 미사용.
방법: docs/slot_fusion.md 참고.
실행: 라이브러리 (runs/fusion_eval.py, 주차 노드 탐색 모드에서 호출 예정)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.divider_memory import merge_close  # 가까운 값 묶기
from pinky_wall_parking_maneuver.fusion_params import (
    FusedSlot,  # 결과 칸
    FusionParams,  # 설정값
    inside_slot,
    why,
)
from pinky_wall_parking_maneuver.lane_frame import (
    classify,  # 나란한 선 / 수직인 선
    frame,  # 차선 쪽 선 좌표
)


def fuse(lines, robot, fp=None, diag=None, occ=None, mem=None, sure=None):
    """Return FusedSlot candidates (best first) from map lines and robot pose (x, y,
    yaw).

    If diag (dict) is given, it is filled with the reason for the result (see the module
    docstring).
    occ: points (Nx2, map) where the lidar saw something (any shape); a slot with such
         points inside is occupied. None = no lidar check (candidates are 'cam only').
    mem: DividerMemory (size_free only): also use dividers and curb width seen in
         earlier images.
    sure: map lines seen within the camera's sure range; if given, dividers are taken
          from these only.
    """
    fp = fp or FusionParams()
    fr = frame(lines, robot, fp)
    if fr is None:
        lim = math.cos(math.radians(fp.lane_deg))
        along = [
            s1 - s0 for th, d, s0, s1 in lines if abs(math.cos(th - robot[2])) >= lim
        ]
        why(
            diag,
            'no lane line',
            along=len(along),
            longest=round(max(along, default=0.0), 3),
        )
        return []
    e, n, t0, lane = fr
    par, per = classify(lines, e, n, t0, fp)
    par_w = par  # 칸 폭을 재는 나란한 선
    if sure is not None:
        # 앞뒤 경계·폭 = 믿을 거리 안에서 본 선만
        par_w, per = classify(sure, e, n, t0, fp)
    rel = math.remainder(math.atan2(e[1], e[0]) - robot[2], 2 * math.pi)  # 선 - 로봇
    info = {
        'lane_len': round(lane[1] - lane[0], 3),  # 진단: 고른 차선 쪽 선
        'lane_deg': round(math.degrees(rel), 1),
        'lane_p': [
            tuple(round(float(v) * 1000) for v in e * s + n * t0) for s in lane
        ],  # 양 끝점 (mm)
    }
    if fp.size_free:  # 잰 연석 선만 (가장 가까운 것)
        curb = [t for t in par if fp.wid_min <= t <= fp.wid_max]
        if curb:
            width, curb_src = min(curb), 'cam'
        elif mem is not None and mem.width() is not None:  # 전에 잰 폭
            width, curb_src = mem.width(), 'cam'
        else:
            why(diag, 'no curb line', par=len(par), **info)
            return []
    else:  # 표준 크기: 칸 폭은 늘 표준값, 잰 연석 선은 기록만 (12-13 실물 서브)
        curb = [t for t in par_w if abs(t - fp.width) < fp.tol_w]
        seen = min(curb, key=lambda t: abs(t - fp.width)) if curb else None
        width, curb_src = fp.width, 'std' if seen is None else f'std (cam {seen:.4f})'
    # 칸 띠에 걸친 나눔 선
    divs = sorted(s for s, ta, tb in per if tb > 0.0 and ta < width)
    if fp.size_free and mem is not None:  # + 지도에서 사라진 본 나눔 선
        divs = merge_close(divs + mem.divs(e), fp.div_merge)
    cands = []  # (s0, s1, 앞 출처, 뒤 출처)
    for a, b in zip(divs, divs[1:], strict=False):
        if fp.size_free:  # 간격 = 칸 k 개 (k 가 하나로 정해질 때)
            ks = [k for k in range(1, 6) if fp.len_min <= (b - a) / k <= fp.len_max]
            if len(ks) == 1:
                step, k = (b - a) / ks[0], ks[0]
                cands += [
                    (
                        a + i * step,
                        a + (i + 1) * step,
                        'cam' if i == 0 else 'pitch',
                        'cam' if i == k - 1 else 'pitch',
                    )
                    for i in range(k)
                ]
        elif abs(b - a - fp.length) < fp.tol_l:
            cands.append((a, b, 'cam', 'cam'))
    for s in [] if fp.size_free else divs:
        cands += [(s - fp.length, s, 'std', 'cam'), (s, s + fp.length, 'cam', 'std')]
    if not cands:
        why(diag, 'no raw cands', divs=len(divs), **info)
        return []
    in_lane = [
        q for q in cands if lane[0] - fp.tol_l <= q[0] and q[1] <= lane[1] + fp.tol_l
    ]
    free = in_lane
    if occ is not None and len(occ):  # 칸 안쪽에 라이다 점 = 찬 칸 (모양 무관)
        os_, ot = np.asarray(occ) @ e, np.asarray(occ) @ n - t0
        free = [
            q
            for q in in_lane
            if not inside_slot(os_, ot, q, width, fp.occ_margin).any()
        ]
    if not free:
        reason = 'occupied' if in_lane else 'outside lane'
        why(diag, reason, raw=len(cands), in_lane=len(in_lane), **info)
        return []
    check = (
        'cam only' if occ is None else 'cam+lidar'
    )  # 라이다 = 칸 안에 물체 없음 확인
    s_robot = float(np.array(robot[:2]) @ e)
    picked = sorted(
        free,
        key=lambda q: (
            (q[2] == 'cam') + (q[3] == 'cam'),
            -abs((q[0] + q[1]) / 2 - s_robot),
        ),
        reverse=True,
    )  # 카메라로 본 앞뒤 변 수 -> 로봇에서 가까운 것
    side = 1 if e[0] * n[1] - e[1] * n[0] < 0 else -1  # n 이 e 오른쪽이면 +1
    best = []  # 같은 칸은 가장 좋은 것만
    for s0, s1, near, far in picked:
        q = e * (s0 + s1) / 2 + n * (t0 + width / 2)
        f = FusedSlot(
            float(q[0]),
            float(q[1]),
            math.atan2(e[1], e[0]),
            s1 - s0 if fp.size_free else fp.length,  # 표준 크기: 길이도 표준값
            width,
            side,
            {'lane': 'cam', 'curb': curb_src, 'near': near, 'far': far, 'check': check},
        )
        if all(math.hypot(f.cx - g.cx, f.cy - g.cy) > fp.tol_l for g in best):
            best.append(f)
    why(diag, 'ok', cands=len(best))
    return best
