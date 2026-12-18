"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lane_frame.py

지도 선에서 차선 쪽 선 고르기와 칸 좌표

역할: 지도 선 (line_map.lines) 중 차선 쪽 선을 골라 (pick) 그 방향 e, 칸 쪽 법선 n, 옆 위치 t0, 보인 구간을 내고
      (frame), 나머지 선을 그 좌표에서 나란한 선 / 수직인 선으로 나눈다 (classify). ROS 미사용.
방법: 차선 쪽 선은 로봇 진행 방향과 lane_deg 안으로 나란한 선 중 로봇에서 선분까지 가장 가까운 선.
      차선 기준 (Lines.lane_ref, lane_ref.LaneRef) 이 있으면 그 띠 (+- lane_band) 안의 선 중 가장 길게 보인
      선을 고르고 (차선 바로 옆 이웃 물체 밑면·흰 무늬가 띠 안의 짧은 조각이 되어 가장 가까운 선으로 뽑히면 차선이 짧게 끝나 줄 끝으로
      멈추던 문제, 12-09 메인 PC AC_B_r_near_1), 못 보면 기준 차선 그대로.
      고른 선과 lane_merge 안의 나란한 조각은 같은 선으로 묶음 (거리 = 길이 가중 평균, 보인 구간 = 합집합).
실행: 라이브러리 (slot_fusion, lane_ref, divider_memory, lane_keep, row_end, search_record 에서
      호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터


def pick(lines, robot, fp, ref=None):
    """Return (theta, d, r, s0, s1, dist) of the lane-side line candidate, or None.

    Without ref: the along-line nearest to robot. ref (e, n, t0, ...): only lines
    parallel to e (lane_deg) whose middle is within lane_band of t0 are candidates, and
    the longest of them is chosen (the lane runs along the row, an edge of a parked
    object near the lane is at most one slot long).
    """
    best, lim, p = None, math.cos(math.radians(fp.lane_deg)), np.array(robot[:2])
    for th, d, s0, s1 in lines:
        m = np.array([-math.sin(th), math.cos(th)])
        u = np.array([math.cos(th), math.sin(th)])
        r = m @ p - d  # 로봇 -> 선 (부호 있는 거리)
        q = m * d + u * min(s1, max(s0, float(u @ p)))  # 선분 위 가장 가까운 점
        dist = float(np.hypot(*(p - q)))  # 로봇 -> 선분 거리
        if ref is None:
            along = abs(math.cos(th - robot[2])) >= lim  # 진행 방향과 나란함
        else:  # 기준 선과 나란하고 그 띠 안
            mid = m * d + u * (s0 + s1) / 2
            along = (
                abs(u @ ref[0]) >= lim
                and abs(float(mid @ ref[1]) - ref[2]) <= fp.lane_band
            )
        if not along or s1 - s0 < fp.min_lane:
            continue
        if best is None or (
            s1 - s0 > best[4] - best[3] if ref is not None else dist < best[5]
        ):
            best = (th, d, r, s0, s1, dist)  # 기준 있으면 가장 긴 선
    return best


def frame(lines, robot, fp):
    """Return (e, n, t0, lane s-range) of the lane-side line whose segment is nearest to
    robot (x, y, yaw).

    If lines carries a lane reference (Lines.lane_ref from LaneRef): the longest line in
    its band is chosen (direction and position are still those of the chosen line), and
    if none is seen the reference lane itself is returned.
    """
    ref = getattr(lines, 'lane_ref', None)
    best = pick(lines, robot, fp, ref)
    if best is None:
        return (
            None if ref is None else (ref[0], ref[1], ref[2], ref[3])
        )  # 못 보면 마지막 차선 그대로
    th, d, r = best[:3]
    u = np.array([math.cos(th), math.sin(th)])
    flip = u @ [math.cos(robot[2]), math.sin(robot[2])] < 0  # 로봇 진행 방향 쪽으로
    e = -u if flip else u  # 방향·위치는 그 장에서 본 선 (기준은 고르기만)
    n = -math.copysign(1.0, r) * np.array(
        [-math.sin(th), math.cos(th)]
    )  # 로봇 반대쪽 = 칸 쪽
    t_best = float(
        n @ (np.array([-math.sin(th), math.cos(th)]) * d + u * (best[3] + best[4]) / 2)
    )
    segs = []
    for th2, d2, a0, a1 in lines:  # 같은 차선 쪽 선 조각 묶기
        u2 = np.array([math.cos(th2), math.sin(th2)])
        m2 = np.array([-math.sin(th2), math.cos(th2)]) * d2
        p0, p1 = m2 + u2 * a0, m2 + u2 * a1  # 끝점
        if (
            abs(u2 @ n) < math.sin(math.radians(fp.par_deg))
            and abs((p0 + p1) / 2 @ n - t_best) < fp.lane_merge
        ):
            segs.append(
                (
                    float((p0 + p1) / 2 @ n),
                    a1 - a0,
                    sorted((float(p0 @ e), float(p1 @ e))),
                )
            )
    t0 = sum(t * w for t, w, _ in segs) / sum(w for _, w, _ in segs)  # 길이 가중 평균
    return e, n, t0, (min(q[0] for _, _, q in segs), max(q[1] for _, _, q in segs))


def classify(lines, e, n, t0, fp):
    """Return (t of parallel lines, (s, t-range) of perpendicular lines) in the slot
    frame.
    """
    par, per = [], []
    for th, d, s0, s1 in lines:
        u = np.array([math.cos(th), math.sin(th)])
        m = np.array([-math.sin(th), math.cos(th)]) * d
        a, b = m + u * s0, m + u * s1  # 끝점
        if abs(u @ n) < math.sin(math.radians(fp.par_deg)):
            par.append(float((a + b) / 2 @ n - t0))
        elif abs(u @ e) < math.sin(math.radians(fp.par_deg)):
            ta, tb = sorted((a @ n - t0, b @ n - t0))
            per.append((float((a + b) / 2 @ e), ta, tb))
    return par, per
