"""tools/real/search_trace.py - 탐색 한 장의 판단을 한 줄 글로 (search_eval --trace)

역할: 영상 한 장을 처리한 뒤, 기준 차선 (로봇 기준 방향, 옆 거리), 지도 선 수 (전체 -> LaneRef 가 남긴 수), 가장 가까운
      나란한 선 (옆 거리, 길이, 그 선 옆 라이다 물체 점 수와 옆 거리 범위), 칸 후보 수와 첫 후보, 연속 후보 수를 한 줄로 낸다.
실행: 라이브러리 (search_eval 에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 패키지 ---------------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import pick  # 가장 가까운 나란한 선


def trace_text(core, odom):
    """Return one trace line for the image just processed by core (SearchCore) at robot
    pose odom.
    """
    ref, raw, occ_pts, cands = core.lane.ref, core.raw, core.occ, core.cands
    best = cands[0] if cands else None
    rtxt = (
        'ref -'
        if ref is None
        else (
            f'ref {math.degrees(math.atan2(ref[0][1], ref[0][0]) - odom[2]):+5.1f} deg '
            f'{(ref[2] - float(ref[1] @ np.array(odom[:2]))) * 1000:4.0f} mm'
        )
    )
    btxt = (
        'cand -'
        if best is None
        else (
            f'cand ({best.cx * 1000:4.0f}, {best.cy * 1000:4.0f}) '
            f'{math.degrees(best.yaw):+5.1f} deg {best.src["check"]}'
        )
    )
    # 가장 가까운 나란한 선과 그 옆 물체 점
    near = pick(raw, odom, core.fp)
    ntxt = 'near -'
    if near is not None:
        u = np.array([math.cos(near[0]), math.sin(near[0])])
        m = np.array([-math.sin(near[0]), math.cos(near[0])])
        nn, oc = -math.copysign(1.0, near[2]) * m, occ_pts  # 칸 쪽
        lat = (oc @ nn - float(nn @ (m * near[1])))[
            (oc @ u >= near[3]) & (oc @ u <= near[4])
        ] * 1000
        lat = lat[np.abs(lat) <= 145]
        side = (
            f'occ {len(lat)} ({lat.min():+.0f}~{lat.max():+.0f} mm)'
            if len(lat)
            else 'occ 0'
        )
        ntxt = (
            f'near {abs(near[2]) * 1000:4.0f} mm len '
            f'{(near[4] - near[3]) * 1000:4.0f} {side}'
        )
    return (
        f'x {odom[0] * 1000:4.0f} | {rtxt} | lines {len(raw)}->{len(core.lines)} '
        f'{ntxt} | {len(cands)} {btxt} | hits {len(core.hits)}'
    )
