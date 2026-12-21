"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_lines.py

칸 선 계산 (이웃 칸 상자, 선 넘은 깊이)

역할: keep_lines 의 앞뒤 이웃 칸 상자 (line_boxes), 차체가 이웃 칸으로 들어간 깊이 (line_intrusion), 칸 폭 방향 선을
      넘은 깊이 (side_overshoot) 를 계산한다. (slot_parallel.py 에서 나눔, 파일 200 줄 규칙)
"""

import math  # 각도

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import (
    Obb,  # 상자
    robot_obb,  # 내 차체
)


def side_overshoot(pose, slot, sp, op):
    """Return how far (m) the body crosses the lane-side or curb-side line of the slot
    (0 if inside).
    """
    ys = [
        slot.to_slot((x, y, 0.0))[1] for x, y in robot_obb(pose, op).corners()
    ]  # 칸 좌표 폭 방향
    return max(0.0, max(ys) - sp.width / 2, -min(ys) - sp.width / 2)


def line_boxes(slot, sp):
    """Return the front / rear neighbor slot rectangles (world Obb, line centers) if
    keep_lines, else []. No rectangle at an end in sp.open_ends (no neighbor slot).
    """
    if not sp.keep_lines:
        return []
    m = sp.line_margin  # 이웃 칸 상자를 칸 쪽으로 m 늘림
    return [
        Obb(
            *slot.to_world((sx - math.copysign(m / 2, sx), 0.0, 0.0)),
            sp.length / 2 + m / 2,
            sp.width / 2,
        )
        for sx in (-sp.length, sp.length)
        if math.copysign(1, sx) not in sp.open_ends
    ]


def line_intrusion(pose, slot, sp, op):
    """Return how far (m) the body at pose enters the front / rear neighbor slots (0 if
    it does not). An end in sp.open_ends has no neighbor slot and is not counted.
    """
    pts = [
        slot.to_slot((x, y, 0))[:2] for x, y in robot_obb(pose, op).corners()
    ]  # 차체 모서리
    for s in (1.0, -1.0):  # 칸 띠 |y| <= 폭/2 로 자르기
        out = []
        for p, q in zip(pts, pts[1:] + pts[:1], strict=False):
            fp, fq = s * p[1] - sp.width / 2, s * q[1] - sp.width / 2  # <= 0 = 띠 안
            if fp <= 0.0:
                out.append(p)
            if fp * fq < 0.0:  # 띠 경계를 지나는 변
                t = fp / (fp - fq)
                out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
        pts = out
        if not pts:
            return 0.0
    ends = [k for k in (-1, 1) if k not in sp.open_ends]  # 이웃 칸이 있는 끝
    deep = [k * x - sp.length / 2 for x, _ in pts for k in ends]  # 나눔 선 밖 깊이
    return max([0.0, *deep])
