"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/floor_lines.py

영상 한 장의 바닥 직선을 믿을 거리에서 자르고, 두 끝이 진짜 선 끝인지 표시

역할: ArrowEye.look 이 화살표 한 바퀴의 엿보기 (lot_free_peek) 에 내보내는 바닥 선. ROS 미사용.
      12-16 실물 peek_x2_1: 두 끝이 모두 믿을 거리 (far) 안인 선만 내보냈더니, 진행 방향으로 길게 뻗은 평행
      줄 차로 선은 한 번도 안 나왔고 (501 장 중 0), 화면 가장자리에서 잘린 나눔 선 끝이 입구로 읽혀 옆 거리가
      0.128~0.185 m 로 흩어졌다 (tools/real/peek_rows_check.py).
방법: - 맞춘 직선 (line_fit.fit_lines) 중 far 보다 먼 부분은 잘라 냄 (두 끝 모두 멀면 버림). 자른 끝은
        선 끝이 아님
      - 남은 끝마다: 선 방향으로 바깥 min_len (선 뽑기가 잡는 가장 짧은 선) 자리가 믿을 거리 안 + 화면 안 +
        물체에 안 가려졌으면 = 그 너머 바닥이 보이는데 선이 없음 = 진짜 끝. 아니면 (화면 끝, 가림, 먼 곳)
        보이는 끝일 뿐 (입구로 쓰면 안 됨)
실행: 라이브러리 (arrow_find.ArrowEye.look, test_floor_lines)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점


def seen_floor(cam, lp, far, occ, x, y):
    """Return True if the ground point (x, y, robot frame) is in the trusted range,
    in the image and not hidden by an object (occ = occluder_mask pixels).
    """
    if not (lp.near <= x <= far and abs(y) <= lp.side):
        return False
    (u, v), ok = (q[0] for q in cam.pixel(np.array([[x, y]])))
    w, h = cam.size
    if not (ok and 0.0 <= u <= w - 1 and 0.0 <= v <= h - 1):
        return False
    return occ is None or not occ[int(round(v)), int(round(u))]


def clip_far(a, b, far):
    """Return the segment a-b cut at x = far ((a, b, cut_a, cut_b)), None if wholly
    beyond.
    """
    (ax, ay), (bx, by) = a, b
    if ax > far and bx > far:
        return None
    ca, cb = ax > far, bx > far
    if ca or cb:
        k = (far - ax) / (bx - ax)
        q = (far, ay + k * (by - ay))
        a, b = (q, b) if ca else (a, q)
    return a, b, ca, cb


def floor_lines(lines, cam, lp, far, occ=None):
    """Return [((x0, y0), (x1, y1), (end0, end1))] (robot frame, m) of fitted lines
    [(theta, d, s0, s1)]: cut at the trusted range far, end = True where the line
    truly ends there (the floor just past it is seen and has no line).
    """
    out = []
    for th, d, s0, s1 in lines:
        e, n = (math.cos(th), math.sin(th)), (-math.sin(th), math.cos(th))
        a, b = ((e[0] * v + n[0] * d, e[1] * v + n[1] * d) for v in (s0, s1))
        got = clip_far(a, b, far)
        if got is None:
            continue
        a, b, ca, cb = got
        ends = []
        for p, q, cut in ((a, b, ca), (b, a, cb)):
            dx, dy = p[0] - q[0], p[1] - q[1]
            k = lp.min_len / max(math.hypot(dx, dy), 1e-9)
            past = (p[0] + dx * k, p[1] + dy * k)  # 선 바깥 바닥
            ends.append(not cut and seen_floor(cam, lp, far, occ, *past))
        out.append((tuple(a), tuple(b), tuple(ends)))
    return out
