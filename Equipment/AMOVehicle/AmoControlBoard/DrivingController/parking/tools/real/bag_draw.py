"""tools/real/bag_draw.py - bag 영상 (bag_video) 의 그리기 도구: 색, 한글 상태 이름, 글자, 좌표 -> 화면

역할: 위에서 본 판 그리기 (View: odom m -> 왼쪽 판 px, 10 cm 격자, rect: 사각형), 글자 (Writer: 한글은 PIL + 한글
      글꼴 (fc-match), 없으면 OpenCV 영어), 상태 이름 -> 한글 이름과 하는 일 (state_ko), 계획 경로를 전진·후진 구간으로
      나누기 (path_segments) 와 지금 위치 (track), 영상에 담을 시간 구간 (drive_span), 직각 탐색 재생
      (perp_eval) 의 지도 그림 (perp_map).
실행: 라이브러리 (bag_video 에서 호출).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 그리기
import numpy as np  # 배열

# --- 같은 폴더 도구 -----------------------------------------------------------------
from bag_decode import compose  # 자세 곱 (pose_math)

BODY_X, BODY_W = (-0.076, 0.042), 0.055  # 핑키 외곽 (base_footprint 기준, m)
W, H, MAP = 1280, 720, 720  # 영상 크기, 왼쪽 판 크기 (px)
COL = {
    'scan': (60, 60, 255),
    'trail': (255, 160, 80),
    'body': (240, 240, 240),
    'slot': (0, 210, 255),
    'path': (120, 230, 0),
    'rev': (200, 90, 255),
    'occ': (0, 140, 255),
    'grid': (60, 60, 60),
    'text': (235, 235, 235),
}  # BGR


def path_segments(path):
    """Split a planned path [(x, y, yaw)] into gears: list of (direction +1 forward / -1
    reverse, start, end index).
    """
    segs, cur, start = [], 0, 0
    for i in range(1, len(path)):
        dx, dy = path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]
        if math.hypot(dx, dy) < 1e-4:
            continue
        d = 1 if dx * math.cos(path[i][2]) + dy * math.sin(path[i][2]) >= 0 else -1
        if cur == 0:
            cur = d
        elif d != cur:
            segs.append((cur, start, i - 1))
            cur, start = d, i - 1
    if cur:
        segs.append((cur, start, len(path) - 1))
    return segs


def track(path, prog, pose, ahead=40):
    """Return the path index the robot is at: nearest point (position + heading) from
    prog to prog + ahead.
    """
    best, bi = 1e9, prog
    for i in range(prog, min(len(path), prog + ahead)):
        x, y, a = path[i]
        e = math.hypot(x - pose[0], y - pose[1]) + 0.02 * abs(
            math.remainder(a - pose[2], 2 * math.pi)
        )
        if e < best:
            best, bi = e, i
    return bi


class View:
    """World (odom, m) -> pixel in the left map square, fixed for the whole run."""

    def __init__(self, xs, ys, margin=0.25):
        x0 = min(xs) - margin
        x1 = max(xs) + margin
        y0 = min(ys) - margin
        y1 = max(ys) + margin
        self.k = (MAP - 20) / max(x1 - x0, y1 - y0)  # px / m
        self.cx, self.cy = (x0 + x1) / 2, (y0 + y1) / 2

    def px(self, x, y):  # 위 = +x (진행 방향), 왼쪽 = +y
        return int(round(MAP / 2 - (y - self.cy) * self.k)), int(
            round(MAP / 2 - (x - self.cx) * self.k)
        )

    def grid(self, img, step=0.1):
        half = MAP / 2 / self.k
        for v in np.arange(
            math.floor((self.cx - half) / step) * step, self.cx + half, step
        ):
            cv2.line(
                img,
                self.px(v, self.cy - half),
                self.px(v, self.cy + half),
                COL['grid'],
                1,
            )
        for v in np.arange(
            math.floor((self.cy - half) / step) * step, self.cy + half, step
        ):
            cv2.line(
                img,
                self.px(self.cx - half, v),
                self.px(self.cx + half, v),
                COL['grid'],
                1,
            )


def rect(view, img, pose, xs, hw, color, thick=2):
    pts = [
        compose(pose, (x, y, 0.0))
        for x, y in ((xs[0], -hw), (xs[1], -hw), (xs[1], hw), (xs[0], hw))
    ]
    cv2.polylines(
        img,
        [np.array([view.px(p[0], p[1]) for p in pts], np.int32)],
        True,
        color,
        thick,
        cv2.LINE_AA,
    )


def drive_span(ev, first, last, before=1.0, after=3.0):
    """Return (start, end): from 1 s before the first move command to 3 s after parking
    ends (DONE / FAIL).
    """
    moves = [t for t, (v, w) in ev['cmd'] if abs(v) > 1e-3 or abs(w) > 1e-3]
    if not moves:
        return first, last
    start = max(first, moves[0] - before)
    ends = [
        t for t, st in ev['park'] if t > start and st.split(' ')[0] in ('DONE', 'FAIL')
    ]
    ends = (
        ends
        or [t for t, st in ev['search'] if t > start and st in ('FAIL', 'END')]
        or [moves[-1]]
    )
    return start, min(last, ends[0] + after)


def perp_map(path, lines, cells, track, m0, divs):
    """Save a map top view of a perpendicular search (perp_eval): map dividers divs
    gray, seen lines (search frame, start = map pose m0) white, lidar cells red,
    robot track green.
    """
    s, x0, y0, w, h = 600, 0.3, 0.6, 1.5, 0.75
    img = np.full((int(h * s), int(w * s), 3), 40, np.uint8)

    def px(p, frame=m0):
        x, y, _ = compose(frame, (p[0], p[1], 0.0))
        return int((x - x0) * s), int((y0 + h - y) * s)

    for a, b in divs:
        cv2.line(img, px(a, (0.0, 0.0, 0.0)), px(b, (0.0, 0.0, 0.0)), (120,) * 3, 3)
    for th, d, s0, s1 in lines:
        e = np.array([math.cos(th), math.sin(th)])
        n = np.array([-math.sin(th), math.cos(th)])
        cv2.line(img, px(e * s0 + n * d), px(e * s1 + n * d), (255, 255, 255), 2)
    for p in cells:
        cv2.circle(img, px(p), 2, (0, 0, 255), -1)
    for a, b in zip(track[:-1], track[1:], strict=True):
        cv2.line(img, px(a), px(b), (0, 200, 0), 2)
    cv2.imwrite(path, img)
