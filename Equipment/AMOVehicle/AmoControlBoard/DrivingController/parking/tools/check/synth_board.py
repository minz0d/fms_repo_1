"""tools/check/synth_board.py

가상 탐색 주행의 판: 실물 판 치수의 칸 선, 카메라로 그린 영상, 찬 칸 라이다 격자

역할: synth_search.py 가 쓰는 판 그리기 (synth_search.py 에서 나눔, 파일 200 줄 규칙).
"""

# --- 표준 라이브러리 --------------------------------------------------------------
import math

# --- 외부 라이브러리 --------------------------------------------------------------
import numpy as np

# 줄 시작 x, 칸 길이·폭, 로봇 -> 차선 (m)
X0 = 0.25
LEN = 0.240
WID = 0.130
OFF = 0.0786
LINE = 0.010  # 선 폭 (m)
SS = 2  # 영상 초표본 배수


def board():
    """Return the board lines [((ax, ay), (bx, by)), ...] (lane, curb, four dividers)
    and the lane / curb y.
    """
    yl, yc = -OFF, -OFF - WID
    ends = [((X0, yl), (X0 + 3 * LEN, yl)), ((X0, yc), (X0 + 3 * LEN, yc))]
    return ends + [((X0 + k * LEN, yc), (X0 + k * LEN, yl)) for k in range(4)], yl, yc


def render(cam, pose):
    """Return the RGB image of the board lines (white on dark) seen by cam from robot
    pose (x, y, yaw).
    """
    v, u = np.mgrid[0 : 480 * SS, 0 : 640 * SS]
    g, ok = cam.ground((u.ravel() + 0.5) / SS - 0.5, (v.ravel() + 0.5) / SS - 0.5)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wx, wy = pose[0] + c * g[:, 0] - s * g[:, 1], pose[1] + s * g[:, 0] + c * g[:, 1]
    hit = np.zeros(len(g), bool)
    for (ax, ay), (bx, by) in board()[0]:
        n = math.hypot(bx - ax, by - ay)
        ex, ey = (bx - ax) / n, (by - ay) / n
        t, d = (wx - ax) * ex + (wy - ay) * ey, -(wx - ax) * ey + (wy - ay) * ex
        hit |= (t >= -LINE / 2) & (t <= n + LINE / 2) & (np.abs(d) <= LINE / 2)
    hit &= ok & (np.hypot(g[:, 0], g[:, 1]) < 3.0)  # 바닥을 보는 광선만
    img = np.where(hit, 235.0, 40.0).reshape(480, SS, 640, SS).mean(axis=(1, 3))
    return np.repeat(img[:, :, None], 3, axis=2).astype(np.uint8)


class Still:
    """Stand-in for LidarView: object cells in the two occupied slots, no occluders."""

    cell = 0.01

    def __init__(self, free):
        yl = board()[1]
        self.pts = np.array(
            [
                (X0 + k * LEN + LEN / 2 + dx, yl - WID / 2 + dy)
                for k in range(3)
                if k != free
                for dx in np.arange(-0.05, 0.051, 0.01)
                for dy in np.arange(-0.03, 0.031, 0.01)
            ]
        )

    def occupied(self):
        return self.pts

    def occluders(self, pose, tall=1.0):
        return []
