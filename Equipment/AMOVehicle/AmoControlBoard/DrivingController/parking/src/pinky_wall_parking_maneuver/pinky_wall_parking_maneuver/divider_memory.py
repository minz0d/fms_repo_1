"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/divider_memory.py

탐색 중 본 나눔 선과 연석 폭 기억

역할: size_free (표준 칸 크기 없이) 칸 찾기에서, 지도에서 사라진 나눔 선과 잰 연석 폭을 기억해 slot_fusion.fuse 에 준다.
      merge_close 는 가까운 값을 평균으로 묶음 (fuse 도 씀). ROS 미사용.
방법:
        DividerMemory (mem) 를 넘기면: 지도에서 사라진 나눔 선 (div_hits 번 이상 본 것) 과 연석 폭 (중간값) 도 씀.
        이웃 나눔 선 간격이 칸 하나 길이 범위를 넘으면 칸 k 개로 나눔 (len_min ~ len_max 에 맞는 k 가 하나일 때만,
        나눈 자리의 변 출처 = pitch). 안 보인 나눔 선 (예: 이웃 물체에 가려짐) 자리를 잰 간격으로 정함
실행: 라이브러리 (slot_fusion, slot_search_node, tools/real/search_eval.py 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_frame import (
    classify,  # 나란한 선 / 수직인 선
    frame,  # 차선 쪽 선 좌표
)


def merge_close(vals, tol):
    """Return sorted values with neighbors closer than tol replaced by their mean."""
    out = []
    for v in sorted(vals):
        if out and v - out[-1][-1] < tol:
            out[-1].append(v)
        else:
            out.append([v])
    return [sum(g) / len(g) for g in out]


class DividerMemory:
    """Remember divider lines (where they cross the lane-side line) and curb widths seen
    during one search.
    """

    def __init__(self, fp):
        self.fp, self.pts, self.widths = fp, [], []  # [x, y, 본 수], 잰 폭

    def update(self, lines, robot):
        """Add the dividers and curb width of the current map lines (size_free
        rules).
        """
        fr = frame(lines, robot, self.fp)
        if fr is None:
            return
        e, n, t0, _ = fr
        par, per = classify(lines, e, n, t0, self.fp)
        curb = [t for t in par if self.fp.wid_min <= t <= self.fp.wid_max]
        if curb:
            self.widths.append(min(curb))
        lim = min(curb) if curb else self.fp.wid_max
        for s in merge_close(
            [s for s, ta, tb in per if tb > 0.0 and ta < lim], self.fp.div_merge
        ):
            p = e * s + n * t0  # 나눔 선 x 차선 쪽 선
            near = [
                q
                for q in self.pts
                if math.hypot(q[0] - p[0], q[1] - p[1]) < self.fp.div_merge
            ]
            if near:
                q = near[0]
                q[0] = (q[0] * q[2] + p[0]) / (q[2] + 1)
                q[1] = (q[1] * q[2] + p[1]) / (q[2] + 1)
                q[2] = q[2] + 1
            else:
                self.pts.append([float(p[0]), float(p[1]), 1])

    def divs(self, e):
        """Return the lane-direction positions (s along e) of dividers seen at least
        div_hits times.
        """
        return [
            float(np.array(q[:2]) @ e) for q in self.pts if q[2] >= self.fp.div_hits
        ]

    def width(self):
        """Return the median measured curb width, or None."""
        return float(np.median(self.widths)) if self.widths else None
