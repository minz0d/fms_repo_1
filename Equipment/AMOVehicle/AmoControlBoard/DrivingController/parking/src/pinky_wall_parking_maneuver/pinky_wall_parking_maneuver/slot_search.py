"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/slot_search.py

평행 칸 안 움직임 탐색 (출차 역순, 마무리 정렬)

역할: 앞뒤에 차가 선 평행 칸 안에서 차량식 움직임 조합을 찾는다. ROS 미사용. slot_parallel 에서 호출.
방법: docs/slot_search.md 참고.
실행: 라이브러리 (칸 Slot, 파라미터 SlotParams 는 slot_parallel 에 있음).
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 자세·상자 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.inslot_bfs import bfs, chain
from pinky_wall_parking_maneuver.obstacles import sat_hit
from pinky_wall_parking_maneuver.stroke_batch import (
    batch_strokes,  # 여러 노드 움직임 한 번에
)


class InSlot:
    """Moves inside one slot (slot frame): reversed unpark and final alignment."""

    def __init__(self, slot, neighbors, op, sp):
        self.slot, self.op, self.sp = slot, op, sp  # 칸, 차체 치수, 파라미터
        self.hl = (op.body_x[1] - op.body_x[0]) / 2  # 차체 반길이
        self.off = (op.body_x[0] + op.body_x[1]) / 2  # 차체 중심 x (base 기준)
        self.goal = (-self.off, 0.0, 0.0)  # 주차 자세 (차체 중심 = 칸 중심)
        m, boxes = sp.margin, []  # 여유, 장애물
        for b in neighbors:
            x, y, a = slot.to_slot((b.cx, b.cy, b.yaw))  # 이웃 (칸 좌표)
            boxes.append((x, y, math.cos(a), math.sin(a), b.hl + m, b.hw + m))
        curb = -sp.width / 2 + sp.curb_margin - 0.5  # 연석 상자 중심 (선 안쪽 여유)
        boxes.append((0.0, curb, 1.0, 0.0, 2.0, 0.5))
        if sp.keep_lines:  # 칸 선 넘지 않기: 앞뒤 이웃 칸 (선 중심)
            lm = sp.line_margin  # 칸 선 여유 (칸 쪽으로 늘림)
            hx = sp.length / 2 + lm / 2  # 이웃 칸 상자 반길이
            boxes += [
                (sx - math.copysign(lm / 2, sx), 0.0, 1.0, 0.0, hx, sp.width / 2)
                for sx in (-sp.length, sp.length)
            ]
        # 장애물, 이 위면 빠져나옴 (차선 쪽 선)
        self.boxes = boxes
        self.top = sp.width / 2 + m
        # 상자 배열 (6, 1, M), 움직임 점 수
        self.bx = np.array(boxes).T[:, None, :]
        self.n = 0
        r = np.hypot(self.bx[4, 0], self.bx[5, 0]) + math.hypot(
            self.hl, op.body_w
        )  # 상자 + 차체 둘레 반지름
        # 차체 중심이 이 범위 밖이면 못 닿음 (2, M)
        self.lo = self.bx[:2, 0] - r
        self.hi = self.bx[:2, 0] + r
        while self.n * sp.ds < sp.reach:  # 한 번 움직임 최대 점 수
            self.n += 1

    def body(self, p):
        """Return the body box (cx, cy, cos, sin, hl, hw) at slot pose p."""
        c, s = math.cos(p[2]), math.sin(p[2])  # 방향
        return (p[0] + self.off * c, p[1] + self.off * s, c, s, self.hl, self.op.body_w)

    def hit(self, p):
        """Return True if the pose breaks the angle limit or the body overlaps a
        neighbor or the curb.
        """
        return abs(p[2]) > self.sp.max_yaw or any(
            sat_hit(self.body(p), b) for b in self.boxes
        )

    def deep(self, p):
        """Return True if the body center at p is inside the slot band (below the lane
        line, within the length).
        """
        r = self.body(p)  # 내 차체
        return r[1] < self.top and abs(r[0]) < self.sp.length / 2

    def hits(self, cx, cy, c, s, th):
        """Return a bool array: the pose breaks the angle limit or the body overlaps a
        box (array SAT).
        """
        near = (
            (self.hi[0] >= cx.min())
            & (self.lo[0] <= cx.max())
            & (self.hi[1] >= cy.min())
            & (self.lo[1] <= cy.max())
        )
        cx, cy, c, s = (
            cx[:, None],
            cy[:, None],
            c[:, None],
            s[:, None],
        )  # 차체 중심·방향 (N, 1)
        bx, by, bc, bs, bl, bw = self.bx[:, :, near]  # 닿을 수 있는 상자만 (1, M')
        # 중심 차, 차체 반치수
        dx = bx - cx
        dy = by - cy
        hl = self.hl
        hw = self.op.body_w
        # 상대 각 |cos|, |sin|
        cc = np.abs(c * bc + s * bs)
        cs = np.abs(c * bs - s * bc)
        sep = (
            (
                np.abs(dx * c + dy * s) > hl + bl * cc + bw * cs
            )  # 분리 축: 차체 길이 방향
            | (np.abs(dy * c - dx * s) > hw + bl * cs + bw * cc)  # 차체 폭 방향
            | (np.abs(dx * bc + dy * bs) > hl * cc + hw * cs + bl)  # 상자 길이 방향
            | (np.abs(dy * bc - dx * bs) > hl * cs + hw * cc + bw)
        )  # 상자 폭 방향
        return (np.abs(th) > self.sp.max_yaw) | ~sep.all(axis=1)

    def strokes(self, p, d, ks):
        """Return [(poses, first out index or None), ...]: one move per curvature in ks
        (gear d), every ds to a hit.
        """
        return [(pts.tolist(), fo) for pts, fo in batch_strokes(self, [(p, d, ks)])[0]]

    chain = staticmethod(chain)  # 노드 -> 움직임 목록 (inslot_bfs)

    def search(self, start, done, timeout, max_nodes, extra=None, min_n=1, first=None):
        """Breadth-first search from start (see inslot_bfs.bfs); moves or None."""
        return bfs(self, start, done, timeout, max_nodes, extra, min_n, first)

    def park(self):
        """Return park moves in world [(world poses, gear), ...] (reversed unpark), or
        None.
        """

        def done(pts, fo, d, k, node):  # fo = 처음 빠져나온 점
            return (
                fo if fo is not None and d == -self.sp.entry_gear and node[4] else None
            )

        if self.hit(self.goal):
            return None
        moves = self.search(
            self.goal,
            done,
            self.sp.timeout,
            self.sp.max_nodes,  # 출차 (첫 움직임 = 직진)
            first=None if self.sp.style == 'video' else (0.0,),
        )
        if moves is None:
            return None
        out, prev = [], self.goal  # 결과, 이전 끝점
        for pts, d in moves:
            out.append(([prev] + pts, d))
            prev = pts[-1]
        return [
            ([self.slot.to_world(p) for p in pts[::-1]], -d) for pts, d in out[::-1]
        ]

    def aligned(self, p):
        """Return True if slot pose p is within the parking tolerance."""
        return (
            abs(p[2]) <= self.sp.tol_yaw
            and abs(p[1]) <= self.sp.tol_y
            and abs(p[0] - self.goal[0]) <= self.sp.tol_x
        )

    def align(self, world_pose):
        """Return moves in world from world_pose to the parking tolerance, [] if already
        there, or None.
        """
        start = self.slot.to_slot(world_pose)  # 칸 좌표 자세
        if self.aligned(start):
            return []
        m = max(1, round(self.sp.align_min / self.sp.ds))  # 최소 움직임 점 수

        def lengths(pts, d, k, p):
            n0 = round(abs(p[2]) * self.sp.radius / self.sp.ds)  # 방향 0 이 되는 점 수
            ns = [n0] if k != 0 and d * k * p[2] < 0 else []  # 방향 0 길이
            return [
                n for n in ns + [m, m * 3 // 2, 2 * m] if m <= n <= len(pts)
            ]  # + 최소 길이 배수

        def done(pts, fo, d, k, node):
            ns = lengths(pts, d, k, node[0]) + [len(pts), len(pts) // 2]  # 확인할 끝 점
            return next(
                (n - 1 for n in ns if n >= m and self.aligned(pts[n - 1])), None
            )

        moves = self.search(
            start, done, self.sp.align_timeout, self.sp.align_max_nodes, lengths, m
        )  # 정렬
        if moves is None:
            return None
        out, prev = [], start  # 결과, 이전 끝점
        for pts, d in moves:
            out.append(([self.slot.to_world(p) for p in [prev] + pts], d))
            prev = pts[-1]
        return out
