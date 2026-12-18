"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lane_ref.py

탐색 중 차선 쪽 선 기준 (LaneRef)

역할: 탐색 동안 어느 선이 차선인지 기억해, 바닥 반사 조각이나 연석 선을 차선으로 잡지 않게 한다. ROS 미사용.
방법: docs/lane_ref.md 참고.
실행: 라이브러리 (slot_search_node, tools/real/search_eval.py 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.fusion_params import Lines  # 차선 기준을 실은 선 목록
from pinky_wall_parking_maneuver.lane_car import car_ok, lidar_ok
from pinky_wall_parking_maneuver.lane_frame import (
    frame,  # 차선 쪽 선 좌표
    pick,  # 차선 쪽 선 고르기
)


class LaneRef:
    """Keep the lane-side line: drop along-lines on its robot side (floor reflections)
    and pick the lane in its band.

    The reference is set only from a lane line at least ref_len long and then follows
    the seen lane line slowly (ref_step per image sideways, ref_deg per image in
    direction), so one wobbly image can not move it.
    A wrong reference is undone with the lidar object points (occ, any shape): most
    points beside the seen part of the lane must not be on its robot side (car_ok).
    Lines that fail are not taken as the reference, a reference that fails ref_bad
    images in a row is dropped (picked again), and a long along-line up to inner_max
    past the reference on the slot side for ref_bad images in a row (the real lane, the
    reference was a reflection) becomes the reference.
    note: text of the last change (None if none in this image). unseen(robot): distance
          driven without the lane.
    """

    def __init__(self, fp):
        self.fp, self.ref = fp, None  # (e, n, t0, 보인 구간) 기준 차선 쪽 선
        self.bad, self.inner = 0, 0  # 연속 수
        self.seen_s, self.note = None, None  # 마지막 본 자리, 알림
        self.cand, self.stable = None, 0  # 처음 기준 후보 (방향, 가운데 점), 연속 수

    def first(self, lines, robot, occ):
        """Return (frame or None, lines to use) for the first reference.

        The frame is given once the nearest along-line that agrees with the lidar
        objects is at least ref_len long and stayed the same line (ref_same_deg,
        ref_same) for ref_bad images in a row. If the nearest along-line of the old rule
        is one that the objects rule out, the lines are returned without the ruled out
        ones.
        """
        fp, ok = self.fp, lidar_ok(lines, robot, occ, self.fp)
        near = pick(lines, robot, fp)
        use = (
            lines if near is None or near[:2] + near[3:5] in ok else ok
        )  # 예전 규칙이 고를 선이 빠졌으면 뺀 목록
        fr = frame(ok, robot, fp)
        if fr is None or fr[3][1] - fr[3][0] < fp.ref_len:  # 충분히 긴 선으로만
            self.cand, self.stable = None, 0
            return None, use
        e, n, t, (s0, s1) = fr
        mid, same = e * (s0 + s1) / 2 + n * t, False
        if self.cand is not None:  # 앞 장과 같은 선인가
            e0, p0 = self.cand
            same = (
                abs(e0[0] * e[1] - e0[1] * e[0])
                <= math.sin(math.radians(fp.ref_same_deg))
                and abs(float((p0 - mid) @ n)) <= fp.ref_same
            )
        self.cand, self.stable = (e, mid), self.stable + 1 if same else 1
        return (fr if self.stable >= fp.ref_bad else None), use

    def clean(self, lines, robot, occ=None):
        """Return map lines (Lines with lane_ref) without along-lines reaching lane_band
        past the reference lane.
        """
        self.note = None
        return self.apply(lines, robot, occ)

    def apply(self, lines, robot, occ):
        """Do the work of clean (called again after the reference moved, keeping
        note).
        """
        fp = self.fp
        if self.ref is not None:  # 물체 점과 안 맞는 기준은 버림
            self.bad = (
                0
                if car_ok(
                    self.fp, self.ref[0], self.ref[1], self.ref[2], self.ref[3], occ
                )
                else self.bad + 1
            )
            if self.bad >= fp.ref_bad:
                self.note = (
                    'lane ref dropped: lidar objects beside it are on its robot side'
                )
                self.ref = None
                self.bad = 0
                self.inner = 0
                self.cand = None
                self.stable = 0
        if self.ref is None:  # 처음: 가장 가까운 선 (이웃과 맞는 것)
            fr, use = self.first(lines, robot, occ)
            if fr is not None:
                self.ref, self.seen_s = (
                    (fr[0], fr[1], fr[2], fr[3]),
                    float(fr[0] @ np.asarray(robot[:2])),
                )
            return use
        e, n, t, _ = self.ref
        lim, out, inner, own = math.cos(math.radians(fp.lane_deg)), Lines(), None, 0.0
        for ln in lines:
            th, d, s0, s1 = ln
            u = np.array([math.cos(th), math.sin(th)])
            m = np.array([-math.sin(th), math.cos(th)]) * d
            if (
                abs(u @ e) >= lim
                and min((m + u * s0) @ n, (m + u * s1) @ n) - t < -fp.lane_band
            ):
                continue  # 차선보다 로봇 쪽 = 바닥 반사 조각
            out.append(ln)
            dt = float((m + u * (s0 + s1) / 2) @ n) - t
            if abs(u @ e) < lim:
                continue
            if abs(dt) <= fp.lane_band:
                own = max(own, s1 - s0)  # 기준 띠 안 가장 긴 선
            elif (
                s1 - s0 >= fp.ref_len
                and dt <= fp.inner_max
                and (inner is None or s1 - s0 > inner[2])
            ):
                ends = sorted((float((m + u * s0) @ e), float((m + u * s1) @ e)))
                if car_ok(self.fp, e, n, t + dt, ends, occ):
                    inner = (dt, ends, s1 - s0)  # 기준 바로 안쪽 긴 선
        self.inner = (
            self.inner + 1 if inner is not None and inner[2] > own else 0
        )  # 띠 안 선보다 길 때만 (긴 쪽 = 차선)
        if self.inner >= fp.ref_bad:  # 기준이 반사였음 -> 진짜 차선으로
            self.note = (
                f'lane ref moved {inner[0] * 1000:.0f} mm to the longer line on the '
                'slot side'
            )
            self.ref, self.inner = (e, n, t + inner[0], tuple(inner[1])), 0
            return self.apply(lines, robot, occ)
        out.lane_ref = self.ref
        best = pick(out, robot, fp, self.ref)
        if best is not None:
            self.follow(best, robot, frame(out, robot, fp)[3])
            out.lane_ref, self.seen_s = (
                self.ref,
                float(self.ref[0] @ np.asarray(robot[:2])),
            )
        return out

    def unseen(self, robot):
        """Return the distance (m) driven along the lane since the lane line was last
        seen (0 before the first).
        """
        return (
            0.0
            if self.ref is None
            else max(0.0, float(self.ref[0] @ np.asarray(robot[:2])) - self.seen_s)
        )

    def follow(self, best, robot, span):
        """Move the reference toward the seen lane line: at most ref_deg in direction
        and ref_step sideways.
        """
        fp, (e, n, t, _) = self.fp, self.ref
        th, d, _, s0, s1, _ = best
        if s1 - s0 < fp.ref_len:  # 짧은 선은 보인 구간만
            self.ref = (e, n, t, span)
            return
        u = np.array([math.cos(th), math.sin(th)])
        m = np.array([-math.sin(th), math.cos(th)])
        ue = u if u @ e >= 0 else -u  # 기준 진행 방향 쪽으로
        a = math.atan2(
            e[0] * ue[1] - e[1] * ue[0], float(e @ ue)
        )  # 기준 -> 선 방향 차이
        a = max(-math.radians(fp.ref_deg), min(math.radians(fp.ref_deg), a))
        c, sn = math.cos(a), math.sin(a)
        p = (
            e * float(e @ np.asarray(robot[:2])) + n * t
        )  # 로봇 옆 기준 선 위 점 (돌릴 중심)
        e2 = np.array([c * e[0] - sn * e[1], sn * e[0] + c * e[1]])
        n2 = np.array([c * n[0] - sn * n[1], sn * n[0] + c * n[1]])
        t2 = float(n2 @ p)
        q = m * d + u * float(u @ p)  # 본 선 위 로봇 옆 점
        dt = max(-fp.ref_step, min(fp.ref_step, float(n2 @ q) - t2))
        self.ref = (e2, n2, t2 + dt, span)
