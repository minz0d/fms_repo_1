"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_seen.py

직각 줄 탐색 주행 (3b) 과, 탐색 중 본 선으로 주행·지도 자세 바로잡기 (LotBase 의 일부)

역할: 지도 자세는 출발 자리 + odom 변화라서 출발 때 놓인 오차 (방향 3 deg 면 1 m 에 52 mm) 가 그대로 남는다.
      탐색하는 동안 로봇이 실제로 본 선 (지도에 있는 선) 을 써서 바로잡는다. ROS 미사용.
      (lot_base.py 에서 나눔, 파일 200 줄 규칙)
- 탐색 시작 (start_search): 줄 옆에서 출발하면 탐색 선의 가장 가까운 점으로 (search_path). U 턴에서 오면
  탐색 선에 올라서는 구간 (join) 을 시작할 때 탐색 노드도 켬: 도는 동안에만 첫 칸 나눔 선이 카메라에 들어옴
  (회전 반경 때문에 선에 올라선 뒤엔 첫 선이 이미 화각 밖, 12-11 P1 후보 0 장). 그때 탐색 기준 자세는 로봇이
  아니라 탐색 선 (frames 로 노드에 넘김), 입구 선 따라가기는 선에 올라선 뒤부터 (joined).
  줄 옆 출발도 같음: 탐색 선에 닿는 점 (search_path) 을 지난 뒤부터. 그 전에는 나눔 선이 멀고 영상 가장자리라
  입구 선 방향이 장마다 바뀜 (12-14 메인 N2: 출발 0.5 s 에 따라가기가 켜져 출발 선 그대로 달림 -> 먼 선으로 확정,
  칸이 15 mm 치우침)
- 3b 탐색 주행 (keep_entrance / keep_step): perp_search 가 본 칸 입구 선에서 offset 만큼 떨어져 따라감
- 지도 자세 다시 맞추기 (anchor): 줄 탐색이 빈 칸 없이 끝나 지도 길 (U 턴) 로 넘어갈 때, 방금 따라간 선 기준으로
  옆 위치와 방향을 고침. 평행 줄 = slot_search 기록의 차선 쪽 선 (see_lane: 영상마다 본 끝점을 모아
  한 선으로 맞춤 = 한 장의 흔들림을 줄임), 직각 줄 = 따라간 입구 선 (마지막에 본 것).
  앞뒤 (선 방향) 위치는 선으로 알 수 없어 odom 값 그대로. 선을 못 봤으면 그대로 둠
  (12-11: 출발 방향 1.6 deg 오차를 안 고친 채 U 턴을 돌아 P 줄 첫 기둥 앞에서 감시 정지)
실행: 라이브러리 (lot_base, test_lot_seen)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향
from dataclasses import replace  # 탐색 속도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 선 옆 거리 맞추기
from pinky_wall_parking_maneuver.lot_route import forward  # 전진만 경로
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 곱
    relative,  # 상대 자세
)


def along(u, yaw):
    """Return unit direction u (2,) turned to point the way heading yaw goes."""
    u = np.asarray(u, float)
    return u if u @ (math.cos(yaw), math.sin(yaw)) >= 0 else -u


def fit(points):
    """Return (point, unit direction) of the least-squares line through points (N, 2),
    or None if they do not spread (fewer than two different points).
    """
    pts = np.asarray(points, float).reshape(-1, 2)
    if len(pts) < 2:
        return None
    mean = pts.mean(0)
    _, size, axes = np.linalg.svd(pts - mean)
    return (mean, axes[0]) if size[0] > 0.0 else None


def on_line(seen, known, pose, belief):
    """Return the pose (x, y, yaw) of the robot in the frame of known, from one line
    given in two frames: seen = (point (2,), unit direction (2,)) in the frame of pose
    (robot pose there), known = the same line in the other frame. Side distance and
    heading come from the line, the position along it from belief (pose in the frame
    of known before the correction).
    """
    (p, u), (q, w) = seen, known
    u, w = along(u, pose[2]), along(w, belief[2])
    d = np.asarray(pose[:2], float) - p
    side = float(u[0] * d[1] - u[1] * d[0])  # 선 왼쪽 + (m)
    turn = pose[2] - math.atan2(u[1], u[0])  # 선 방향에서 튼 각
    s = float(w @ (np.asarray(belief[:2], float) - q))  # 선 방향 위치 (odom 그대로)
    x, y = np.asarray(q, float) + w * s + np.array([-w[1], w[0]]) * side
    return float(x), float(y), math.remainder(math.atan2(w[1], w[0]) + turn, math.tau)


class LotSeen:
    """Lines seen while searching (mixin of LotBase, uses its attributes)."""

    def start_search(self, odom, join=None, end_ok=False, **extra):
        """3b: start the row's perp_search and drive its search line at search speed.
        join = (gears, map pose) of the U-turn leg that ends on the search line (file
        header), None = from beside the line. end_ok: no way left on the line (search
        again after a plan failure at the row end, slot_skip) = row end, not FAIL.
        """
        slow = replace(
            self.cp, v_max=self.cruise, v_slow=min(self.cp.v_slow, self.cruise)
        )
        if join is None:
            gears, self.join = self.search_path(odom, slow)
        else:
            gears, self.join = join
            rest = forward(self.to_odom(self.join), self.to_odom(self.line[1]), slow)
            gears = gears + rest if gears and rest else None
            self.frames.append((self.search_node, self.to_odom(self.join)))
        if not gears and end_ok:  # 줄 끝에서 다시 탐색: 남은 길 없음 = 줄 끝
            self.record('search_again', **extra)  # 판단 기록 (slot_skip)
            return self.after_row('no way left on the row (search again)', odom)
        self.asked = False  # 새 줄 탐색
        if gears:
            self.calls.append(f'{self.search_node}/start')
        self.drive(
            'PERP_SEARCH', 'search_start', gears, self.line[1], slow, rule='3b', **extra
        )

    def search_path(self, odom, cp):
        """Return (forward gears onto the 3b search line at the nearest reachable point
        (the camera sees the dividers only from it), then along it to its end; that
        point as a map pose), or (None, None).
        """
        end = self.line[1]
        u = np.array([np.cos(end[2]), np.sin(end[2])])
        back = float(u @ (np.array(end[:2]) - self.to_map(odom)[:2]))  # 지금 옆 -> 끝
        for k in np.arange(back, 0.0, -cp.step):  # 출발 옆에서 끝 쪽으로
            p = np.array(end[:2]) - u * k
            goal = (float(p[0]), float(p[1]), end[2])
            if gears := forward(odom, self.to_odom(goal), cp):
                rest = forward(self.to_odom(goal), self.to_odom(end), cp)
                return (gears + rest, goal) if rest else (None, None)
        return None, None

    def joined(self, odom):
        """Return True once the robot is on the search line: past the pose where its
        way there (U-turn leg or search_path) meets the line (True if there is none).
        """
        if self.join is None:
            return True
        j = self.to_odom(self.join)
        return bool(
            (np.array(odom[:2]) - j[:2]) @ (math.cos(j[2]), math.sin(j[2])) >= 0
        )

    def keep_entrance(self, ent, odom):
        """3b: follow the seen slot entrance line ent = (x, y, yaw, odom; perp_search)
        at the lane-keep offset from now on (odom alone drifts: start error 3 deg ->
        23 mm at 0.9 m, 12-10 P7_f_2 stopped beside a pillar).
        """
        yaw = ent[2]
        n = np.array([-np.sin(yaw), np.cos(yaw)])  # 선 법선, 칸 쪽으로 맞춤
        n = n if n @ (np.array(ent[:2]) - odom[:2]) > 0 else -n
        self.keep = self.keep or LaneKeep(self.cruise, 0.0)
        self.keep.line = (yaw, n, float(n @ np.array(ent[:2])) - self.offset)

    def keep_step(self, odom):
        """Return (v, w) along the entrance line, or None past the search end."""
        end = self.to_odom(self.line[1])
        if (np.array(odom[:2]) - end[:2]) @ (np.cos(end[2]), np.sin(end[2])) >= 0:
            return None  # 줄 끝 (지도 끝을 지남)
        return self.cruise, self.keep.turn(odom)

    def see_lane(self, rec, odom):
        """Keep the lane-side line ends of a slot_search record (search frame, with the
        robot pose there) as odom points: all of one search lie on the same line.
        """
        if rec.get('lane') and rec.get('pose') and odom is not None:
            self.seen += [
                compose(odom, relative(rec['pose'], (*p, 0.0)))[:2] for p in rec['lane']
            ]

    def anchor(self, odom):
        """Re-anchor the map pose on the line followed in the search that just ended
        (file header); record the correction. No line seen = unchanged.
        """
        if self.search:  # 직각: 따라간 선 = 입구 선에서 offset (지도 = 탐색 선)
            if self.keep is None:
                return
            yaw, n, d = self.keep.line
            seen = (n * d, np.array([math.cos(yaw), math.sin(yaw)]))
            end = self.line[1]
            known = (np.array(end[:2]), np.array([math.cos(end[2]), math.sin(end[2])]))
        else:  # 평행: 차선 쪽 선 (탐색 내내 본 끝점 모두에 맞춘 선)
            lane = self.lot.rows[self.row].lane
            seen, known = fit(self.seen), fit(lane)
            if seen is None:
                return
        old = self.to_map(odom)
        self.start, self.odom0 = on_line(seen, known, odom, old), odom
        self.pose = self.start
        self.record(
            'anchor',
            rule='map pose from the line followed in the search',
            before=[round(float(v), 4) for v in old],
        )
