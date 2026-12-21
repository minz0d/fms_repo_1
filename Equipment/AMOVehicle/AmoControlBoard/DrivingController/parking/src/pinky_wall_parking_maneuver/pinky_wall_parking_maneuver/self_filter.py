"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/self_filter.py

라이다에 잡힌 자기 몸과 장애물 구분 (안전 정지용)

역할: 차체에 닿을 만큼 가까운 스캔 점을 고르고, 로봇 자기 부품 (예: 들린 앞판) 이 라이다를 가리면 알려 준다. ROS 미사용.
배경: 안전 정지 = "스캔 점이 차체 사각형 (+ 여유) 안". 실물 1호기에서 앞판이 들려 라이다 높이에 걸리자 그 판이
      36~63 mm 로 잡혔고, 대부분은 근거리 한도 (60 mm) 로 버려졌지만 가끔 60 mm 를 넘는 값이 차체 안 점이 되어
      장애물이 없는데 주행 중 정지함 (12-03 16:04, park8_rev). 가려진 방향은 라이다로 볼 수 없으므로 그대로 주행하면 안 됨.
방법: (로봇 몸을 스캔에서 걸러내는 self filter + 가려지면 일시 정지)
      - 깊이 = 점이 차체 사각형 가장자리에서 안쪽으로 들어온 거리 (스캔을 로봇 기준으로 계산, odom 을 쓰지 않음).
        바깥 물체는 차체 속으로 들어올 수 없으므로 깊이가 inner 보다 큰 점은 자기 몸. 그 빔은 hold 초 동안
        (앞뒤 pad 빔 포함) 자기 몸에 가려진 방향으로 본다. 자기 몸 판단에는 근거리 한도보다 가까운 값도 씀.
      - 닿음 (touching) = 가려지지 않은 빔의 점이 차체 사각형 + outer 안이면서 깊이 inner 이하 (가장자리 띠).
        점은 고정 좌표 (odom) 로 두고 지금 자세와 비교: 로봇이 다가가면 띠를 지나므로 놓치지 않음
        (0.04 m/s, 20 Hz 판정 = 한 번에 2 mm, 띠 폭 outer + inner).
      - 판정 (verdict): 가려진 빔이 min_beams 개 이상이면 "wait" (일시 정지, 가려진 방향을 알림). 가려짐이 풀리고
        닿는 점도 없는 상태가 resume 초 이어지면 "go" 로 돌아감 (조치하는 손이 가까이 있는 동안은 기다림).
        기다리는 동안 로봇이 slip (거리 m, 각도 rad) 넘게 움직였으면 경로에서 벗어난 것 -> "stop".
        가려지지 않았는데 닿는 점이 있으면 "stop" (장애물).
한계: 부품이 inner 보다 얕게만 읽히는 경우는 구분하지 못함 (장애물로 봄 = 멈추는 쪽).
      기다리는 동안 로봇을 들어 옮기면 odom 에 잡히지 않아 알 수 없음.
실행: 라이브러리 (slot_parallel_node 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 방향

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.obstacles import body_half  # 차체 반치수

SLIP = (0.005, math.radians(2.0))  # 미끄럼 한도 기본값 (m, rad)


class SelfFilter:
    """Pick scan points that may touch the body, leaving out returns from the robot's
    own parts.
    """

    def __init__(
        self,
        op,
        outer,
        near=None,
        inner=0.005,
        hold=1.0,
        pad=4,
        min_beams=4,
        resume=2.0,
        slip=SLIP,
    ):
        # 차체 (반길이, 반폭, 중심 x), 바깥 여유, 보정표
        self.half = body_half(op)
        self.outer = outer
        self.near = near
        # 띠 안쪽 폭 (m), 가림 유지 (s), 앞뒤 빔 수
        self.inner = inner
        self.hold = hold
        self.pad = pad
        # 가림 판정 빔 수, 재개 대기 (s), 움직임 한도
        self.min_beams = min_beams
        self.resume = resume
        self.slip = slip
        # 빔별 자기 몸 시각, 빔 방향, [멈춘 자세, 시각]
        self.last = None
        self.dirs = None
        self.paused = None

    def depth(self, pts):
        """Return how far (m) body-frame points (base_footprint) lie inside the body box
        (negative = outside).
        """
        hl, hw, off = self.half
        return np.minimum(hl - np.abs(pts[:, 0] - off), hw - np.abs(pts[:, 1]))

    def update(self, scan, lidar, pose, now):
        """Return the points (Nx2, frame of pose) that are not the robot itself, from
        one scan taken at pose.

        scan = LaserScan (ranges, angle_min, angle_increment, range_min, range_max),
        lidar = mount pose (x, y, yaw)
        in base_footprint, pose = robot (x, y, yaw), now = time (s).
        """
        r = np.asarray(scan.ranges, dtype=float)
        got = np.isfinite(r) & (r > 0.0)  # 값이 있는 빔 (한도 밖 포함)
        ok = (
            got & (r >= scan.range_min) & (r <= scan.range_max)
        )  # 쓸 수 있는 빔 (scan_points 와 같음)
        if self.near is not None:
            cut, table = self.near
            ok &= r >= cut
            r_tab, d_tab = np.array(table).T
            r = r - np.interp(r, r_tab, d_tab, left=d_tab[0], right=0.0)
        a = lidar[2] + scan.angle_min + scan.angle_increment * np.arange(len(r))
        pts = np.column_stack([lidar[0] + r * np.cos(a), lidar[1] + r * np.sin(a)])
        pts[~got] = np.inf  # 값 없는 빔 = 멀리
        own = self.depth(pts) > self.inner  # 차체 속 = 자기 몸
        if self.last is None or len(self.last) != len(r):
            self.last = np.full(len(r), -np.inf)
        self.dirs = np.degrees(
            np.arctan2(np.sin(a), np.cos(a))
        )  # 빔 방향 (정면 0, 왼쪽 +)
        self.last[own] = now
        own = now - self.last <= self.hold  # 최근에 자기 몸이 잡힌 빔
        hid = own.copy()
        for k in range(1, self.pad + 1):  # 앞뒤 빔까지 가림 (한 바퀴 이어짐)
            hid |= np.roll(own, k) | np.roll(own, -k)
        keep, (c, s) = pts[ok & ~hid], (math.cos(pose[2]), math.sin(pose[2]))
        return np.column_stack(
            [
                pose[0] + c * keep[:, 0] - s * keep[:, 1],
                pose[1] + s * keep[:, 0] + c * keep[:, 1],
            ]
        )

    def touching(self, pose, pts):
        """Return True if a kept point lies in the rim of the body at pose (box + outer,
        depth <= inner).
        """
        if pts is None or len(pts) == 0:
            return False
        d, (c, s) = np.asarray(pts) - pose[:2], (math.cos(pose[2]), math.sin(pose[2]))
        depth = self.depth(
            np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])
        )
        return bool(np.any((depth >= -self.outer) & (depth <= self.inner)))

    def blocked(self, now):
        """Return the (lo, hi) directions in deg from the front (+ left) hidden by the
        robot's own parts, or None.
        """
        own = (
            now - self.last <= self.hold if self.last is not None else np.zeros(0, bool)
        )
        return (
            (float(self.dirs[own].min()), float(self.dirs[own].max()))
            if own.sum() >= self.min_beams
            else None
        )

    def verdict(self, pose, pts, now):
        """Return (kind, say): kind = "go" / "wait" / "stop", say = what to announce
        when the state changes or None.
        """
        hid = self.blocked(now)
        if self.paused is None:
            if hid is not None:
                self.paused = [pose, now]  # 멈춘 자세, 마지막으로 가려지거나 닿은 시각
                return (
                    'wait',
                    'PAUSE lidar blocked by own part '
                    f'({hid[0]:+.0f}..{hid[1]:+.0f} deg from the front)',
                )
            return (
                ('stop', 'STOP scan point inside the body')
                if self.touching(pose, pts)
                else ('go', None)
            )
        at = self.paused[0]
        turn = math.remainder(pose[2] - self.paused[0][2], 2 * math.pi)
        if (
            math.hypot(pose[0] - at[0], pose[1] - at[1]) > self.slip[0]
            or abs(turn) > self.slip[1]
        ):
            return 'stop', 'FAIL moved while paused'
        if hid is not None or self.touching(pose, pts):
            self.paused[1] = now  # 아직 가려짐 / 손이 가까이 있음
        elif now - self.paused[1] >= self.resume:
            self.paused = None
            return 'go', 'RESUME'
        return 'wait', None
