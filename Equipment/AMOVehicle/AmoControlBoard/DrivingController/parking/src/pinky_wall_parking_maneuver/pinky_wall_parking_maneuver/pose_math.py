"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/pose_math.py

자세 계산 한 곳 (ROS 없이 import 가능)

역할: 노드, 시험, bag 도구 (tools/real) 가 함께 쓰는 자세 계산. 자세 a o b 와 그 역, 쿼터니언 -> yaw, 메시지 시각 (s),
      메시지 시각의 odom (기록 보간), LaserScan -> 점. 메시지는 항목 이름만 봄 (ROS 메시지가 아니어도 됨).
실행: 라이브러리.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 삼각 함수

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 점 배열


def yaw_of(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def compose(a, b):
    """Return pose a o b, each (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])  # a 방향
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def relative(a, b):
    """Return pose b (x, y, yaw) seen from pose a: the inverse of compose, so a o result
    = b.
    """
    dx, dy, c, s = b[0] - a[0], b[1] - a[1], math.cos(a[2]), math.sin(a[2])
    return (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2])


def stamp(msg):
    """Return the header time of msg in seconds."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose_at(hist, t, latest):
    """Return the pose (x, y, yaw) at time t from hist rows (time, x, y, yaw), latest if
    t is before the history.

    A sensor message arrives late (camera over Wi-Fi: seconds), so its pose is the one
    at its own time stamp.
    """
    h = np.array(hist, dtype=float).reshape(-1, 4)
    if len(h) < 2 or t < h[0, 0]:  # 기록 없음 / 기록보다 오래됨
        return latest
    return tuple(
        float(np.interp(t, h[:, 0], col))
        for col in (h[:, 1], h[:, 2], np.unwrap(h[:, 3]))
    )


def scan_points(msg, sensor, near=None):
    """Return valid scan points (Nx2) in the frame where the lidar is at sensor (x, y,
    yaw).

    near: real lidar near-range table (cut, [(range, bias), ...]) as
          line_extraction.REAL_NEAR, None = off.
    """
    r = np.asarray(msg.ranges, dtype=float)  # 거리
    a = sensor[2] + msg.angle_min + msg.angle_increment * np.arange(len(r))  # 방향 각
    ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)  # 유효 점
    if near is not None:  # line_extraction 과 같은 보정
        cut, table = near
        ok &= r >= cut  # 너무 가까운 값 버림
        r_tab, d_tab = np.array(table).T
        r = r - np.interp(r, r_tab, d_tab, left=d_tab[0], right=0.0)
    return np.column_stack(
        [sensor[0] + r[ok] * np.cos(a[ok]), sensor[1] + r[ok] * np.sin(a[ok])]
    )
