"""Message helpers for the ROS adapters: poses, odometry history, paths."""

from __future__ import annotations

import bisect
import math
from collections import deque

from amode_drive.geometry import Point, Pose, apply_all, offset


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_of(msg_pose) -> Pose:
    p = msg_pose.position
    return p.x, p.y, yaw_of(msg_pose.orientation)


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def xy(point) -> Point:
    """x, y of a Point, Point32 or Pose."""
    p = getattr(point, 'position', point)
    return float(p.x), float(p.y)


class OdomHistory:
    """Recent odometry poses by time, to place camera data taken earlier."""

    def __init__(self, seconds: float = 2.0) -> None:
        self.seconds = seconds
        self.t: deque[float] = deque()
        self.pose: deque[Pose] = deque()

    def add(self, t: float, pose: Pose) -> None:
        self.t.append(t)
        self.pose.append(pose)
        while self.t and self.t[0] < t - self.seconds:
            self.t.popleft()
            self.pose.popleft()

    @property
    def latest(self) -> Pose | None:
        return self.pose[-1] if self.pose else None

    def at(self, t: float) -> Pose | None:
        """Pose closest to time t; the latest one if t is out of range."""
        if not self.t:
            return None
        if t < self.t[0] - 0.05 or t > self.t[-1] + 0.2:
            return self.pose[-1]
        i = min(bisect.bisect_left(list(self.t), t), len(self.t) - 1)
        if i > 0 and abs(self.t[i - 1] - t) < abs(self.t[i] - t):
            i -= 1
        return self.pose[i]


def to_odom(
    pts: list[Point], frame: str, odom_frame: str, base_pose: Pose | None
) -> list[Point] | None:
    """Points in the odom frame, from odom or from the base frame."""
    if frame in ('', odom_frame):
        return pts
    if base_pose is None:
        return None
    return apply_all(base_pose, pts)


def _centre(msg) -> list[Point] | None:
    """Lane centre of a LocalPath, or of a LaneObservation: its centerline, or
    one boundary shifted half a lane width in (a corner hides the other)."""
    if not hasattr(msg, 'centerline'):
        ok = msg.valid and len(msg.points) >= 3
        return [xy(q) for q in msg.points] if ok else None
    if msg.centerline.valid and len(msg.centerline.points) >= 3:
        return [xy(q) for q in msg.centerline.points]
    half = (msg.lane_width_m or 0.19) / 2
    for side in (msg.left_boundary, msg.right_boundary):
        if side.valid and len(side.points) >= 3:
            # Its left/right label is unsure in a corner. The robot is in the
            # lane, so the lane centre lies on the robot's side of the line.
            line = [xy(q) for q in side.points]
            return offset(line, half if _robot_left_of(line) else -half)
    return None


def _robot_left_of(line: list[Point]) -> bool:
    """Whether the robot (base origin) is left of the line's direction, at
    the line point nearest to it."""
    i = min(range(len(line)), key=lambda k: math.hypot(*line[k]))
    (ax, ay), (bx, by) = line[max(i - 1, 0)], line[min(i + 1, len(line) - 1)]
    return (bx - ax) * (0.0 - ay) - (by - ay) * (0.0 - ax) > 0.0


def lane_points(msg, odom: OdomHistory, base_frame: str, odom_frame: str):
    """Odom frame lane centre (see _centre); None when there is none."""
    pts = _centre(msg)
    if pts is None:
        return None
    frame = msg.header.frame_id.lstrip('/')
    frame = 'base' if frame.endswith(base_frame) else frame
    base = odom.at(stamp_s(msg.header.stamp))
    return to_odom(pts, frame, odom_frame, base)


def path_msg(pts: list[Point], frame: str, stamp):
    """nav_msgs/Path through the points (orientation left at identity)."""
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    msg = Path()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    for x, y in pts:
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.w = 1.0
        msg.poses.append(ps)
    return msg


def lane_subscriptions(node, topic: str, seen_topic: str) -> None:
    """node.on_lane gets the vision stack's local path, node.on_seen its lane."""
    try:
        from amode_vision_msgs.msg import LaneObservation, LocalPath
    except ImportError:
        node.get_logger().error('amode_vision_msgs missing: map-only driving')
        return
    from rclpy.qos import qos_profile_sensor_data as sd  # Vision is best effort.

    node.create_subscription(LocalPath, topic, node.on_lane, sd)
    node.create_subscription(LaneObservation, seen_topic, node.on_seen, sd)
