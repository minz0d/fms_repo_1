"""Read-only scan conversion with finite, exact-time planar transforms."""

import math

import numpy as np


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw(q):
    values = [q.x, q.y, q.z, q.w]
    if (
        not all(math.isfinite(v) for v in values)
        or not 0.99 <= sum(v * v for v in values) <= 1.01
        or abs(q.x) > 0.01
        or abs(q.y) > 0.01
    ):
        raise ValueError('invalid_planar_quaternion')
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_xyyaw(pose):
    result = (pose.position.x, pose.position.y, yaw(pose.orientation))
    if not all(math.isfinite(v) for v in result):
        raise ValueError('nonfinite_pose')
    return result


def scan_in_base(scan, transform, maximum=4.0, beams=360):
    angle = yaw(transform.rotation)
    if not all(
        math.isfinite(v)
        for v in [
            transform.translation.x,
            transform.translation.y,
            scan.angle_min,
            scan.angle_increment,
            scan.range_min,
            scan.range_max,
        ]
    ):
        raise ValueError('nonfinite_scan_metadata')
    if scan.angle_increment <= 0 or not 0 <= scan.range_min < scan.range_max:
        raise ValueError('invalid_scan_metadata')
    distances = np.asarray(scan.ranges, dtype=float)
    indices = np.flatnonzero(
        np.isfinite(distances)
        & (distances >= scan.range_min)
        & (distances <= min(maximum, scan.range_max))
    )
    if len(indices) > beams:
        indices = indices[np.linspace(0, len(indices) - 1, beams).astype(int)]
    angles = scan.angle_min + indices * scan.angle_increment + angle
    points = np.column_stack(
        [
            transform.translation.x + distances[indices] * np.cos(angles),
            transform.translation.y + distances[indices] * np.sin(angles),
        ]
    )
    return points, (transform.translation.x, transform.translation.y)


def covariance_ok(message):
    c = message.pose.covariance
    if len(c) != 36 or not all(math.isfinite(v) for v in c):
        return False
    return (
        0 <= c[0] <= 0.05**2
        and 0 <= c[7] <= 0.05**2
        and 0 <= c[35] <= math.radians(10) ** 2
    )
