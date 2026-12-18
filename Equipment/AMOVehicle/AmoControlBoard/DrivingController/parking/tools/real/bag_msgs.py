"""tools/real/bag_msgs.py - ROS 메시지 CDR 풀기

역할: bag 의 메시지 바이트 (CDR) 를 파이썬 값으로 푼다 (dec_string, dec_odom, dec_scan, dec_pose_stamped,
      dec_path, dec_vec3_stamped, dec_pose_array, dec_image, dec_twist, dec_tf).
      (bag_decode.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열
from bag_read import Cdr  # CDR 읽개 (같은 폴더)


def yaw(q):
    qx, qy, qz, qw = q
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def dec_string(d):
    return Cdr(d).string()


def dec_odom(d):
    c = Cdr(d)
    t, _ = c.header()
    c.string()  # child_frame_id
    p = c.pose()
    return t, p[0], p[1], yaw(p[3:])


def dec_scan(d):
    c = Cdr(d)
    t, frame = c.header()
    a0, _, da, _, _, rmin, rmax = c.get('7f', 4)
    n = c.get('I', 4)[0]
    r = np.frombuffer(c.d, '<f4', n, c.o)
    return t, frame, a0, da, rmin, rmax, r


def dec_pose_stamped(d):
    c = Cdr(d)
    t, _ = c.header()
    p = c.pose()
    return t, (p[0], p[1], yaw(p[3:]))


def dec_path(d):
    c = Cdr(d)
    c.header()
    pts = []
    for _ in range(c.get('I', 4)[0]):
        c.header()
        p = c.pose()
        pts.append((p[0], p[1], yaw(p[3:7])))
    return pts


def dec_vec3_stamped(d):
    c = Cdr(d)
    t, _ = c.header()
    return t, c.get('3d', 8)


def dec_pose_array(d):
    c = Cdr(d)
    t, _ = c.header()
    pts = []
    for _ in range(c.get('I', 4)[0]):
        p = c.pose()
        pts.append((p[0], p[1]))
    return t, pts


def dec_image(d):
    c = Cdr(d)
    t, _ = c.header()
    c.string()  # format
    n = c.get('I', 4)[0]
    return t, c.d[c.o : c.o + n]


def dec_twist(d):
    c = Cdr(d)
    v = c.get('6d', 8)
    return v[0], v[5]


def dec_tf(d):
    """Return [(parent, child, (x, y, yaw))] of a TFMessage."""
    c, out = Cdr(d), []
    for _ in range(c.get('I', 4)[0]):
        _, parent = c.header()
        child = c.string()
        p = c.pose()
        out.append((parent, child, (p[0], p[1], yaw(p[3:]))))
    return out
