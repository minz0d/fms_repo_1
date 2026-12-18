"""tools/real/bag_decode.py - bag 메시지 풀기와 bag 한 개 읽기 (ROS 없이)

역할: bag 도구 (bag_video, search_eval, line_check, odom_drift) 가 함께 쓰는 읽기. CDR 바이트 -> 값
      (dec_*: LaserScan, Odometry, String, Path, PoseStamped, Vector3Stamped, PoseArray,
              CompressedImage, Twist, TFMessage),
      bag 폴더 -> 토픽별 시각 순서 목록 (load), 라이다 장착 자세 (mount, /tf_static), 시각 t 의 값 (latest,
      odom_at), 직각 탐색 시작 기록 (perp_start, lot_drive/debug). 자세 곱은 패키지의 pose_math (ROS 없는
      파일, 빌드 없이 저장소 경로로 import).
실행: 라이브러리.
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import glob  # mcap 파일 찾기
import json  # 기록 풀기
import math  # 끝 없음
import os  # 경로
import sys  # 패키지 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [
    HERE,
    os.path.join(HERE, '../../src/pinky_wall_parking_maneuver'),
]  # 도구 폴더, 패키지 (빌드 없이)
from bag_msgs import (  # noqa: E402
    dec_odom,
    dec_path,
    dec_pose_array,
    dec_pose_stamped,
    dec_scan,
    dec_string,
    dec_tf,
    dec_twist,
    dec_vec3_stamped,
)
from bag_read import read_mcap  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import compose  # noqa: E402  자세 곱


def mount(tf_static, frame, base='base_footprint'):
    """Return the 2D pose of frame in base from static transforms (identity if
    unknown).
    """
    parent = {child: (par, p) for par, child, p in tf_static}
    chain, f = [], frame
    while f != base and f in parent and len(chain) < 20:
        chain.append(parent[f][1])
        f = parent[f][0]
    pose = (0.0, 0.0, 0.0)
    for p in reversed(chain):
        pose = compose(pose, p)
    return pose


TOPICS = {
    '/odom',
    '/scan',
    '/camera/image_raw/compressed',
    '/cmd_vel',
    '/tf_static',
    '/slot_search/state',
    '/slot_parallel/state',
    '/slot_parallel/path',
    '/slot_parallel/goal',
    '/slot_parallel/goal_size',
    '/slot_parallel/goal_occ',
}


def load(bag_dir):
    files = sorted(glob.glob(os.path.join(bag_dir, '*.mcap')))
    if not files:
        raise SystemExit(f'mcap 없음: {bag_dir}')
    msgs = [m for f in files for m in read_mcap(f, TOPICS)]
    msgs.sort(key=lambda m: m[1])
    ev = {
        k: []
        for k in (
            'odom',
            'scan',
            'img',
            'cmd',
            'search',
            'park',
            'path',
            'goal',
            'size',
            'occ',
        )
    }
    tf_static = []
    for topic, t, d in msgs:
        if topic == '/odom':
            ev['odom'].append(dec_odom(d))
        elif topic == '/scan':
            ev['scan'].append((t, dec_scan(d)))
        elif topic == '/camera/image_raw/compressed':
            ev['img'].append((t, d))  # 풀기는 쓸 때만
        elif topic == '/cmd_vel':
            ev['cmd'].append((t, dec_twist(d)))
        elif topic == '/tf_static':
            tf_static += dec_tf(d)
        elif topic == '/slot_search/state':
            ev['search'].append((t, dec_string(d)))
        elif topic == '/slot_parallel/state':
            ev['park'].append((t, dec_string(d)))
        elif topic == '/slot_parallel/path':
            ev['path'].append((t, dec_path(d)))
        elif topic == '/slot_parallel/goal':
            ev['goal'].append((t, dec_pose_stamped(d)[1]))
        elif topic == '/slot_parallel/goal_size':
            ev['size'].append((t, dec_vec3_stamped(d)[1]))
        elif topic == '/slot_parallel/goal_occ':
            ev['occ'].append((t, dec_pose_array(d)[1]))
    if not ev['odom']:
        raise SystemExit('odom 없음: 영상을 만들 수 없음')
    return ev, tf_static


def latest(seq, t):
    """Return the value of the last (time, value) at or before t, or None."""
    lo, hi = 0, len(seq)
    while lo < hi:
        mid = (lo + hi) // 2
        if seq[mid][0] <= t:
            lo = mid + 1
        else:
            hi = mid
    return (seq[lo - 1][1], seq[lo - 1][0]) if lo else (None, None)


def odom_at(od, t):
    i = int(np.clip(np.searchsorted(od[:, 0], t), 1, len(od) - 1))
    a, b = od[i - 1], od[i]
    f = 0.0 if b[0] == a[0] else float(np.clip((t - a[0]) / (b[0] - a[0]), 0.0, 1.0))
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3])


def perp_start(bag, last=False):
    """Return (search start time, its map pose, parked time or inf) from bag; the
    first perpendicular search, or the last one when last (12-16 2b: N then P).
    """
    start, parked = None, math.inf
    for f in sorted(glob.glob(os.path.join(bag, '*.mcap'))):
        for _, _, d in read_mcap(f, {'/lot_drive/debug'}):
            rec = json.loads(dec_string(d))
            if rec.get('event') == 'search_start' and rec.get('rule') == '3b':
                if last or start is None:
                    start = (rec['t'], tuple(rec['pose']))
            if rec.get('event') == 'parked':
                parked = rec['t']
    if start is None:
        raise SystemExit('lot_drive/debug 에 직각 탐색 시작 (search_start, 3b) 없음')
    return (*start, parked)
