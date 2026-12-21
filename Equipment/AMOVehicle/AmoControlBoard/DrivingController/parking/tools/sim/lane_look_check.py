"""tools/sim/lane_look_check.py - 차로 가운데 주행의 라이다 칸 보기 (LaneLook) 를 녹화로 다시 해 보는 진단 (읽기만)

역할: lot_drive 가 줄을 고른 순간 (row_pick 기록) 까지의 스캔을 같은 규칙 (lot_look.LaneLook, odom 격자) 으로 다시
      쌓고, 기록의 look 에서 free 로 본 칸 (또는 --slot 으로 고른 칸) 마다 왜 그렇게 판정했는지 찍는다:
        - 다시 계산한 상태 (기록과 같은지 = 재현 확인)
        - 칸 네 모서리가 라이다 거리 안인 스캔이 min_hits 장 이상인지 (in_range, 참이어야 free)
        - 칸 입구 쪽 절반에서 빛이 가장 많이 지나간 격자의 장 수 (looked)
        - 칸 둘레 (칸 + 5 cm) 에 맞은 격자: 칸 기준 (입구에서 깊이, 가운데에서 옆) 과 맞은 장 수.
          min_hits 미만은 물체 격자에 안 들어감 = "그림자 또는 스침" 후보
        - 칸 가운데까지 가장 가까웠던 라이다 거리
      지도 -> odom 은 기록 자세와 같은 시각 odom 으로 맞춤 (lot_base.to_odom 과 같은 계산). 고침은 하지 않음.
      스캔은 노드와 같은 것 (--lidar real_c1 = /scan_real, 장착 yaw -2.2, 근거리 보정;
      ideal = /scan; sim_launch_args.LIDARS). /scan 으로 보면 스침 각 빛이 다 돌아와 노드 판정과
      다를 수 있음 (12-15 P3_r N2)
- 한계: 노드는 IDLE·ENTER·UTURN·TO_EXIT 동안만 스캔을 넣음, 이 도구는 기록 시각까지 모든 스캔을
        넣음 (주차 뒤 row_pick 은 다를 수 있음)
실행 (WSL, ROS·install source 뒤):
  python3 tools/sim/lane_look_check.py runs/center/P3_r_1_bag [--slot N:N2]
  [--map src/pinky_wall_parking_sim/config/lot_v28_map.yaml] [--back 0.4]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import json  # 기록
from pathlib import Path  # 지도 경로

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 벡터
import rosbag2_py  # 녹화 읽기

# --- 이 저장소 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.lot_look import LaneLook, slot_boxes  # 칸 보기
from pinky_wall_parking_maneuver.lot_map import load_lot  # 지도
from pinky_wall_parking_maneuver.obstacles import ObsParams  # 노드와 같은 값
from pinky_wall_parking_maneuver.pose_math import (
    compose,  # 자세 합치기
    pose_at,  # 시각 자세
    relative,  # 자세 차
    scan_points,  # 스캔 -> 점
)
from pinky_wall_parking_maneuver.ros_helpers import lidar_mount  # 라이다 장착
from pinky_wall_parking_maneuver.sim_launch_args import LIDARS  # 시뮬 라이다 -> 스캔
from pinky_wall_parking_perception.line_extraction import REAL_NEAR  # 근거리 보정
from rclpy.serialization import deserialize_message  # 메시지 풀기
from rosidl_runtime_py.utilities import get_message  # 메시지 형
from tf2_ros import Buffer  # 라이다 장착 자세

MAP = 'src/pinky_wall_parking_sim/config/lot_v28_map.yaml'
TOPICS = ['/odom', '/scan', '/scan_real', '/tf_static', '/lot_drive/debug']


def read(bag):
    """Return {topic: [messages]} of TOPICS in bag."""
    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=''),
        rosbag2_py.ConverterOptions('', ''),
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    out = {k: [] for k in TOPICS}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic in out:
            out[topic].append(deserialize_message(data, get_message(types[topic])))
    return out


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def odom_pose(m):
    q, p = m.pose.pose.orientation, m.pose.pose.position
    yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return stamp(m), p.x, p.y, float(yaw)


def around(look, c, depth, width, pad=0.05):
    """Return [(depth in, side, hits)] of hit cells in the slot at c (odom pose) and
    pad around it; depth in = from the entrance toward the back, side = from the
    center line (left +).
    """
    cell, out = look.view.cell, []
    u = np.array((np.cos(c[2]), np.sin(c[2])))
    n = np.array((-np.sin(c[2]), np.cos(c[2])))
    for k, hits in look.view.count.items():
        d = (np.array(k) + 0.5) * cell - c[:2]
        a, b = float(d @ u) + depth / 2, float(d @ n)
        if -pad <= a <= depth + pad and abs(b) <= width / 2 + pad:
            out.append((round(a, 3), round(b, 3), hits))
    return sorted(out)


def looked_max(look, c, depth, half):
    """Return the most scans that passed one cell of the slot entrance half."""
    cell = look.view.cell
    u, n = (np.cos(c[2]), np.sin(c[2])), (-np.sin(c[2]), np.cos(c[2]))
    return max(
        look.rays.seen((c[0] + u[0] * a + n[0] * b, c[1] + u[1] * a + n[1] * b))
        for a in np.arange(-depth / 2, cell / 2, cell)
        for b in np.arange(-half, half + cell / 2, cell)
    )


def report(look, lot, rec, hist, want):
    """Print the look of each wanted slot at the record rec."""
    t, pose = rec['t'], tuple(rec['pose'])
    odom = pose_at(hist, t, hist[-1][1:])
    dec = rec.get('decision', {})
    print(
        f'\n== t {t:.2f} {rec["event"]} state {rec["state"]} map pose '
        f'({pose[0]:.3f}, {pose[1]:.3f}, {np.degrees(pose[2]):.1f} deg) '
        f'choice {dec.get("choice")} rule {dec.get("rule")} scans {look.scans}'
    )
    occ = look.cells()
    for name, states in (dec.get('look') or {}).items():
        for slot, b in slot_boxes(lot, name, pose[2]):
            said = states.get(slot)
            if not (f'{name}:{slot}' in want or (not want and said == 'free')):
                continue
            c = compose(odom, relative(pose, b[:3]))  # lot_base.to_odom 과 같은 계산
            depth, width = b[3], b[4]
            s = np.asarray(look.sensors)
            dist = np.linalg.norm(s - np.asarray(c[:2]), axis=1)
            print(
                f'  {name}:{slot} record {said} replay '
                f'{look.state(occ, c, depth, width)} | in_range '
                f'{look.in_range(c, depth, width)} looked '
                f'{looked_max(look, c, depth, width / 2 - look.margin)} | '
                f'closest lidar {dist.min():.3f} m (max_range '
                f'{look.view.max_range})'
            )
            hit = around(look, c, depth, width)
            low = [h for h in hit if h[2] < look.view.min_hits]
            print(
                f'    hit cells {len(hit)} (below min_hits {len(low)}); '
                '(depth in, side, hits):'
            )
            for k in range(0, len(hit), 8):
                print('     ', hit[k : k + 8])


class Feed:
    """Scans of a bag fed in time order into a look, as the node does (same lidar)."""

    def __init__(self, m, hist, lidar):
        topic, yaw, near = LIDARS[lidar]
        buf = Buffer()
        for x in m['/tf_static']:
            for tr in x.transforms:
                buf.set_transform_static(tr, 'bag')
        self.scans, self.hist, self.k = m[topic], hist, 0
        self.near = REAL_NEAR if near else None
        self.mount = lidar_mount(buf, self.scans[0].header.frame_id, yaw)

    def n(self):
        return len(self.scans)

    def to(self, look, t):
        """Add the scans stamped up to t (after the ones already added)."""
        while self.k < len(self.scans) and stamp(self.scans[self.k]) <= t:
            s = self.scans[self.k]
            robot = pose_at(self.hist, stamp(s), self.hist[-1][1:])
            sensor = compose(robot, self.mount)
            pts = scan_points(s, sensor, self.near)
            look.update(pts, robot, sensor[:2], s.angle_increment)
            self.k += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--slot', action='append', default=[], help='줄:칸, 예 N:N2')
    ap.add_argument('--map', default=MAP)
    ap.add_argument('--back', type=float, default=0.4, help='entry_back (m)')
    ap.add_argument('--lidar', default='real_c1', choices=sorted(LIDARS))
    a = ap.parse_args()
    m = read(a.bag)
    lot = load_lot(Path(a.map), a.back)
    hist = [odom_pose(x) for x in m['/odom']]
    recs = [json.loads(x.data) for x in m['/lot_drive/debug']]
    picks = [
        r for r in recs if r['event'] == 'row_pick' and 'look' in r.get('decision', {})
    ]
    feed = Feed(m, hist, a.lidar)
    print('records', len(recs), 'row_pick with look', len(picks), 'scans', feed.n())
    look = LaneLook(ObsParams())
    for rec in picks:
        feed.to(look, rec['t'])
        report(look, lot, rec, hist, set(a.slot))


if __name__ == '__main__':
    main()
