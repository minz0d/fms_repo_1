"""Stationary global LiDAR localization on the final G-3 survey."""
import argparse
import os
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from tf2_ros import TransformException

from engine import Engine
from match_core.occupancy import OccupancyMap
from startup_inputs import Inputs
from startup_seed import Seeder
from startup_worker import DaemonWorker


MAP = Path(__file__).resolve().parent / 'overlay/slam_reference/map_clean.yaml'


class FieldInputs(Inputs):
    def __init__(self):
        super().__init__(MAP, 'field-relocalize')
        self.reference = OccupancyMap.from_yaml(MAP).grid.ravel()
        self.guard_at = -math.inf
        self.external_seed_stamp = None
        self.create_subscription(String, '/amode/guard_status', self.on_guard, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_seed, 10)

    def on_guard(self, msg):
        try:
            disarmed = json.loads(msg.data)['armed'] is False
        except (ValueError, KeyError, TypeError):
            disarmed = False
        if not disarmed:
            self.invalidate_motion()
        self.guard_at = time.monotonic() if disarmed else -math.inf

    def on_seed(self, msg):
        self.external_seed_stamp = self.stamp(msg)

    def on_map(self, msg):
        super().on_map(msg)
        if not self.map_error and not np.array_equal(msg.data, self.reference):
            self.map_error = '선택된 실측 지도와 /map의 점유 셀이 다릅니다.'
            self.invalidate_motion()

    def health(self):
        if time.monotonic() - self.guard_at > 1.5:
            return '최신 armed=false 상태 대기'
        return super().health()

    def snapshot(self):
        scan = super().snapshot()
        # Use the same indoor range as AMCL's final-map profile.
        radii = np.linalg.norm(scan['points'] - scan['origin'], axis=1)
        scan['points'] = scan['points'][(radii >= 0.10) & (radii <= 1.50)]
        if len(scan['points']) < 45:
            raise ValueError('too_few_indoor_scan_returns')
        return scan


def match(grid, scan):
    engine = Engine(grid)
    return engine, engine.search(scan['points'], scan['origin'], budget_s=45)


YAW_HINT = None
XY_HINT = None


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pick_by_hint(engine, result, scan):
    modes = result.get('modes') or []
    for m in modes:
        print(f"  후보 {describe(m['pose'])}  rank={m['rank_m']*1000:.1f} mm", flush=True)
    cone = [m for m in modes if abs(_wrap(m['pose'][2]-YAW_HINT)) <= math.radians(45)
            and (XY_HINT is None or math.dist(m['pose'][:2], XY_HINT) <= .15)]
    if not cone:
        raise RuntimeError(f'힌트(방향 {math.degrees(YAW_HINT):.0f}°±45°, 위치 {XY_HINT} ±15 cm) 안에 후보가 없습니다.')
    best = cone[0]
    for m in cone[1:]:
        far = math.dist(m['pose'][:2], best['pose'][:2]) > .12
        if far and m['rank_m']-best['rank_m'] < .004:
            raise RuntimeError('방향 힌트 안에서도 떨어진 후보가 비슷합니다 (수동 2D Pose Estimate 필요).')
    fit = engine.check(scan['points'], scan['origin'], best['pose'])
    if not fit.get('accepted'):
        raise RuntimeError(f"힌트 후보가 스캔과 맞지 않습니다 ({fit.get('reason')}).")
    print('방향 힌트로 고른 후보:', describe(best['pose']), flush=True)
    return best['pose']


def describe(pose):
    return f'x={pose[0]:.3f} m  y={pose[1]:.3f} m  yaw={math.degrees(pose[2]):.1f}°'


def station_check(pose):
    place = os.environ.get('AMODE_STATION_EXPECT')
    if not place or XY_HINT is None or YAW_HINT is None:
        return
    dx, dy = pose[0]-XY_HINT[0],pose[1]-XY_HINT[1]
    along = math.cos(YAW_HINT)*dx+math.sin(YAW_HINT)*dy
    lateral = -math.sin(YAW_HINT)*dx+math.cos(YAW_HINT)*dy
    deg = math.degrees(_wrap(pose[2]-YAW_HINT))
    notice = f'{place} 중심 기준 전후 {along*100:+.1f} cm, 좌우 {lateral*100:+.1f} cm, 방향 {deg:+.1f}°'
    # A hint must not silently validate the opposite side of a symmetric map.
    if math.hypot(dx,dy)>.074 or abs(lateral)>.064 or abs(deg)>24:
        raise RuntimeError(notice+' · 실제 배치와 출발지 번호를 확인하세요.')
    if place=='S9' and along < -.030:
        print('주의', notice, '· 커브를 지난 직선에 차체 방향을 맞춰 주세요.', flush=True)
    elif (place=='S3' and along>.015) or (place=='S10' and along>.025):
        print('주의', notice, '· 다음 선과 거리가 짧습니다. 중심보다 2~3 cm 뒤에서 다시 위치를 확인하세요.', flush=True)
    else:
        print(notice,flush=True)


def locate(node, check_only):
    deadline = time.monotonic() + 12
    failure = 'waiting for sensors'
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            scan = node.snapshot()
            break
        except (ValueError, RuntimeError, TransformException) as exc:
            failure = str(exc)
    else:
        raise RuntimeError(failure)

    initial_stamp = node.external_seed_stamp
    seeder = None if check_only else Seeder(node)
    print('정지 스캔으로 최종 실측 지도에서 현재 위치를 찾고 있습니다.', flush=True)
    worker = DaemonWorker()
    future = worker.submit(match, node.grid, scan)
    deadline = time.monotonic() + 65
    while not future.done():
        rclpy.spin_once(node, timeout_sec=.05)
        if time.monotonic() >= deadline:
            raise RuntimeError('global_search_timeout')
        if not node.unchanged(scan) or node.external_seed_stamp != initial_stamp:
            raise RuntimeError('검색 중 지도, 자세, 가드 또는 센서 상태가 바뀌었습니다.')
    engine, result = future.result()
    if (YAW_HINT is not None and result.get('search_complete')
            and result.get('reason') == 'ambiguous_distant_pose_modes'):
        pose = pick_by_hint(engine, result, scan)
    elif not result.get('accepted') or not result.get('search_complete'):
        raise RuntimeError(f"자동으로 위치를 확정할 수 없습니다 ({result.get('reason')}).")
    else:
        pose = result['pose']
    station_check(pose)
    # Verify the fixed candidate on distinct, newer stationary scans before publishing.
    stamp = scan['stamp']
    for _ in range(3):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if not node.unchanged(scan) or node.external_seed_stamp != initial_stamp:
                raise RuntimeError('검증 중 입력 상태가 바뀌었습니다.')
            fresh = node.snapshot()
            if fresh['stamp'] > stamp:
                stamp = fresh['stamp']
                break
        else:
            raise RuntimeError('새 라이다 스캔 수신 시간 초과')
        fit = engine.check(fresh['points'], fresh['origin'], pose)
        if not fit['accepted']:
            raise RuntimeError(f"새 스캔과 일치하지 않습니다 ({fit.get('reason')}).")

    if check_only:
        print('CHECK ONLY — 초기 자세 발행 없이 확인한 후보:', describe(pose))
        return
    if not any(e.node_name == 'amcl' for e in node.get_subscriptions_info_by_topic('/initialpose')):
        raise RuntimeError('AMCL 초기 자세 구독 대기 시간 초과')
    seeder.begin(pose, fresh)
    print('초기 자세 발행 완료. AMCL 자세와 TF 확인 중:', describe(pose), flush=True)
    deadline = time.monotonic() + 22
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        if not node.unchanged(fresh) or node.external_seed_stamp not in (initial_stamp, seeder.own_stamp):
            raise RuntimeError('발행 후 로봇 또는 자세가 변경됐습니다.')
        status, failure, confirmed, _ = seeder.check(engine)
        if status == 'ready':
            station_check(confirmed)
            print('RELOCALIZED:', describe(confirmed))
            return
        if status == 'retry':
            break
    raise RuntimeError('초기 자세는 발행됐으나 AMCL 확인 실패: ' + failure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-only', action='store_true', help='후보만 검증하고 /initialpose 발행 생략')
    parser.add_argument('--yaw-hint', type=float, required=True,
                        help='map 기준 로봇 방향 대략값(도). 예: 경로02 출발 -19, 경로01·03 출발 -110')
    parser.add_argument('--xy-hint', type=float, nargs=2, metavar=('X', 'Y'),
                        help='map 기준 로봇 위치 대략값(m), 반경 15 cm 안 후보만')
    args = parser.parse_args()
    global YAW_HINT, XY_HINT
    XY_HINT = tuple(args.xy_hint) if args.xy_hint else None
    YAW_HINT = math.radians(args.yaw_hint)
    rclpy.init(args=[])
    node = FieldInputs()
    try:
        locate(node, args.check_only)
    except (RuntimeError, ValueError) as exc:
        print(f'RELOCALIZE FAILED: {exc}', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
