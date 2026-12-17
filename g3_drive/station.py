"""G3 PC station commands. One request per invocation, no arming or queued goals."""
import argparse
import csv
import subprocess
import json
import math
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parent
BUILD = 'c2.27z26_signal'
GUARD = '/amode/guard_status'
DRIVER = '/amode/g3_stations_ready'
EVENT = '/amode/g3_event'
STOPS = tuple(f'S{i}' for i in range(1, 13))
PLACES = STOPS + ('D1', 'D2', 'D3', 'D4')


def read_message(msg):
    try:
        data = json.loads(msg.data)
    except (ValueError, TypeError):
        return {}
    return data if isinstance(data, dict) else {}


def wait_ready(node, publish, events, state, topic, armed, spin):
    deadline = time.monotonic() + 7
    issue = '가드와 z26 주행기의 최신 상태 또는 '+topic+' 연결을 확인하지 못했습니다.'
    while time.monotonic() < deadline:
        spin(node, timeout_sec=.05)
        now = time.monotonic()
        g_at, g = state.get(GUARD, (-math.inf, {}))
        d_at, driver = state.get(DRIVER, (-math.inf, {}))
        if now - g_at > .9 or now - d_at > .65:
            continue
        stamp = driver.get('time')
        if type(stamp) not in (int, float) or not -.1 <= node.get_clock().now().nanoseconds * 1e-9 - stamp <= .65:
            continue
        if driver.get('build') != BUILD or driver.get('enabled') is not True or driver.get('idle') is not True:
            raise SystemExit('z26 주행기가 대기 상태인지 확인하세요. 전송하지 않았습니다.')
        if g.get('armed') is not armed:
            raise SystemExit(f'가드에서 armed={str(armed).lower()} 확인 후 다시 실행하세요.')
        if driver.get('armed') is not armed:
            issue = '주행기가 아직 가드의 상태를 확인하지 못했습니다.'
            continue
        if driver.get('localized') is not True:
            issue = '새 초기 자세와 map → odom TF를 기다리고 있습니다. AMCL과 실제 위치를 확인하세요.'
            continue
        if armed:
            age = g.get('cmd_age_s')
            if type(age) not in (int, float) or not 0 <= age < .48 or g.get('front_blocked') is not False:
                raise SystemExit(f"가드 명령 나이 {age}초, front_blocked={g.get('front_blocked')}. 목표를 전송하지 않았습니다.")
        owners = [node.count_publishers(t) for t in (GUARD, DRIVER, EVENT)]
        brains = sum(e.node_name == 'amode_drive_brain'
                     for e in node.get_subscriptions_info_by_topic(topic))
        if max(*owners, brains) > 1:
            raise SystemExit('가드 또는 주행기가 중복 실행 중입니다. 전송하지 않았습니다.')
        if all(owners) and brains and publish.get_subscription_count() and events.get_publisher_count():
            return
    raise SystemExit(issue+' 전송하지 않았습니다.')


def send_once(node, command, pose, spin, expected_from=None):
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String

    armed = command == 'goal'
    topic = '/goal_pose' if armed else '/amode/g3_preview'
    publisher = node.create_publisher(PoseStamped, topic, 1)
    state, replies = {}, []

    def observe(key):
        def receive(msg):
            state[key] = (time.monotonic(), read_message(msg))
        return receive

    for key in (GUARD, DRIVER):
        node.create_subscription(String, key, observe(key), 1)
    events = node.create_subscription(String, EVENT, lambda msg: replies.append(read_message(msg)), 20)
    wait_ready(node, publisher, events, state, topic, armed, spin)
    target = PoseStamped()
    target.header.frame_id = 'map'
    x, y, yaw = pose
    target.pose.position.x, target.pose.position.y = x, y
    target.pose.orientation.z = math.sin(yaw / 2)
    target.pose.orientation.w = math.cos(yaw / 2)
    stamp = node.get_clock().now()
    target.header.stamp = stamp.to_msg()
    publisher.publish(target)
    print(f'{topic} 1회 전송. 주행기 응답 대기 중')
    expected = 'start' if armed else 'preview'
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        spin(node, timeout_sec=.05)
        while replies:
            reply = replies.pop(0)
            if reply.get('goal_stamp_ns') != stamp.nanoseconds:
                continue
            event = reply.get('event')
            if event in ('reject', 'abort', 'start', 'arrived', 'preview'):
                print(f"[{event}] {reply.get('message', '')}")
                if event == 'preview' and expected_from and not reply.get('no_motion'):
                    actual = reply.get('station_from') or 'road'
                    if actual != expected_from:
                        raise SystemExit(f'출발지 불일치. 입력 {expected_from}, 주행기 판정 {actual}. 가드를 해제한 상태로 위치를 다시 확인하세요.')
                    print(f'출발지 {actual} 확인. 미리보기 완료. 자동 주행은 시작되지 않습니다.')
                return 0 if event in (expected, 'arrived') else 1
    raise SystemExit('전송 후 응답을 확인하지 못했습니다. 재전송 전에 가드를 해제하고 모니터를 확인하세요.')


def main():
    parser = argparse.ArgumentParser(
        prog='bash station.sh',
        description='list 전체 · show 좌표 · route 도면 경로 · locate 출발 위치 추정 · prepare 위치 추정과 경로 확인 · preview 경로 확인 · goal 단일 목표 전송 · verify 도착 위치 측정 · report 로그 요약')
    parser.add_argument('command', choices=('list','show','locate','prepare','verify','route','preview','goal'))
    parser.add_argument('station', nargs='?', type=str.upper, metavar='S1~S12 또는 D1~D4')
    parser.add_argument('to', nargs='?', type=str.upper, metavar='목적지 S1~S12')
    args = parser.parse_args()
    cmd, name = args.command, args.station
    if (cmd == 'list' and name is not None) or (cmd != 'list' and name not in PLACES):
        parser.error('list는 인수 없이 실행하세요. 다른 명령에는 정류장 또는 주차칸 하나를 입력하세요.')
    if cmd in ('route','prepare'):
        if args.to not in STOPS:
            parser.error('출발지와 목적지 두 곳을 입력하세요. 예) prepare D4 S3')
    elif args.to is not None:
        parser.error('목표는 하나씩만 보낼 수 있습니다.')
    if cmd in ('preview', 'goal','verify') and name not in STOPS:
        parser.error('주차칸은 출발 전용입니다. 목적지는 S1~S12 중에서 선택하세요.')
    data = json.loads((ROOT / 'station_routes.json').read_text(encoding='utf-8'))['stations']
    if cmd in ('route','prepare'):
        with (ROOT/'z20_routes_20261217.csv').open(encoding='utf-8-sig') as file:
            row = next((r for r in csv.DictReader(file) if r['출발']==name and r['목적']==args.to),None)
        if not row:
            raise SystemExit('경로표에 일치하는 조합이 없습니다.')
        print(f"{name} → {args.to}  도면 경로 {row['전체(m)']} m · 출차 포함")
        print(row['계획 단계'], flush=True)
        if cmd == 'route':
            return 0
    for key in (PLACES if cmd == 'list' else (name,)):
        row = data[key]
        x, y, yaw = map(float, row['map'])
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise SystemExit(f'{key} 좌표 오류')
        arrow = ('→', '↑', '←', '↓')[round(row['yaw'] * 2 / math.pi) % 4]
        print(f"{key:3} {row['name']}  도면 {arrow}  map x={x:.4f} y={y:.4f} yaw={math.degrees(yaw):.1f}°")
        if cmd == 'show':
            print(f"도면 좌상단 기준 {row['point']} mm · {row['lane'] or '주차칸에서 통로 방향'}")
    if cmd in ('list', 'show'):
        return 0
    expected_from = None
    if cmd in ('locate','verify','prepare'):
        os.environ['AMODE_STATION_EXPECT'] = name
        arguments = ['bash',str(ROOT/'run_relocalize_hint.sh'),
                     '--yaw-hint',str(math.degrees(yaw)),'--xy-hint',str(x),str(y)]
        if cmd == 'verify':
            arguments.append('--check-only')
        if cmd != 'prepare':
            os.execvp('bash',arguments)
        result = subprocess.run(arguments)
        if result.returncode:
            raise SystemExit('위치 추정을 확인하지 못해 미리보기도 보내지 않았습니다.')
        expected_from, cmd = name, 'preview'
        x, y, yaw = map(float,data[args.to]['map'])
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node(f'g3_station_{os.getpid()}', enable_rosout=False, start_parameter_services=False)
    try:
        return send_once(node, cmd, (x, y, yaw), rclpy.spin_once,expected_from)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
