"""One console for offline checks, diagnostics and supervised operation."""

import argparse
import ipaddress
import json
import os
import secrets
import shlex
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from settings import HEIGHT, ROBOT, WIDTH, fingerprint

ROOT = Path(__file__).resolve().parent


def parse(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument(
        '--check',
        action='store_true',
        help='Load local dependencies and models only (default)',
    )
    modes.add_argument(
        '--preview', action='store_true', help='Observe an existing camera publisher'
    )
    modes.add_argument('--summarize', type=Path, metavar='CONTROL_JSONL')
    modes.add_argument(
        '--execute',
        action='store_true',
        help='Start the vehicle service and wait for Space',
    )
    parser.add_argument('--supervised-clear-course', action='store_true')
    parser.add_argument('--host', help='Pinky SSH alias or user@host')
    parser.add_argument('--pc-ip', type=ipaddress.IPv4Address)
    parser.add_argument('--pinky-ip', type=ipaddress.IPv4Address)
    parser.add_argument('--domain', type=int, default=143)
    parser.add_argument(
        '--course-m', type=float, help='Surveyed maximum safe wheel travel'
    )
    parser.add_argument('--timeout-s', type=float, default=185.0)
    parser.add_argument('--models', type=Path, default=ROOT / 'assets')
    parser.add_argument('--lamp-roi', type=int, nargs=4, default=(300, 0, 640, 170))
    parser.add_argument(
        '--out',
        type=Path,
        default=ROOT / 'runs' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'),
    )
    parser.add_argument('--video-fps', type=float, default=6.0)
    args = parser.parse_args(argv)
    x, y, r, b = args.lamp_roi
    if not (
        0 <= x < r <= WIDTH and 0 <= y < b <= HEIGHT and r - x >= 27 and b - y >= 12
    ):
        parser.error('Select a single vehicle light within the 640x480 frame.')
    if not (
        0 <= args.domain <= 232
        and 1 <= args.video_fps <= 30
        and 10 <= args.timeout_s <= 900
    ):
        parser.error('Invalid ROS domain, video FPS or session limit')
    if args.execute and not (
        args.supervised_clear_course
        and args.host
        and not args.host.startswith('-')
        and args.pc_ip
        and args.pinky_ip
        and args.course_m
        and 0.30 <= args.course_m <= 10
    ):
        parser.error(
            'Execution requires --host --pc-ip --pinky-ip --course-m and --supervised-clear-course'
        )
    return args


def network(domain: int, peer) -> dict[str, str]:
    env = dict(
        ROS_DOMAIN_ID=str(domain),
        ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        FASTDDS_BUILTIN_TRANSPORTS='UDPv4',
        PINKY_CAMERA_ID=ROBOT,
    )
    if peer:
        env['ROS_STATIC_PEERS'] = str(peer)
    return env


def connect(args: argparse.Namespace) -> subprocess.Popen:
    env = network(args.domain, args.pc_ip)
    command = shlex.join(
        [
            'env',
            *(f'{k}={v}' for k, v in env.items()),
            '/usr/bin/python3',
            '-Bu',
            '-c',
            'from vehicle import serve; serve()',
        ]
    )
    remote = (
        'source /opt/ros/jazzy/setup.bash && cd ~/amode_pinky_pro && exec ' + command
    )
    return subprocess.Popen(
        [
            'ssh',
            '-T',
            '-o',
            'BatchMode=yes',
            '-o',
            'StrictHostKeyChecking=yes',
            '-o',
            'ConnectTimeout=8',
            '-o',
            'ServerAliveInterval=3',
            '-o',
            'ServerAliveCountMax=2',
            args.host,
            'bash -lc ' + shlex.quote(remote),
        ],
        stdin=subprocess.PIPE,
        text=True,
    )


def main(argv: list[str]) -> None:
    args = parse(argv)
    if args.summarize:
        from summarize_live_trial import summarize

        print(json.dumps(summarize(args.summarize), indent=2))
        return
    os.environ.update(network(args.domain, args.pinky_ip))
    import pc_vision
    from nav_msgs.msg import Odometry
    from pc_perception import Perception, stop_line_visibility_min
    from sensor_msgs.msg import LaserScan
    from vehicle import drive

    required = (
        'v2-best-epoch-010.pt',
        'signal_thresholds.json',
        'yolov8s-best.pt',
        'ground_projection_checkerboard.json',
    )
    missing = [
        str(args.models / n) for n in required if not (args.models / n).is_file()
    ]
    if missing:
        raise SystemExit('Missing local assets: ' + ', '.join(missing))
    perception = Perception(args.models, args.lamp_roi)
    minimum = stop_line_visibility_min(perception.projection, 0.0)
    if minimum is None:
        raise SystemExit('Calibration has no usable stop-line corridor')
    if not (args.execute or args.preview):
        print(
            f'Offline OK: {drive.__module__}, {Odometry.__name__}, {LaserScan.__name__}, V2, 30/50, calibration (nearest stripe X={minimum:.4f} m), {perception.device}.'
        )
        return
    args.token = secrets.token_hex(32) if args.execute else None
    remote = connect(args) if args.execute else None
    try:
        if remote:
            print(
                json.dumps(
                    dict(
                        token=args.token,
                        version=fingerprint(),
                        execute=True,
                        course_m=args.course_m,
                        timeout_s=args.timeout_s,
                    )
                ),
                file=remote.stdin,
                flush=True,
            )
        pc_vision.run(args, perception, remote)
    finally:
        if remote:
            remote.stdin.close()
            try:
                remote.wait(timeout=15)
            except subprocess.TimeoutExpired:
                remote.terminate()
                remote.wait(timeout=5)
            if remote.returncode:
                print(
                    f'Vehicle connection exited with {remote.returncode}',
                    file=sys.stderr,
                )


if __name__ == '__main__':
    main(sys.argv[1:])
