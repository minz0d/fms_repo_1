"""Print timed rear-light changes, optionally sending them to the Pinky LED service."""

import argparse
import json
import math
import os
import select
import signal
import sys
from contextlib import contextmanager, nullcontext
from pathlib import Path
from time import monotonic, sleep

from interfaces.vehicle_lights import PATTERNS, Intention, Light

from .controller import Controller, Motion
from .pixels import Mapping, RearLights


@contextmanager
def led_service(mapping: Mapping, service: str, timeout: float):
    """Only the explicit --apply path imports ROS or opens a service client."""
    import rclpy
    from pinky_interfaces.srv import SetLed
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node('pinky_rear_lights')
        client = node.create_client(SetLed, service)
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError(f'Unavailable LED service {service}')

        def send(values):
            future = client.call_async(SetLed.Request(**values))
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done():
                future.cancel()
                raise TimeoutError('LED response timeout, physical state unconfirmed')
            reply = future.result()
            if reply is None or not reply.success:
                raise RuntimeError(reply.message if reply else 'Missing LED response')

        lights = RearLights(mapping, send)
        try:
            yield lights
        finally:
            lights.show(Light.OFF)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def read_mapping(path: Path) -> Mapping:
    data = json.loads(path.read_text(encoding='utf-8'))
    if data.get('orientation', 'vehicle_own_left_right') != 'vehicle_own_left_right':
        raise ValueError('Mapping must use vehicle left/right')
    return Mapping(data['left_pixels'], data['right_pixels'])


def commands(manual: Intention | None, duration: float | None):
    """Tick even without a new line. Drain buffered lines and use the latest snapshot."""
    start = monotonic()
    pending = b''
    while duration is None or monotonic() - start < duration:
        if manual is not None:
            yield manual
            sleep(0.02)
            continue
        ready, _, _ = select.select([sys.stdin], [], [], 0.02)
        if not ready:
            yield None
            continue
        chunk = os.read(sys.stdin.fileno(), 65536)
        lines = (pending + chunk).split(b'\n')
        pending = lines.pop()
        if len(pending) > 4096:
            raise ValueError('Oversized motion input')
        if not chunk:
            if pending.strip():
                yield Motion(**json.loads(pending))
            return
        latest = None
        for line in lines:
            if line.strip():
                latest = Motion(**json.loads(line))
        yield latest


def run(args):
    manual = Intention(args.mode) if args.mode else None
    mapping = read_mapping(args.mapping) if args.mapping else None
    session = (
        led_service(mapping, args.service, args.timeout)
        if args.apply
        else nullcontext()
    )
    controller = Controller()
    prior = None
    with session as lights:
        start = monotonic()
        for command in commands(manual, args.duration):
            now = monotonic()
            light = controller.step(now, command)
            if (controller.mode, light) == prior:
                continue
            if lights:
                lights.show(light)
            row = dict(
                elapsed_s=round(now - start, 3),
                mode=controller.mode,
                light=light,
                applied=bool(lights),
            )
            if mapping:
                row['requests'] = mapping.plan(light)
            print(json.dumps(row), flush=True)
            prior = (controller.mode, light)


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--mode', choices=list(PATTERNS))
    source.add_argument(
        '--auto', action='store_true', help='Receive live motion JSON lines from stdin'
    )
    parser.add_argument(
        '--duration', type=float, help='Seconds. Manual default 4, auto until EOF.'
    )
    parser.add_argument('--mapping', type=Path)
    parser.add_argument(
        '--apply', action='store_true', help='Send acknowledged SetLed requests'
    )
    parser.add_argument('--service', default='/set_led')
    parser.add_argument('--timeout', type=float, default=0.25)
    args = parser.parse_args()
    if args.apply and args.mapping is None:
        parser.error('--apply requires --mapping')
    if args.mode and args.duration is None:
        args.duration = 4.0
    if args.duration is not None and not (
        math.isfinite(args.duration) and args.duration > 0
    ):
        parser.error('Expected a finite positive duration')
    if not 0 < args.timeout <= 5:
        parser.error('Timeout must be in (0,5] seconds')
    signal.signal(signal.SIGTERM, interrupt)
    try:
        run(args)
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    except (
        OSError,
        RuntimeError,
        ImportError,
        TypeError,
        KeyError,
        ValueError,
        AttributeError,
    ) as exc:
        parser.exit(1, f'Rear light error: {exc}\n')


if __name__ == '__main__':
    main()
