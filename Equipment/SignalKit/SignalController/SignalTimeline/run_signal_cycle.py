"""Run the G-3 demo cycle through the existing loopback SignalTimeline API."""

import json
import os
import signal
import time
import urllib.request

BASE = 'http://127.0.0.1:8766/api/'
HEADS = ('A', 'B', 'C')
ALL_RED = dict.fromkeys(HEADS, 'RED')
stopping = False


def stop(_signum, _frame):
    global stopping
    stopping = True


def api(path, data=None):
    request = urllib.request.Request(BASE + path)
    if data is not None:
        request.add_header('Content-Type', 'application/json')
        request.add_header('X-Signal-Cycle', os.environ['AMODE_SIGNAL_CYCLE_TOKEN'])
        request.data = json.dumps(data).encode()
    with urllib.request.urlopen(request, timeout=3) as response:
        result = json.load(response)
    if path == 'lights' and result.get('_automatic') is not True:
        raise RuntimeError('Server is in manual mode')
    return result


def command(head, value):
    reply = api('light', {'head': head, 'command': value})
    expected = 'OFF' if value == 'ARM HIGH' else value
    if (
        reply.get('head') != head
        or not reply.get('online')
        or reply.get('result') != 'OK'
        or reply.get('mode') != 'ARMED_HIGH'
        or reply.get('color') != expected
    ):
        raise RuntimeError(f'{head} did not acknowledge {value}: {reply}')


def verify(expected):
    state = api('lights')
    for head, color in expected.items():
        lamp = state[head]
        if (
            not lamp.get('online')
            or lamp.get('mode') != 'ARMED_HIGH'
            or lamp.get('color') != color
        ):
            raise RuntimeError(f'{head}: expected {color}, got {lamp}')


def dwell(active, color, seconds):
    expected = {head: color if head == active else 'RED' for head in HEADS}
    print(time.strftime('%T'), expected, flush=True)
    deadline = time.monotonic() + seconds
    while not stopping:
        verify(expected)
        left = deadline - time.monotonic()
        if left <= 0:
            break
        time.sleep(min(0.5, left))


def request_red(state):
    for head in HEADS:
        lamp = state.get(head, {})
        if (
            lamp.get('online')
            and lamp.get('mode') == 'ARMED_HIGH'
            and lamp.get('color') != 'RED'
        ):
            try:
                command(head, 'RED')
            except (OSError, RuntimeError, ValueError) as error:
                print(f'{head} red acknowledgement unavailable: {error}', flush=True)


def wait_for_red():
    previous = None
    while not stopping:
        try:
            state = api('lights')
            if all(
                state.get(head, {}).get('online')
                and state[head].get('mode') == 'ARMED_HIGH'
                and state[head].get('color') == 'RED'
                for head in HEADS
            ):
                dwell(None, 'RED', 2)
                return
            summary = ', '.join(
                f'{head}={state.get(head, {}).get("color", "offline")}'
                for head in HEADS
            )
            request_red(state)
        except (OSError, RuntimeError, ValueError) as error:
            summary = str(error)
        if summary != previous:
            print(f'Waiting for all three red acknowledgements: {summary}', flush=True)
            previous = summary
        time.sleep(0.5)


def main():
    if not os.environ.get('AMODE_SIGNAL_CYCLE_TOKEN'):
        raise SystemExit(
            'Set AMODE_SIGNAL_CYCLE_TOKEN on both the server and cycle process.'
        )
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        while not stopping:
            wait_for_red()
            try:
                expected = ALL_RED.copy()
                while not stopping:
                    for head in HEADS:
                        for active, color, duration in (
                            (head, 'GREEN', 10),
                            (head, 'YELLOW', 3),
                            (None, 'RED', 2),
                        ):
                            if stopping:
                                return
                            verify(expected)
                            command(head, color)
                            expected[head] = color
                            dwell(active, color, duration)
            except (OSError, RuntimeError, ValueError) as error:
                print(f'Cycle interrupted: {error}', flush=True)
    finally:
        try:
            request_red(api('lights'))
        except (OSError, RuntimeError, ValueError) as error:
            print(f'Final red state could not be confirmed: {error}', flush=True)


if __name__ == '__main__':
    main()
